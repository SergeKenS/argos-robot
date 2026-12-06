"""Nœud « tourelle » : la tête du robot (deux servos pilotés par l'ESP32).

La tête est un organe indépendant des roues : on peut la bouger dans tous les
modes, par exemple pour regarder pendant que Nav2 conduit (rôle Service).
  reçoit /argos/tete/vitesse (Vector3) : x = °/s vers la gauche, y = °/s vers le haut.
          À répéter tant qu'on tient la commande : la tête s'arrête seule après
          « delai_chien_de_garde » s sans message (page fermée, réseau perdu).
  reçoit /argos/tete/viser   (Vector3) : x, y = angles visés (°) par rapport au
          centre. Recentrer = (0, 0) ; le rôle Manuel s'en sert pour « aligner ».
  publie /argos/tete/angles  (Vector3) : angles annoncés par l'ESP32, par rapport
          au centre ; à chaque changement, et une fois par seconde sinon. Tant que
          l'ESP32 n'a rien annoncé, c'est la consigne (voir /argos/tete/etat).
  publie /argos/tete/etat    (String)  : « ok » si l'ESP32 a parlé depuis moins de
          MUETTE s, sinon « muette » ; au changement et toutes les PERIODE_ETAT s.
          Au repos l'ESP32 se tait : le nœud le sonde (liaison_tourelle.SONDE).
Angles : x vers la gauche +, y vers le haut + ; limités à ± « amplitude » autour
du centre, et à la course d'un servo (0 à 180°) : le servo du haut, centré à 30°,
ne descend que de 30°. Mesures : essais/tourelle/README.md (« Paramètres de la tourelle »).
  reçoit /argos/etat         (String)  : en « VEILLE », servos relâchés (ils ne forcent
          plus, batterie) ; repris à la sortie de la veille ou au premier ordre.
Sobriété : boucle rapide seulement pendant un mouvement, une fois par seconde sinon.
Pour l'instant, la tête obéit à qui la commande (page, rôle Manuel). Quand un rôle
en aura besoin pour lui seul (Suivi), le répartiteur arbitrera.

Usage :
  ros2 run argos_base tourelle --ros-args --params-file <config/tourelle.yaml>
"""
import time

import rclpy
from geometry_msgs.msg import Vector3
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from argos_base.liaison_tourelle import LiaisonTourelle, trouver_port


# Après un ordre, la boucle rapide tourne encore ce temps (s) : l'ESP32 finit son
# mouvement et annonce sa position.
SUIVI_MOUVEMENT = 2.0

# Santé de l'ESP32 (s) : sondé après SONDE_APRES s de silence, déclaré muet après
# MUETTE s ; l'état est republié toutes les PERIODE_ETAT s (page ouverte après coup).
SONDE_APRES = 2.0
MUETTE = 5.0
PERIODE_ETAT = 5.0


def borner(valeur, minimum, maximum):
    """Garde valeur entre minimum et maximum."""
    return max(minimum, min(maximum, valeur))


class Tourelle(Node):
    """Reçoit vitesses et angles visés, les traduit pour l'ESP32, annonce la position."""

    def __init__(self):
        super().__init__('tourelle')
        p = self.declare_parameter
        port = p('port', '').value or trouver_port()
        self.centre = (p('centre_bas', 105.0).value, p('centre_haut', 30.0).value)
        self.vitesse_max = p('vitesse_max', 90.0).value
        self.delai = p('delai_chien_de_garde', 0.3).value
        self.periode = 1.0 / p('frequence', 20.0).value
        if port is None:
            raise RuntimeError('ESP32 de la tête introuvable (USB 1a86:7523)')
        amplitude = p('amplitude', 45.0).value
        # Course permise par rapport au centre, pour chaque servo : ± amplitude, sans
        # sortir de 0 à 180° (bornes[i] = (minimum, maximum)).
        self.bornes = [(-min(amplitude, c), min(amplitude, 180.0 - c)) for c in self.centre]

        self.liaison = LiaisonTourelle(port)
        self.cible = [0.0, 0.0]          # angles visés, par rapport au centre
        self.envoye = None               # derniers angles envoyés à l'ESP32
        self.vitesse = (0.0, 0.0)        # °/s demandés
        self.heure_vitesse = 0.0
        self.publie, self.heure_publie = None, 0.0
        self.derniere = time.monotonic()
        self.rapide_jusqua = 0.0         # la boucle rapide tourne jusqu'à cette heure
        self.debut = time.monotonic()    # avant la première ligne de l'ESP32
        self.heure_sonde = 0.0
        self.etat, self.heure_etat = None, 0.0

        # Dernier message gardé : une page ouverte après coup connaît tout de suite l'angle.
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_angles = self.create_publisher(Vector3, '/argos/tete/angles', qos)
        self.pub_etat = self.create_publisher(String, '/argos/tete/etat', qos)
        self.create_subscription(Vector3, '/argos/tete/vitesse', self.recevoir_vitesse, 10)
        self.create_subscription(Vector3, '/argos/tete/viser', self.recevoir_viser, 10)
        self.relache = False             # servos relâchés (veille du robot)
        self.create_subscription(String, '/argos/etat', self.recevoir_etat, qos)
        self.envoyer()                   # tête au centre au démarrage
        self.minuterie = self.create_timer(self.periode, self.boucle)
        self.get_logger().info(f'Tête sur {port}, centre {self.centre}, course {self.bornes}')

    def recevoir_etat(self, msg):
        """Robot en veille : servos relâchés ; à la sortie, repris à leur position."""
        veille = msg.data == 'VEILLE'
        if veille != self.relache:
            self.relache = veille
            self.liaison.relacher(veille)

    def recevoir_vitesse(self, msg):
        v = self.vitesse_max
        self.vitesse = (borner(msg.x, -v, v), borner(msg.y, -v, v))
        self.heure_vitesse = time.monotonic()
        self.accelerer()

    def recevoir_viser(self, msg):
        self.vitesse = (0.0, 0.0)        # un angle précis annule le mouvement en cours
        self.cible = [borner(msg.x, *self.bornes[0]), borner(msg.y, *self.bornes[1])]
        self.accelerer()                 # envoyé par la boucle : au plus un ordre par tour

    def accelerer(self):
        """Passe la boucle au rythme rapide le temps du mouvement."""
        self.rapide_jusqua = time.monotonic() + SUIVI_MOUVEMENT
        if self.minuterie.timer_period_ns != int(self.periode * 1e9):
            self.changer_rythme(self.periode)
            self.derniere = time.monotonic()   # pas d'intégration sur la pause lente

    def changer_rythme(self, periode):
        # destroy_timer (et pas seulement cancel) : sinon les anciennes minuteries
        # restent attachées au nœud et s'accumulent au fil des heures.
        self.destroy_timer(self.minuterie)
        self.minuterie = self.create_timer(periode, self.boucle)

    def boucle(self):
        if self.liaison.perdue:
            # ESP32 débranché : le nœud s'arrête, robot.launch.py le relance (respawn).
            self.get_logger().error("Liaison avec l'ESP32 perdue : redémarrage du nœud.")
            raise SystemExit(1)
        maintenant = time.monotonic()
        duree, self.derniere = maintenant - self.derniere, maintenant
        # Vitesse demandée : intégrée en angle, tant que les ordres arrivent.
        if any(self.vitesse) and maintenant - self.heure_vitesse < self.delai:
            for i in (0, 1):
                self.cible[i] = borner(self.cible[i] + self.vitesse[i] * duree, *self.bornes[i])
            self.rapide_jusqua = maintenant + SUIVI_MOUVEMENT
        self.envoyer()                   # seulement si la cible a changé
        self.publier(maintenant)
        self.surveiller(maintenant)
        # Plus rien ne bouge : une boucle par seconde suffit (annonce de l'angle).
        if maintenant > self.rapide_jusqua and self.minuterie.timer_period_ns != int(1e9):
            self.changer_rythme(1.0)

    def envoyer(self):
        """Envoie la cible à l'ESP32 si elle a changé (au plus un ordre par boucle)."""
        cible = (round(self.cible[0], 2), round(self.cible[1], 2))
        if cible != self.envoye:
            self.envoye = cible
            self.liaison.viser(self.centre[0] + cible[0], self.centre[1] + cible[1])

    def publier(self, maintenant):
        """Angles annoncés par l'ESP32 : à chaque changement, ou une fois par seconde."""
        position = self.liaison.derniere_position()
        if position is None:
            # L'ESP32 n'annonce rien tant qu'il ne bouge pas : s'il répond (sonde),
            # la tête est à la cible (le centre au démarrage). S'il ne répond pas,
            # rien n'est annoncé : la page ne doit pas montrer un regard qui n'a
            # pas eu lieu.
            if self.etat != 'ok':
                return
            angles = tuple(self.cible)
        else:
            angles = (position[0] - self.centre[0], position[1] - self.centre[1])
        change = (self.publie is None
                  or max(abs(a - b) for a, b in zip(angles, self.publie)) > 0.1)
        if change or maintenant - self.heure_publie > 1.0:
            self.publie, self.heure_publie = angles, maintenant
            self.pub_angles.publish(Vector3(x=float(angles[0]), y=float(angles[1]), z=0.0))

    def surveiller(self, maintenant):
        """Sonde l'ESP32 s'il se tait, publie « ok » ou « muette »."""
        derniere = self.liaison.derniere_ligne()
        silence = maintenant - (derniere if derniere is not None else self.debut)
        if silence > SONDE_APRES and maintenant - self.heure_sonde > SONDE_APRES:
            self.heure_sonde = maintenant
            self.liaison.sonder()
        etat = 'ok' if derniere is not None and silence < MUETTE else 'muette'
        # Au démarrage, laisser à l'ESP32 le temps de répondre à la première sonde.
        if derniere is None and maintenant - self.debut < MUETTE:
            return
        if etat != self.etat or maintenant - self.heure_etat > PERIODE_ETAT:
            if etat != self.etat:
                journal = self.get_logger().info if etat == 'ok' else self.get_logger().error
                journal(f'ESP32 de la tête : {etat}')
            self.etat, self.heure_etat = etat, maintenant
            self.pub_etat.publish(String(data=etat))

    def fermer(self):
        """Remet la tête au centre et ferme la liaison."""
        self.cible = [0.0, 0.0]
        self.envoyer()
        time.sleep(0.5)
        self.liaison.fermer()


def main():
    rclpy.init()
    noeud = None
    try:
        noeud = Tourelle()
        rclpy.spin(noeud)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if noeud is not None and not noeud.liaison.perdue:
            noeud.fermer()
            noeud.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
