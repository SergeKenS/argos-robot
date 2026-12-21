"""Nœud « regard » : la tête garde une personne au centre (étape 7b du suivi).

  reçoit /argos/etat        (String)  : actif seulement si l'état du robot le demande
          (cible.TACHES : aujourd'hui « SUIVI »). En essai, le paramètre « essai »
          l'active sans le rôle : ros2 param set /regard essai true
  reçoit /argos/tete/angles (Vector3), /odom, /scan : tête, roues et LiDAR (analyse.Capteurs),
          seulement quand il est actif
  reçoit /argos/regard/designer (String) : la personne choisie sur la page (numéro de piste),
          ou « choix » pour en choisir une autre ; envoyé par le rôle Suivi. En essai, la
          plus proche est désignée seule
  publie /argos/tete/viser  (Vector3) : 20 fois par seconde, vers la position prédite
  publie /argos/regard/cible (String, JSON, format dans cible.py) : à chaque image analysée,
          même sans personne ; « chargement » puis, si les modèles manquent, « panne »
  publie /argos/journal     (String, JSON) : panne des modèles, caméra muette
Le corps n'est pas son affaire : le rôle Suivi (étape 7c) lit la cible et décide.

Au repos, le nœud n'écoute que l'état du robot : ni caméra, ni abonnement aux capteurs, ni
minuterie, ni cv2 en mémoire (86 Mo). Tout cela est créé à l'activation, détruit à l'arrêt.
Modèles : chargés au premier suivi (quelques secondes), puis gardés. ncnn n'est installé
que dans ~/argos_ia/venv : robot.launch.py lance ce nœud avec le Python de ce dossier.

Usage : ros2 run argos_vision regard --ros-args --params-file <config/regard.yaml>
"""
import json
import math
import os
import threading
import time

from argos_vision import cible
from geometry_msgs.msg import Vector3
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

CAMERA_MUETTE = 3.0         # s sans image pendant l'analyse : signalé une fois
QOS_DERNIER = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)


def secondes(stamp):
    return stamp.sec + stamp.nanosec / 1e9


class Regard(Node):
    """Branche l'analyse (sans ROS) sur les topics du robot ; un fil pour la détection."""

    def __init__(self):
        super().__init__('regard')

        def p(nom, defaut):
            return self.declare_parameter(nom, defaut).value
        self.cadence, self.seuil, self.coeurs = p('cadence', 10.0), p('seuil', 0.4), p('coeurs', 2)
        modeles = os.path.expanduser(p('modeles', '~/argos_ia/modeles'))
        self.chemins = (os.path.join(modeles, p('detection', 'yolo26n_256x448')),
                        os.path.join(modeles, p('empreinte', 'osnet_x0_25')))
        self.adresse = p('flux', 'http://127.0.0.1:8081/flux')
        self.essai = p('essai', False)

        self.etat = ''
        self.capteurs = None        # tête, roues, LiDAR : seulement pendant l'activité
        self.modeles = None         # (détecteur, empreinte) : chargés au premier suivi
        self.panne = None           # pourquoi les modèles manquent
        self.actif = False          # le fil d'analyse doit tourner
        self.fil = None
        self.analyse = None         # analyse en cours : la tête peut viser
        self.entrees = []           # abonnements et minuteries de l'activité

        self.create_subscription(String, '/argos/etat', self.recevoir_etat, QOS_DERNIER)
        self.add_on_set_parameters_callback(self.regler)
        self.pub_tete = self.create_publisher(Vector3, '/argos/tete/viser', 10)
        self.pub_cible = self.create_publisher(String, cible.TOPIC, 10)
        self.pub_journal = self.create_publisher(String, '/argos/journal', 10)

    # --- Marche et arrêt -----------------------------------------------------------
    def recevoir_etat(self, msg):
        self.etat = msg.data
        self.surveiller()

    def regler(self, parametres):
        """Paramètre « essai » changé (ros2 param set) : marche ou arrêt sans le rôle."""
        for parametre in parametres:
            if parametre.name == 'essai':
                self.essai = bool(parametre.value)
                self.surveiller()
        return SetParametersResult(successful=True)

    def surveiller(self):
        voulu = cible.tache(self.etat) == 'suivre' or self.essai
        if voulu and not self.actif:
            self.activer()
        elif not voulu and self.actif:
            self.desactiver()

    def activer(self):
        from argos_vision.analyse import Capteurs       # cv2 : seulement à l'activation
        if self.fil is not None:                        # arrêt tout récent : il finit son image
            self.fil.join(timeout=2.0)
        self.capteurs, self.actif = Capteurs(), True
        self.entrees = [
            self.create_subscription(Vector3, '/argos/tete/angles', self.recevoir_tete,
                                     QOS_DERNIER),
            self.create_subscription(Odometry, '/odom', self.recevoir_odom, 10),
            self.create_subscription(LaserScan, '/scan', self.recevoir_scan,
                                     qos_profile_sensor_data),
            self.create_subscription(String, cible.TOPIC_DESIGNER, self.recevoir_designation, 10),
            self.create_timer(0.05, self.viser),
            self.create_timer(0.1, self.annoncer),
        ]
        self.fil = threading.Thread(target=self.boucle, daemon=True)
        self.fil.start()

    def desactiver(self):
        self.actif = False                  # le fil s'arrête après l'image en cours
        for entree in self.entrees:
            if hasattr(entree, 'cancel'):
                self.destroy_timer(entree)
            else:
                self.destroy_subscription(entree)
        self.entrees = []

    # --- Réception (pendant l'activité seulement) --------------------------------------
    def recevoir_designation(self, msg):
        analyse = self.analyse
        if analyse is None:
            return                          # rien n'est montré à choisir avant la 1re image
        texte = msg.data.strip()
        if texte == cible.RECOMMENCER:
            analyse.designer(texte, time.time())
        elif texte.isdigit():
            analyse.designer(int(texte), time.time())

    def recevoir_tete(self, msg):
        self.capteurs.ajouter_tete(time.time(), msg.x, msg.y)

    def recevoir_odom(self, msg):
        p, q, v = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist
        self.capteurs.ajouter_roues(secondes(msg.header.stamp), p.x, p.y,
                                    2 * math.atan2(q.z, q.w), v.linear.x, v.angular.z)

    def recevoir_scan(self, msg):
        import numpy as np                  # déjà chargé par analyse : ne coûte rien
        angles = msg.angle_min + np.arange(len(msg.ranges)) * msg.angle_increment
        self.capteurs.ajouter_scan(secondes(msg.header.stamp), angles, np.array(msg.ranges))

    # --- Analyse ---------------------------------------------------------------------
    def charger(self):
        """Charge les modèles ; False (et panne signalée) s'ils manquent."""
        self.panne = None
        try:
            from argos_vision.detecteur import Detecteur
            from argos_vision.empreinte import Empreinte
            self.modeles = (Detecteur(self.chemins[0], self.coeurs, self.seuil),
                            Empreinte(self.chemins[1]))
            return True
        except Exception as erreur:  # noqa: B902 : ncnn absent, modèle illisible...
            self.panne = f'{type(erreur).__name__} : {erreur}'
            self.signaler('erreur', f'Regard : modèles indisponibles ({self.panne}). '
                          'Voir essais/raspberry/README.md.')
            return False

    def boucle(self):
        """Fil d'analyse : une image après l'autre, tant que le regard est actif."""
        from argos_vision.analyse import Analyse, octets
        from argos_vision.flux import Flux
        if self.modeles is None and not self.charger():
            return                          # « panne » publiée par annoncer() tant qu'actif
        analyse, capteurs = Analyse(*self.modeles, self.cadence, auto=self.essai), self.capteurs
        flux = Flux(self.adresse)
        numero, prochaine, derniere, muette = 0, time.time(), time.time(), False
        try:
            while self.actif:
                time.sleep(max(0.0, prochaine - time.time()))
                recue = flux.suivante(numero)
                if recue is None:
                    if not muette and time.time() - derniere > CAMERA_MUETTE:
                        muette = True
                        self.signaler('avertissement',
                                      'Regard : la caméra ne donne plus d\'image.')
                    continue
                numero, heure, jpeg = recue
                derniere, muette = heure, False
                # Rythme tenu sur l'horloge : attendre l'image suivante (15/s) ne décale pas
                # les suivantes ; trop de retard (calcul lent) : on repart de maintenant.
                prochaine += 1 / self.cadence
                if prochaine < heure - 1 / self.cadence:
                    prochaine = heure
                donnees = capteurs.a_l_heure(heure)
                if donnees is None:         # roues, tête ou LiDAR muets : on se tait
                    continue
                self.publier(analyse.traiter(heure, octets(jpeg), *donnees))
                self.analyse = analyse
        finally:
            self.analyse = None
            flux.fermer()                   # le nœud « camera » ferme la caméra 2 s après

    # --- Sorties (pendant l'activité seulement) ---------------------------------------
    def viser(self):
        """20 fois par seconde : la tête vers la position prédite, sans attendre l'image."""
        analyse, t = self.analyse, time.time()
        if analyse is None or not self.actif:
            return
        maintenant = self.capteurs.maintenant(t)
        if maintenant is None:
            return
        angles = analyse.viser(t, *maintenant)
        if angles is not None:
            self.pub_tete.publish(Vector3(x=float(angles[0]), y=float(angles[1]), z=0.0))

    def annoncer(self):
        """10 fois par seconde, avant la première image analysée : on démarre, ou la panne.

        Sans cela, le rôle prendrait les premières secondes (modèles, ouverture de la caméra)
        pour un regard muet. Ensuite, c'est l'analyse qui publie, à chaque image.
        """
        if self.analyse is None:
            mode = cible.PANNE if self.panne else cible.CHARGEMENT
            self.publier(cible.ecrire(time.time(), mode))

    def publier(self, texte):
        self.pub_cible.publish(String(data=texte))

    def signaler(self, niveau, texte):
        """Message pour la page (/argos/journal) et le terminal."""
        {'erreur': self.get_logger().error,
         'avertissement': self.get_logger().warning}.get(niveau, self.get_logger().info)(texte)
        self.pub_journal.publish(String(data=json.dumps(
            {'niveau': niveau, 'texte': texte}, ensure_ascii=False)))


def main():
    rclpy.init()
    noeud = None
    try:
        noeud = Regard()
        rclpy.spin(noeud)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if noeud is not None:
            noeud.actif = False
            noeud.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
