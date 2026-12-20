"""Nœud « regard » (essai) : la tête garde une personne au centre.

Les roues ne bougent pas, sauf avec --pivot : le corps fait un va-et-vient sur place
(pivot.py), la tête doit rester sur la personne.

  caméra (flux du nœud « camera ») → personnes (YOLO26n) → la bonne (OSNet) → sa position
  (direction par la caméra, distance par le LiDAR) → angle de la tête, 20 fois par seconde.

La personne désignée est la plus proche au départ. Aucune image n'est enregistrée ; un
journal de chiffres est écrit dans ~/argos_essais/regard (hors du dépôt).

Sur le Pi, programme du robot en marche :
  source /opt/ros/jazzy/setup.bash
  ~/argos_ia/venv/bin/python regard.py --duree 60 --cas "marche de côté"
"""
import argparse
import csv
import math
import os
import threading
import time

import cv2
from flux import Flux
from geometry_msgs.msg import Vector3
from nav_msgs.msg import Odometry
import numpy as np
from pivot import Pivot
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from visee import au_sol, BUTEE, DECALAGE, Historique, milieu, SERVO_PAR_DEGRE, sommet, Visee

from bonne_personne import BonnePersonne  # noqa: I100 (chemins ajoutés par visee)
from empreinte import Empreinte
from geometrie import distance
from vitesse_detection import Detecteur, HAUTEUR, LARGEUR

CADENCE = 10.0              # images/s analysées
SEUIL = 0.4                 # confiance minimale d'une détection
RETARD_TETE = 0.040         # s : l'image reçue montre l'angle annoncé 0,040 s plus tôt
RETARD_CORPS = 0.015        # s : même chose pour l'odométrie (retard_corps.py)
JOURNAUX = os.path.expanduser('~/argos_essais/regard')


def secondes(stamp):
    return stamp.sec + stamp.nanosec / 1e9


class Regard(Node):
    """Reçoit LiDAR, odométrie et angles de la tête ; envoie l'angle à viser."""

    def __init__(self):
        super().__init__('regard')
        self.verrou = threading.Lock()
        self.roues, self.tete = Historique(), Historique()
        self.vitesse, self.scans = (0.0, 0.0), []
        self.visee, self.actif = Visee(), False
        self.envois = []
        fiable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Vector3, '/argos/tete/angles', self.recevoir_tete, fiable)
        self.create_subscription(Odometry, '/odom', self.recevoir_odom, 10)
        self.create_subscription(LaserScan, '/scan', self.recevoir_scan, qos_profile_sensor_data)
        self.pub_tete = self.create_publisher(Vector3, '/argos/tete/viser', 10)
        self.pub_commande = self.create_publisher(String, '/argos/commande', 10)
        self.create_timer(0.05, self.viser)

    def recevoir_tete(self, m):
        with self.verrou:
            self.tete.ajouter(time.time(), [m.x, m.y])

    def recevoir_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        cap = 2 * math.atan2(q.z, q.w)
        with self.verrou:
            if self.roues.valeurs:          # cap continu : pas de saut à ±180°
                avant = self.roues.valeurs[-1][2]
                cap = avant + math.remainder(cap - avant, 2 * math.pi)
            self.roues.ajouter(secondes(m.header.stamp), [p.x, p.y, cap])
            self.vitesse = (m.twist.twist.linear.x, m.twist.twist.angular.z)

    def recevoir_scan(self, m):
        angles = m.angle_min + np.arange(len(m.ranges)) * m.angle_increment
        with self.verrou:
            self.scans = self.scans[-4:] + [(secondes(m.header.stamp), angles,
                                             np.array(m.ranges))]

    def pret(self):
        with self.verrou:
            return bool(self.roues.valeurs and self.tete.valeurs and self.scans)

    def a_l_heure(self, recue):
        """Au moment où l'image reçue a été prise : robot, tête, tour de LiDAR, et vitesse
        de rotation de la caméra (rad/s).
        """
        with self.verrou:
            scan = min(self.scans, key=lambda s: abs(s[0] - recue))
            tete, t = self.tete.a(recue - RETARD_TETE), recue - RETARD_TETE
            tourne = (self.tete.a(t + 0.03) - self.tete.a(t - 0.03))[0] / 0.06
            vitesse = math.radians(tourne / SERVO_PAR_DEGRE) + self.vitesse[1]
            return self.roues.a(recue - RETARD_CORPS), tete, scan, vitesse

    def viser(self):
        """20 fois par seconde : la tête n'attend pas l'image suivante."""
        if not self.actif:
            return
        t = time.time()
        with self.verrou:
            age = min(0.2, max(0.0, t - self.roues.heures[-1]))
            x, y, cap = self.roues.valeurs[-1]
            v, w = self.vitesse
            robot = (x + v * age * math.cos(cap), y + v * age * math.sin(cap), cap + w * age)
            angles = self.visee.viser(t, robot, self.vitesse)
        if angles is not None:
            self.pub_tete.publish(Vector3(x=float(angles[0]), y=float(angles[1]), z=0.0))
            self.envois.append(t)


def personnes(jpeg, scan, tete, detecteur, empreinte):
    """Personnes vues : liste de (cadre, empreinte, distance)."""
    image, vus = None, []
    levee, cap = math.radians(tete[1]), math.radians(tete[0] / SERVO_PAR_DEGRE)
    for x, y, la, h, _ in detecteur.chercher(jpeg):
        cadre = (max(0, int(x)), max(0, int(y)),
                 min(LARGEUR, int(x + la)), min(HAUTEUR, int(y + h)))
        if cadre[2] - cadre[0] > 8 and cadre[3] - cadre[1] > 8:
            if image is None:                           # décodée seulement s'il y a quelqu'un
                image = cv2.imdecode(jpeg, cv2.IMREAD_COLOR)
            vus.append((cadre, empreinte.calculer(image, cadre),
                        distance(cadre, scan, levee, cap)))
    return vus


def suivre(noeud, flux, detecteur, empreinte, duree):
    """Analyse les images pendant « duree » s ; renvoie le journal (une ligne par image)."""
    bonne, designee, journal, numero = BonnePersonne(0.60, 0.69, 0.03, 0.68), False, [], 0
    debut = prochaine = time.time()
    reveil = debut + 60
    while time.time() - debut < duree:
        time.sleep(max(0.0, prochaine - time.time()))
        recue = flux.suivante(numero)
        if recue is None:
            raise SystemExit('La caméra ne donne plus d\'image.')
        numero, heure, jpeg = recue
        prochaine = max(prochaine + 1 / CADENCE, heure)
        robot, tete, scan, vitesse = noeud.a_l_heure(heure)
        angle_tete, levee = math.radians(tete[0] / SERVO_PAR_DEGRE), math.radians(tete[1])
        vus = personnes(np.frombuffer(jpeg, np.uint8), scan, tete, detecteur, empreinte)
        qui = None
        if not designee:                                # « suis-moi » : la plus proche
            proches = [(v[2], i) for i, v in enumerate(vus) if v[2] is not None]
            qui = min(proches)[1] if proches else None
            designee = qui is not None
        stables = [(au_sol(c, robot[2] + angle_tete, levee), e, d) for c, e, d in vus]
        i = bonne.choisir(heure, stables, qui)
        ligne = {'t': heure - debut, 'vus': len(vus), 'sure': int(bonne.sure),
                 'tete': tete[0], 'haut': tete[1], 'cap': math.degrees(robot[2]),
                 'cadres': ' '.join(f'{c[0]}:{c[1]}:{c[2]}:{c[3]}' for c, _, _ in vus),
                 'distances': ' '.join(f'{d or 0:.2f}' for _, _, d in vus),
                 'preuves': ' '.join(f'{p.preuve:.2f}' for p in bonne.visibles)}
        if i is not None:
            cadre, _, d = vus[i]
            angle = milieu(cadre, d, levee)
            with noeud.verrou:
                noeud.visee.voir(heure, robot, angle_tete, angle, d, vitesse,
                                 sommet(cadre, d, levee))
            noeud.actif = True
            ligne |= {'ecart': math.degrees(angle - DECALAGE), 'distance': d}
        else:
            j = bonne.a_examiner(1 / CADENCE)
            if j is not None:
                cadre, _, d = vus[j]
                with noeud.verrou:
                    noeud.visee.examiner(heure, robot, angle_tete, milieu(cadre, d, levee), d,
                                         sommet(cadre, d, levee))
                ligne['examine'] = 1
        ligne['retard'] = time.time() - heure
        journal.append(ligne)
        if time.time() > reveil:                        # sans commande, veille après 120 s
            noeud.pub_commande.publish(String(data='reveiller'))
            reveil += 60
    return journal


def bilan(journal, envois, processeur):
    vues = [q for q in journal if 'ecart' in q]
    print(f'{len(journal)} images, {len(journal) / journal[-1]["t"]:.1f}/s ; '
          f'processeur {processeur:.2f} cœur ; retard de la réponse '
          f'{1000 * np.median([q["retard"] for q in journal]):.0f} ms, 95 % sous '
          f'{1000 * np.percentile([q["retard"] for q in journal], 95):.0f}')
    if not vues:
        print('Personne de désigné : se placer devant le robot.')
        return
    e = np.abs([q['ecart'] for q in vues])
    tourne = np.gradient([q['cap'] for q in journal], [q['t'] for q in journal])
    print(f'corps : {np.percentile(np.abs(tourne), 98):.0f} °/s au plus')
    quelquun = [q for q in journal if q['vus']]
    print(f'quelqu\'un dans {100 * len(quelquun) / len(journal):.0f} % des images')
    print(f'bonne personne dans {100 * len(vues) / len(journal):.0f} % des images ; écart au '
          f'centre {np.median(e):.1f}° (médian), 95 % sous {np.percentile(e, 95):.1f}°')
    angles = np.array([q['tete'] for q in journal])
    t = np.array([q['t'] for q in journal])
    print(f'tête de {angles.min():+.0f} à {angles.max():+.0f}°, '
          f'{np.abs(np.diff(angles) / np.diff(t)).max():.0f} °/s au plus, en butée '
          f'{100 * np.mean(np.abs(angles) > BUTEE - 1):.0f} % du temps ; ordres toutes les '
          f'{1000 * np.median(np.diff(envois)):.0f} ms (pire {1000 * np.diff(envois).max():.0f})')


def main():
    options = argparse.ArgumentParser(description='La tête suit une personne')
    options.add_argument('--duree', type=float, default=60.0, help='durée (s)')
    options.add_argument('--coeurs', type=int, default=2, help='cœurs pour la détection')
    options.add_argument('--pivot', type=float, default=0.0,
                         help='LES ROUES TOURNENT : va-et-vient à cette vitesse (°/s)')
    options.add_argument('--cas', default='essai', help='ce qui est essayé')
    o = options.parse_args()
    detecteur = Detecteur(os.path.expanduser('~/argos_ia/modeles/yolo26n_256x448'),
                          o.coeurs, SEUIL)
    empreinte = Empreinte()
    rclpy.init()
    noeud, flux = Regard(), None
    pivot = Pivot(noeud, o.pivot) if o.pivot else None

    def tourner():
        try:
            rclpy.spin(noeud)
        except ExternalShutdownException:
            pass
    fil = threading.Thread(target=tourner, daemon=True)
    fil.start()
    try:
        time.sleep(1.0)                                 # le temps de trouver les autres nœuds
        noeud.pub_commande.publish(String(data='reveiller'))
        noeud.pub_tete.publish(Vector3(x=0.0, y=20.0, z=0.0))
        flux = Flux()
        fin = time.time() + 20
        while not noeud.pret():
            if time.time() > fin:
                raise SystemExit('LiDAR, odométrie ou tête : rien reçu. Robot en veille ?')
            time.sleep(0.1)
        time.sleep(1.5)                                 # la caméra règle sa lumière
        print('Je regarde la personne la plus proche.', flush=True)
        if pivot is not None:                           # 4 s pour accrocher la personne
            threading.Timer(4.0, pivot.demarrer).start()
        processeur, debut = time.process_time(), time.time()
        journal = suivre(noeud, flux, detecteur, empreinte, o.duree)
        bilan(journal, noeud.envois, (time.process_time() - processeur) / (time.time() - debut))
        os.makedirs(JOURNAUX, exist_ok=True)
        nom = f'{time.strftime("%Y%m%d_%H%M%S")}_{o.cas.replace(" ", "_")}.csv'
        with open(os.path.join(JOURNAUX, nom), 'w', newline='') as f:
            colonnes = list(dict.fromkeys(c for q in journal for c in q))
            sortie = csv.DictWriter(f, colonnes)
            sortie.writeheader()
            sortie.writerows(journal)
    finally:
        if pivot is not None:
            pivot.finir()
        noeud.actif = False
        noeud.pub_tete.publish(Vector3())               # tête au centre
        time.sleep(0.3)
        if flux is not None:
            flux.fermer()
        rclpy.shutdown()
        fil.join(timeout=2)


if __name__ == '__main__':
    main()
