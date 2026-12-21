"""Essai du suivi d'une personne sur le jumeau d'Argos, dans la maison simulée.

  ROS_DOMAIN_ID=42 ros2 run argos_simulation essai tour_du_bloc
  (simulation lancée avant : argos.launch.py robot:=argos monde:=maison carte:=maison_sim)

Joue tout ce qui n'est pas le robot, le reste tourne pour de vrai (répartiteur, rôle Suivi,
Nav2) :
  - la page : « suivre », puis « choisir 1 », et STOP (« repos ») à la fin du parcours ;
  - la personne : le mannequin de Gazebo (créé par argos.launch.py) marche le long du
    parcours (parcours.py), et le LiDAR la voit ; avant chaque essai, le robot est remis
    à son point de départ (il « saute » à l'écran) ;
  - le regard : publie où elle est (/argos/regard/cible), comme le vrai nœud « regard » :
    10 images par seconde, en retard de LATENCE s, avec du bruit sur la position, et
    seulement quand la caméra la verrait (vue.py : champ, portée, murs).
La position est donnée dans le repère des roues (odom), comme le vrai : la vérité de Gazebo
dit où elle est PAR RAPPORT au robot, l'odométrie du robot place ce point dans odom.

Résultats : ~/argos_essais/simulation/<date>_<parcours>_bilan.json et _mesures.csv
(bilan.py). Rien n'est versé au dépôt.
"""
import argparse
import collections
import csv
import json
import math
import os
import subprocess
import time

from argos_vision import cible
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from ros_gz_interfaces.srv import SetEntityPose
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from argos_simulation import bilan, parcours, vue

MONDE = 'default'                   # nom du monde de la maison (small_house.world)
CADENCE = 10.0                      # images par seconde du regard (comme le vrai)
LATENCE = 0.15                      # s entre l'image et le message (caméra + calcul)
BRUIT = (0.02, 0.02)                # m : écart type de la position = a + b x distance
CHOIX_APRES = 1.5                   # s après « suivre » : la fausse page choisit
APRES_FIN = 6.0                     # s après la fin du parcours : STOP
LIDAR_X, LIDAR_CAP = -0.023, math.pi    # place du LiDAR sur le robot (robot.launch.py)
HORS_PERSONNE = 0.35                # m : points du LiDAR si près d'elle = elle


def vers_repere(point, depuis, vers):
    """Point (x, y) du repère de la pose « depuis » (x, y, cap) vers celui de « vers »."""
    c, s = math.cos(depuis[2]), math.sin(depuis[2])
    dx, dy = point[0] - depuis[0], point[1] - depuis[1]
    rx, ry = c * dx + s * dy, -s * dx + c * dy             # relatif au robot
    c, s = math.cos(vers[2]), math.sin(vers[2])
    return vers[0] + c * rx - s * ry, vers[1] + s * rx + c * ry


class Essai(Node):
    def __init__(self, nom, graine):
        super().__init__('essai_suivi',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.nom, self.marche = nom, parcours.marche(nom)
        self.hasard = np.random.default_rng(graine)
        cartes = os.path.expanduser('~/Documents/Projet/argos_ws/maps')
        self.plan = vue.Plan(os.path.join(cartes, 'maison_sim.yaml'))
        dernier = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.verite = self.odom = self.scan = self.etat = None
        self.v = self.w = 0.0
        self.journal, self.choisie = [], False
        self.create_subscription(Odometry, '/argos/verite', self.lire_verite, 10)
        self.create_subscription(Odometry, '/odom', self.lire_odom, 10)
        self.create_subscription(LaserScan, '/scan', self.lire_scan, qos_profile_sensor_data)
        self.create_subscription(String, '/argos/etat', self.lire_etat, dernier)
        self.create_subscription(String, '/argos/journal', self.lire_journal, 50)
        self.create_subscription(String, cible.TOPIC_DESIGNER, self.lire_designation, 10)
        self.pub_commande = self.create_publisher(String, '/argos/commande', 10)
        self.pub_cible = self.create_publisher(String, cible.TOPIC, 10)
        self.placer = self.create_client(SetEntityPose, f'/world/{MONDE}/set_pose')
        self.vider = self.create_client(
            ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap')
        self.images = collections.deque()       # (heure de l'image, texte), en retard
        self.vue_t = self.vue_pos = None         # dernière fois vue, et où (odom)
        self.mesures = []

    # --- Ce qu'on écoute -------------------------------------------------------------
    @staticmethod
    def pose(m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        return p.x, p.y, 2 * math.atan2(q.z, q.w)

    def lire_verite(self, m):
        self.verite = self.pose(m)

    def lire_odom(self, m):
        self.odom = self.pose(m)
        self.v, self.w = m.twist.twist.linear.x, m.twist.twist.angular.z

    def lire_scan(self, m):
        self.scan = m

    def lire_etat(self, m):
        self.etat = m.data

    def lire_journal(self, m):
        texte = json.loads(m.data)['texte']
        self.journal.append(texte)
        print(f'  journal : {texte}', flush=True)

    def lire_designation(self, m):
        self.choisie = m.data.strip().isdigit()

    # --- Outils ------------------------------------------------------------------------
    def maintenant(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def tourner(self, duree):
        """Fait tourner ROS pendant duree s (heure de la simulation)."""
        fin = self.maintenant() + duree
        while self.maintenant() < fin:
            rclpy.spin_once(self, timeout_sec=0.01)

    def attendre_reponse(self, futur, delai=5.0):
        fin = time.time() + delai
        while not futur.done() and time.time() < fin:
            rclpy.spin_once(self, timeout_sec=0.01)
        return futur.result() if futur.done() else None

    def deplacer(self, nom, x, y, cap=0.0, z=0.0, attendre=False):
        """Place un modèle de Gazebo (service set_pose) ; attendre : vrai s'il existe."""
        requete = SetEntityPose.Request()
        requete.entity.name = nom
        requete.pose.position.x, requete.pose.position.y = float(x), float(y)
        requete.pose.position.z = float(z)
        requete.pose.orientation.z, requete.pose.orientation.w = (math.sin(cap / 2),
                                                                  math.cos(cap / 2))
        futur = self.placer.call_async(requete)
        if attendre:
            reponse = self.attendre_reponse(futur)
            return reponse is not None and reponse.success
        return True

    def commande(self, texte):
        self.pub_commande.publish(String(data=texte))
        print(f'Page : {texte}', flush=True)

    # --- Le regard simulé ----------------------------------------------------------------
    def image(self, personne):
        """Ce que le regard dirait de cette image (texte), d'après la vérité."""
        x, y, vx, vy, _ = personne
        heure = time.time()
        if not self.etat or not self.etat.startswith('SUIVI'):
            return None
        vu = vue.visible(self.plan, self.verite, (x, y))
        distance = math.dist(self.verite[:2], (x, y))
        if not self.choisie:
            # Le choix : un cadre approché sur la personne si elle est en vue.
            angle = vue.angle_vu(self.verite, (x, y))
            cx, large = 0.5 - angle / vue.VUE / 2, min(0.4, 0.3 / max(distance, 0.5))
            pistes = [[1, cx - large / 2, 0.15, cx + large / 2, 0.95,
                       round(distance, 2)]] if vu else []
            return cible.ecrire(heure, cible.CHOIX, personnes=len(pistes), pistes=pistes,
                                proposee=1 if vu else None)
        if vu:
            # Position mesurée : vérité + bruit, puis placée dans odom par l'odométrie.
            ecart = BRUIT[0] + BRUIT[1] * distance
            mx, my = x + self.hasard.normal(0, ecart), y + self.hasard.normal(0, ecart)
            ox, oy = vers_repere((mx, my), self.verite, self.odom)
            tourne = self.odom[2] - self.verite[2]
            ovx = math.cos(tourne) * vx - math.sin(tourne) * vy
            ovy = math.sin(tourne) * vx + math.cos(tourne) * vy
            self.vue_t, self.vue_pos = heure, (ox, oy, ovx, ovy)
            return cible.ecrire(heure, cible.SUIT, sure=True, x=ox, y=oy, vx=ovx, vy=ovy,
                                age=0.0, personnes=1, distance=round(distance, 2))
        if self.vue_t is None:
            return cible.ecrire(heure, cible.CHERCHE, personnes=0)
        ox, oy, ovx, ovy = self.vue_pos
        return cible.ecrire(heure, cible.CHERCHE, x=ox, y=oy, vx=ovx, vy=ovy,
                            age=heure - self.vue_t, personnes=0)

    def publier_images(self):
        """Publie les images dont le retard (LATENCE) est écoulé."""
        while self.images and time.time() - self.images[0][0] >= LATENCE:
            self.pub_cible.publish(String(data=self.images.popleft()[1]))

    def mur(self, personne):
        """Distance (m) du centre du robot à l'obstacle le plus proche, la personne exclue."""
        if self.scan is None:
            return float('nan')
        d = np.array(self.scan.ranges)
        a = self.scan.angle_min + np.arange(len(d)) * self.scan.angle_increment + LIDAR_CAP
        ok = np.isfinite(d) & (d > self.scan.range_min)
        bx, by = LIDAR_X + d[ok] * np.cos(a[ok]), d[ok] * np.sin(a[ok])
        px, py = vers_repere(personne[:2], self.verite, (0.0, 0.0, 0.0))
        autre = np.hypot(bx - px, by - py) > HORS_PERSONNE
        return float(np.hypot(bx, by)[autre].min()) if np.any(autre) else float('inf')

    # --- L'essai -------------------------------------------------------------------------
    def preparer(self):
        fin = time.time() + 20.0
        while (self.verite is None or self.odom is None or self.scan is None
               or self.etat is None) and time.time() < fin:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.verite is None or self.odom is None or self.scan is None:
            raise SystemExit('Pas de vérité, d\'odométrie ou de LiDAR : la simulation '
                             'tourne-t-elle (robot:=argos monde:=maison) ?')
        if self.etat != 'REPOS':
            raise SystemExit(f'Le robot doit être au REPOS (état : {self.etat}).')
        if not self.placer.wait_for_service(timeout_sec=5.0):
            raise SystemExit('Service set_pose absent (pont de argos.launch.py).')
        # set_pose répond « réussi » même pour un modèle absent : on vérifie la liste.
        modeles = subprocess.run(['gz', 'model', '--list'], capture_output=True, text=True,
                                 timeout=20).stdout
        if 'mannequin' not in modeles or 'argos' not in modeles:
            raise SystemExit('Mannequin ou robot absent de Gazebo (argos.launch.py '
                             'robot:=argos monde:=maison).')
        # Le robot à son départ, la personne au sien.
        x, y, cap = parcours.DEPART_ROBOT
        self.deplacer('argos', x, y, cap, z=0.04, attendre=True)
        depart = self.marche.etat(0.0)
        self.deplacer('mannequin', depart[0], depart[1], depart[4], attendre=True)
        self.tourner(1.0)
        # Les obstacles vus avant le déplacement ne sont plus au même endroit dans odom.
        if self.vider.wait_for_service(timeout_sec=2.0):
            self.attendre_reponse(self.vider.call_async(ClearEntireCostmap.Request()))
        self.tourner(1.0)

    def essayer(self):
        self.preparer()
        print(f'Parcours « {self.nom} » : {self.marche.fin:.0f} s de marche.', flush=True)
        self.commande('suivre')
        t0 = self.maintenant()
        prochaine_image = prochaine_mesure = 0.0
        stop = None
        while True:
            rclpy.spin_once(self, timeout_sec=0.005)
            t = self.maintenant() - t0
            personne = self.marche.etat(t)
            if not self.choisie and t > CHOIX_APRES and self.etat == 'SUIVI choix':
                self.commande('choisir 1')
                self.choisie = True             # confirmé par /argos/regard/designer
            if t >= prochaine_mesure:           # 20 Hz : la personne bouge, on mesure
                prochaine_mesure = t + 0.05
                self.deplacer('mannequin', personne[0], personne[1], personne[4])
                if int(t * 20) % 2 == 0:
                    self.mesurer(t, personne)
            if t >= prochaine_image:
                prochaine_image = t + 1.0 / CADENCE
                texte = self.image(personne)
                if texte:
                    self.images.append((time.time(), texte))
            self.publier_images()
            if stop is None and t > self.marche.fin + APRES_FIN:
                self.commande('repos')
                stop = t
            if stop is not None and t > stop + 3.0:
                break
        return bilan.bilan(self.mesures, self.journal)

    def mesurer(self, t, personne):
        self.mesures.append({
            't': round(t, 2), 'rx': self.verite[0], 'ry': self.verite[1],
            'rcap': self.verite[2], 'px': personne[0], 'py': personne[1],
            'vue': vue.visible(self.plan, self.verite, personne[:2]), 'etat': self.etat,
            'v': self.v, 'w': self.w, 'mur': self.mur(personne)})

    def enregistrer(self, resultat):
        dossier = os.path.expanduser('~/argos_essais/simulation')
        os.makedirs(dossier, exist_ok=True)
        base = os.path.join(dossier, time.strftime('%Y%m%d_%H%M%S') + '_' + self.nom)
        with open(base + '_bilan.json', 'w') as f:
            json.dump(resultat, f, ensure_ascii=False, indent=1)
        with open(base + '_mesures.csv', 'w', newline='') as f:
            ecrivain = csv.DictWriter(f, fieldnames=list(self.mesures[0]))
            ecrivain.writeheader()
            ecrivain.writerows(self.mesures)
        return base


def main():
    arguments = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    arguments.add_argument('parcours', choices=sorted(parcours.PARCOURS))
    arguments.add_argument('--graine', type=int, default=1, help='bruit reproductible')
    options = arguments.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') != '42':
        raise SystemExit('ROS_DOMAIN_ID=42 obligatoire : jamais le domaine du vrai robot.')
    rclpy.init()
    essai = Essai(options.parcours, options.graine)
    try:
        resultat = essai.essayer()
        print(json.dumps(resultat, ensure_ascii=False))
        print('Journal :', essai.enregistrer(resultat))
    finally:
        essai.commande('repos')
        essai.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
