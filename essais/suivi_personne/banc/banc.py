"""Banc de suivi : le vrai Nav2 suit une personne simulée, SANS carte ni placement.

Nav2 (contrôleur, planificateur, lisseur, collision_monitor) tourne pour de vrai, avec les
réglages du robot plus suivi.yaml. Deux mondes possibles :
  par défaut  : robot, LiDAR et obstacles calculés ici, en 2D (lancer.sh, dans Docker)
  --gazebo    : robot, LiDAR et obstacles de Gazebo (gazebo.launch.py, PC Ubuntu)
La décision est celle de ../suiveur.py. Ce que le banc ne simule PAS : la reconnaissance de
la bonne personne (toujours juste ici), les objets invisibles au LiDAR.
"""
import argparse
import json
import math
import os
import random
import sys

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav2_msgs.action import ComputePathToPose, FollowPath
from nav_msgs.msg import Odometry, Path
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from suiveur import couper, Suiveur  # noqa: E402

LIDAR_X = -0.023                          # m : place du LiDAR (robot.launch.py)
AVANT, ARRIERE, COTE = 0.19, -0.08, 0.0725   # m : contour du robot (nav2_robot.yaml)
JAMBE = 0.05                              # m : rayon d'une jambe
VUE = math.radians(87)                    # tête à 45° au plus, + la moitié du champ (42°)
PORTEE, RETARD, BRUIT = 5.0, 0.1, 0.05    # m, s, m : mesure caméra + LiDAR (essais 1 et 2)
CAS = ['ligne', 'cartons', 'porte', 'couloir', 'etroit', 'surprise', 'passant', 'demitour']


def boite(x, y, longueur, largeur):
    """Quatre murs (x1, y1, x2, y2) autour du point (x, y)."""
    g, d, b, h = x - longueur / 2, x + longueur / 2, y - largeur / 2, y + largeur / 2
    return [(g, b, d, b), (d, b, d, h), (d, h, g, h), (g, h, g, b)]


def monde(cas):
    """Boîtes (x, y, longueur, largeur) et chemin de la personne."""
    tout_droit = [(1.2, 0), (9, 0)]
    return {
        'ligne': ([], tout_droit),
        'cartons': ([(3, 0, .6, .6), (5.3, .1, .6, .6), (7, -.9, .5, .5)],
                    [(1.2, 0), (2.1, 0), (2.5, .75), (3.5, .75), (4.5, -.3), (4.9, -.65),
                     (5.8, -.65), (6.5, .2), (9, .2)]),
        'porte': ([(4.05, -1.5, .1, 5), (4.05, 2.9, .1, 2.2)],            # ouverture : 0,8 m
                  [(1.2, 0), (3.0, 1.4), (4.7, 1.4), (4.9, -1.5), (7, -2)]),
        'couloir': ([(2.3, -.65, 6.6, .1), (1.7, .65, 5.4, .1), (5.65, 2.7, .1, 6.6),
                     (4.35, 3.35, .1, 5.3)], [(1.2, 0), (5.0, 0), (5.0, 5.5)]),
        'etroit': ([(4.15, -1.65, .3, 3), (4.15, 1.65, .3, 3)], tout_droit),  # 0,3 m
        'surprise': ([], tout_droit),       # boîte posée à 45 cm devant le robot
        'passant': ([], tout_droit),        # quelqu'un coupe la route sans regarder
        'demitour': ([], [(1.2, 0), (5, 0), (5, .7), (-3, .7)]),
    }[cas]


def ecart(points, x, y, cap):
    """Distance du contour du robot au point le plus proche (m, négative : choc)."""
    if len(points) == 0:
        return 9.0
    c, s = math.cos(cap), math.sin(cap)
    dx, dy = points[:, 0] - x, points[:, 1] - y
    long, cote = c * dx + s * dy, np.abs(-s * dx + c * dy)
    a, b = np.maximum(ARRIERE - long, long - AVANT), cote - COTE
    dehors = np.hypot(np.maximum(a, 0), np.maximum(b, 0))
    return float(np.min(np.where((a < 0) & (b < 0), np.maximum(a, b), dehors)))


class Banc(Node):
    def __init__(self, cas, vitesse, **options):
        super().__init__('banc_suivi', **options)
        self.cas, self.allure = cas, vitesse
        boites, self.chemin = monde(cas)
        self.murs = [m for b in boites for m in boite(*b)]
        self.preparer_murs()
        self.cumul = [0.0]
        for a, b in zip(self.chemin, self.chemin[1:]):
            self.cumul.append(self.cumul[-1] + math.dist(a, b))
        self.s, self.passant, self.posee = 0.0, None, False
        self.x = self.y = self.cap = self.v = self.w = 0.0
        self.points, self.attente = None, []           # points du LiDAR, mesures en retard
        self.suiveur = Suiveur()
        self.trajet, self.calcul, self.dernier = None, None, None
        self.debut, self.journal, self.abandons, self.arrivee = None, [], 0, None
        self.suivre_chemin = ActionClient(self, FollowPath, 'follow_path')
        self.planifier = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self.pub_vitesse = self.create_publisher(Twist, 'cmd_vel_nav', 10)
        self.brancher()
        self.create_timer(0.1, self.mesurer)
        self.create_timer(0.2, self.suivre)

    def maintenant(self):
        return self.get_clock().now().nanoseconds / 1e9

    # --- Le monde simulé en 2D (remplacé par Gazebo avec --gazebo) -------------
    def brancher(self):
        self.ordre, self.recu = (0.0, 0.0), -9.0
        self.tf = TransformBroadcaster(self)
        fixe = TransformStamped()
        fixe.header.frame_id, fixe.child_frame_id = 'base_link', 'laser'
        fixe.header.stamp = self.get_clock().now().to_msg()
        fixe.transform.translation.x, fixe.transform.rotation.z = LIDAR_X, 1.0
        fixe.transform.translation.z, fixe.transform.rotation.w = 0.16, 0.0
        self.tf_fixe = StaticTransformBroadcaster(self)
        self.tf_fixe.sendTransform(fixe)
        self.pub_odom = self.create_publisher(Odometry, 'odom', 10)
        self.pub_scan = self.create_publisher(LaserScan, 'scan', qos_profile_sensor_data)
        self.create_subscription(Twist, 'cmd_vel', self.recevoir_ordre, 10)
        self.create_timer(0.05, self.rouler)
        self.create_timer(0.1, self.balayer)

    def recevoir_ordre(self, m):
        self.ordre, self.recu = (m.linear.x, m.angular.z), self.maintenant()

    def rouler(self):
        """Rampes et chien de garde de pont_moteurs (base.yaml)."""
        avance, rotation = self.ordre if self.maintenant() - self.recu < 0.3 else (0.0, 0.0)

        def rampe(avant, voulu, acceleration, freinage):
            accelere = abs(voulu) > abs(avant) and avant * voulu >= 0
            pas = (acceleration if accelere else freinage) * 0.05
            return avant + max(-pas, min(pas, voulu - avant))
        self.v, self.w = rampe(self.v, avance, 0.4, 1.0), rampe(self.w, rotation, 3.0, 6.0)
        self.x += self.v * math.cos(self.cap) * 0.05
        self.y += self.v * math.sin(self.cap) * 0.05
        self.cap += self.w * 0.05
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = 'odom', 'base_link'
        t.transform.translation.x, t.transform.translation.y = self.x, self.y
        t.transform.rotation.z = math.sin(self.cap / 2)
        t.transform.rotation.w = math.cos(self.cap / 2)
        self.tf.sendTransform(t)
        o = Odometry(header=t.header, child_frame_id='base_link')
        o.pose.pose.position.x, o.pose.pose.position.y = self.x, self.y
        o.pose.pose.orientation = t.transform.rotation
        o.twist.twist.linear.x, o.twist.twist.angular.z = self.v, self.w
        self.pub_odom.publish(o)
        self.avancer(0.05)

    def balayer(self):
        """Un tour de LiDAR : 720 points, comme le RPLIDAR C1."""
        x, y = self.x + LIDAR_X * math.cos(self.cap), self.y + LIDAR_X * math.sin(self.cap)
        pas = 2 * math.pi / 720
        angles = -math.pi + np.arange(720) * pas
        d = self.rayons(x, y, angles + self.cap + math.pi) + np.random.normal(0, 0.01, 720)
        d[(d < 0.1) | (d > 12)] = np.inf
        m = LaserScan(angle_min=-math.pi, angle_max=math.pi - pas, angle_increment=pas,
                      range_min=0.1, range_max=12.0, scan_time=0.1)
        m.header.frame_id, m.header.stamp = 'laser', self.get_clock().now().to_msg()
        m.ranges = d.astype(np.float32).tolist()
        self.pub_scan.publish(m)
        self.garder_points(d, angles + math.pi, LIDAR_X)

    def poser(self, x, y, longueur, largeur):
        self.murs = self.murs + boite(x, y, longueur, largeur)
        self.preparer_murs()

    # --- Commun aux deux mondes --------------------------------------------------
    def garder_points(self, distances, angles, lidar_x):
        ok, cap = np.isfinite(distances), angles + self.cap
        self.points = np.stack([
            self.x + lidar_x * math.cos(self.cap) + distances[ok] * np.cos(cap[ok]),
            self.y + lidar_x * math.sin(self.cap) + distances[ok] * np.sin(cap[ok])], 1)

    def preparer_murs(self):
        self.bords = np.vstack([np.empty((0, 2))] + [
            np.linspace(m[:2], m[2:], max(2, int(math.dist(m[:2], m[2:]) / 0.01)))
            for m in self.murs])

    def ecart(self, points):
        return ecart(points, self.x, self.y, self.cap)

    def personne(self):
        """Position et cap de la personne sur son chemin."""
        i = next((i for i, c in enumerate(self.cumul) if i and c >= self.s), len(self.cumul) - 1)
        a, b = self.chemin[i - 1], self.chemin[i]
        r = min(1.0, (self.s - self.cumul[i - 1]) / (self.cumul[i] - self.cumul[i - 1]))
        return (a[0] + r * (b[0] - a[0]), a[1] + r * (b[1] - a[1]),
                math.atan2(b[1] - a[1], b[0] - a[0]))

    def jambes(self):
        x, y, cap = self.personne()
        c, s = 0.1 * math.cos(cap), 0.1 * math.sin(cap)
        jambes = [(x - s, y + c), (x + s, y - c)]
        if self.passant:
            px, py = self.passant
            jambes += [(px - 0.1, py), (px + 0.1, py)]
        return jambes

    def rayons(self, x, y, angles, jambes=True):
        """Distance du premier obstacle dans chaque direction (inf : rien)."""
        d, c, s = np.full(len(angles), np.inf), np.cos(angles), np.sin(angles)
        for x1, y1, x2, y2 in self.murs:
            ex, ey = x2 - x1, y2 - y1
            with np.errstate(divide='ignore', invalid='ignore'):
                t = ((x1 - x) * ey - (y1 - y) * ex) / (c * ey - s * ex)
                u = ((x1 - x) * s - (y1 - y) * c) / (c * ey - s * ex)
            d = np.where((t > 0) & (u >= 0) & (u <= 1) & (t < d), t, d)
        for jx, jy in self.jambes() if jambes else []:
            b = (jx - x) * c + (jy - y) * s
            h = (jx - x) ** 2 + (jy - y) ** 2 - b * b
            t = b - np.sqrt(np.maximum(JAMBE ** 2 - h, 0))
            d = np.where((h < JAMBE ** 2) & (t > 0) & (t < d), t, d)
        return d

    def avancer(self, dt):
        """Fait vivre le monde, et note où tout se trouve."""
        if self.debut is None:
            return
        t = self.maintenant() - self.debut
        if t > 1.5:
            self.s += self.allure * dt
        if self.cas == 'surprise' and self.x > 2.5 and not self.posee:
            self.posee = True
            self.poser(self.x + AVANT + 0.6, self.y, 0.3, 0.4)
        if self.cas == 'passant' and self.x > 2.5 and not self.passant:
            self.passant = [self.x + AVANT + 0.75, self.y - 1.6]
        if self.passant:
            self.passant[1] += 0.8 * dt
        x, y, _ = self.personne()
        self.journal.append((
            t, self.x, self.y, self.cap, self.v, self.w, x, y,
            self.ecart(self.bords), self.ecart(np.array(self.jambes())) - JAMBE))
        if self.s >= self.cumul[-1] and self.arrivee is None:
            self.arrivee = t

    def mesurer(self):
        """Ce que donneraient la caméra et le LiDAR : bruit, retard, personne cachée."""
        if self.debut is None:
            return
        t = self.maintenant()
        x, y, _ = self.personne()
        angle, d = math.atan2(y - self.y, x - self.x), math.dist((x, y), (self.x, self.y))
        cote = abs(math.atan2(math.sin(angle - self.cap), math.cos(angle - self.cap)))
        cachee = self.rayons(self.x, self.y, np.array([angle]), jambes=False)[0] < d
        if self.passant and abs(self.passant[1] - self.y) < 0.25:
            cachee = True
        if not cachee and d < PORTEE and cote < VUE and random.random() < 0.95:
            self.attente.append((t, x + random.gauss(0, BRUIT), y + random.gauss(0, BRUIT)))
        while self.attente and t - self.attente[0][0] >= RETARD:
            self.suiveur.mesurer(*self.attente.pop(0))

    # --- Du suiveur à Nav2 -------------------------------------------------------
    def suivre(self):
        if self.debut is None:
            return
        t = self.maintenant()
        action = self.suiveur.decider(t, (self.x, self.y, self.cap), self.points,
                                      self.trajet is not None)
        if action is None:
            return
        if action[0] in ('arreter', 'chercher'):
            if self.trajet:
                self.trajet.cancel_goal_async()
                self.trajet = None
            if action[0] == 'chercher':
                m = Twist()
                m.angular.z = 0.5 * action[1]
                self.pub_vitesse.publish(m)
        elif action[0] == 'droit':
            self.envoyer(action[1])
        elif self.calcul is None or t - self.calcul > 1.0:
            self.calcul = t
            but = ComputePathToPose.Goal(planner_id='GridBased', use_start=False)
            but.goal.header.frame_id = 'odom'
            but.goal.pose.position.x, but.goal.pose.position.y = action[1]
            self.planifier.send_goal_async(but).add_done_callback(
                lambda f: f.result().get_result_async().add_done_callback(
                    lambda r: self.planifie(r, *action[1:])))

    def planifie(self, resultat, cible, garde):
        self.calcul = None
        poses = resultat.result().result.path.poses
        self.envoyer(couper([(p.pose.position.x, p.pose.position.y) for p in poses],
                            cible, garde))

    def envoyer(self, points):
        """Donne (ou remplace) le chemin suivi par le contrôleur de Nav2."""
        if not points:
            return
        chemin = Path()
        chemin.header.frame_id, chemin.header.stamp = 'odom', self.get_clock().now().to_msg()
        for x, y, cap in points:
            p = PoseStamped(header=chemin.header)
            p.pose.position.x, p.pose.position.y = float(x), float(y)
            p.pose.orientation.z, p.pose.orientation.w = math.sin(cap / 2), math.cos(cap / 2)
            chemin.poses.append(p)
        self.suivre_chemin.send_goal_async(FollowPath.Goal(
            path=chemin, controller_id='FollowPath', goal_checker_id='general_goal_checker',
            progress_checker_id='progress_checker')).add_done_callback(self.accepte)

    def accepte(self, futur):
        trajet = futur.result()
        if trajet.accepted:
            self.trajet = trajet
            trajet.get_result_async().add_done_callback(lambda r: self.fini(r, trajet))

    def fini(self, resultat, trajet):
        r = resultat.result()
        if r.status == GoalStatus.STATUS_ABORTED and r.result.error_code:
            self.abandons += 1            # code 0 : seulement remplacé par un chemin plus récent
        if self.trajet is trajet:
            self.trajet = None

    # --- Déroulement ---------------------------------------------------------------
    def tourner(self, duree):
        fin = self.maintenant() + duree
        while self.maintenant() < fin:
            rclpy.spin_once(self, timeout_sec=0.05)

    def essayer(self):
        for client in (self.suivre_chemin, self.planifier):
            if not client.wait_for_server(timeout_sec=60):
                raise SystemExit('Nav2 ne répond pas.')
        self.tourner(8.0)                 # Nav2 finit de s'activer
        self.debut = self.maintenant()
        self.tourner(self.cumul[-1] / self.allure + 16)
        j = np.array(self.journal)
        d = np.hypot(j[:, 1] - j[:, 6], j[:, 2] - j[:, 7])
        marche = (j[:, 0] > 5) & (j[:, 0] < (self.arrivee or 1e9))
        contact = j[:, 9] < 0.02
        return {'cas': self.cas, 'vitesse': self.allure, 'rejointe': bool(d[-1] < 1.6),
                'mediane': round(float(np.median(d[marche])), 2),
                'max': round(float(d[marche].max()), 2), 'fin': round(float(d[-1]), 2),
                'mur': round(float(j[:, 8].min()), 3),
                'contact': round(float(np.abs(j[contact, 4]).max()), 2) if contact.any() else None,
                'abandons': self.abandons}


def main():
    options = argparse.ArgumentParser(description='Suivre une personne sans carte')
    options.add_argument('cas', choices=CAS)
    options.add_argument('--vitesse', type=float, default=0.4, help='de la personne (m/s)')
    options.add_argument('--gazebo', action='store_true')
    options.add_argument('--journal', help='trajectoires (fichier .npy)')
    o = options.parse_args()
    if os.environ.get('ROS_DOMAIN_ID', '0') == '0':
        sys.exit('Refus : domaine ROS du vrai robot. Faire : export ROS_DOMAIN_ID=42')
    rclpy.init()
    if o.gazebo:
        from monde_gazebo import Gazebo
        banc = Gazebo(o.cas, o.vitesse)
    else:
        banc = Banc(o.cas, o.vitesse)
    print('RES ' + json.dumps(banc.essayer()), flush=True)
    if o.journal:
        np.save(o.journal, np.array(banc.journal))


if __name__ == '__main__':
    main()
