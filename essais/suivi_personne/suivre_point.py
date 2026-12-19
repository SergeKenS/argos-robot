"""Essai 3 : Nav2 sait-il suivre une cible qui bouge, en restant à environ 1 m ?

SIMULATION SEULEMENT. Une fausse personne marche le long d'un chemin libre de la carte,
s'arrête, repart, revient vers le robot, puis s'éloigne. Sa position est publiée sur
/goal_update, comme le fera le rôle Suivi ; Nav2 conduit avec follow_point.xml.

Sur le PC Ubuntu, simulation lancée, robot placé :
  python3 suivre_point.py --vitesse 0.4
  python3 suivre_point.py --vitesse 0.4 --corps    # deux jambes visibles par le LiDAR

La simulation doit être isolée du vrai robot (README.md, problème 5) :
  export ROS_DOMAIN_ID=42      # celui du robot : 0
"""
import argparse
import math
import os
import signal
import statistics
import subprocess
import sys
import time

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from ros_gz_interfaces.srv import SetEntityPose
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

ARBRE = os.path.join(get_package_share_directory('nav2_bt_navigator'),
                     'behavior_trees', 'follow_point.xml')
MONDE = 'warehouse'
PERIODE = 0.2            # s : position de la personne publiée 5 fois par seconde
AVANCE = 1.5             # m : la personne part devant le robot
JAMBES = """<sdf version="1.9"><model name="personne"><static>true</static><link name="l">
<visual name="g"><pose>0 0.12 0.4 0 0 0</pose><geometry><cylinder><radius>0.05</radius>
<length>0.8</length></cylinder></geometry></visual>
<visual name="d"><pose>0 -0.12 0.4 0 0 0</pose><geometry><cylinder><radius>0.05</radius>
<length>0.8</length></cylinder></geometry></visual></link></model></sdf>"""


class Marcheur:
    """La fausse personne : une position le long d'un chemin (liste de points x, y)."""

    def __init__(self, chemin):
        self.chemin = chemin
        self.cumul = [0.0]       # distance parcourue à chaque point du chemin
        for a, b in zip(chemin, chemin[1:]):
            self.cumul.append(self.cumul[-1] + math.dist(a, b))
        self.s = 0.0             # où elle en est (m depuis le début du chemin)

    @property
    def longueur(self):
        return self.cumul[-1]

    def avancer(self, metres):
        self.s = min(max(self.s + metres, 0.0), self.longueur)

    def position(self):
        for i in range(1, len(self.chemin)):
            if self.cumul[i] >= self.s:
                troncon = self.cumul[i] - self.cumul[i - 1]
                r = (self.s - self.cumul[i - 1]) / troncon if troncon else 0.0
                (x1, y1), (x2, y2) = self.chemin[i - 1], self.chemin[i]
                return x1 + r * (x2 - x1), y1 + r * (y2 - y1)
        return self.chemin[-1]


class Essai:
    def __init__(self, corps):
        self.nav = BasicNavigator()
        self.nav.set_parameters([Parameter('use_sim_time', value=True)])
        self.tf = Buffer()
        self.ecoute = TransformListener(self.tf, self.nav)
        self.pub = self.nav.create_publisher(PoseStamped, '/goal_update', 10)
        # Le répartiteur ne connaît pas cet essai : sans commande, il mettrait Nav2 en veille.
        self.eveil = self.nav.create_publisher(String, '/argos/commande', 10)
        self.scan = None
        self.nav.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 'scan', m),
                                     qos_profile_sensor_data)
        self.corps = None
        if corps:
            self.creer_corps()

    def creer_corps(self):
        """Deux jambes dans Gazebo, déplacées par un service relié à ROS."""
        sdf = JAMBES.replace('\n', ' ').replace('"', '\\"')
        subprocess.run(['gz', 'service', '-s', f'/world/{MONDE}/create', '--reqtype',
                        'gz.msgs.EntityFactory', '--reptype', 'gz.msgs.Boolean',
                        '--timeout', '3000', '--req',
                        f'sdf: "{sdf}", pose: {{position: {{x: 0, y: 0, z: -5}}}}'], check=True)
        service = f'/world/{MONDE}/set_pose'
        self.pont = subprocess.Popen(
            ['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
             f'{service}@ros_gz_interfaces/srv/SetEntityPose'], start_new_session=True)
        self.corps = self.nav.create_client(SetEntityPose, service)
        if not self.corps.wait_for_service(timeout_sec=15):
            raise SystemExit('Gazebo ne répond pas : corps impossible à déplacer.')

    def robot(self):
        """Position (x, y) du robot sur la carte, ou None."""
        try:
            t = self.tf.lookup_transform('map', 'base_link', Time()).transform.translation
            return t.x, t.y
        except TransformException:
            return None

    def visible(self, personne):
        """Vrai si le LiDAR voit quelque chose à moins de 60 cm de la personne.

        Large : la position d'AMCL peut s'écarter de celle de Gazebo de 30 cm et plus.
        """
        try:
            t = self.tf.lookup_transform('map', self.scan.header.frame_id, Time()).transform
        except (TransformException, AttributeError):
            return False
        cap = 2 * math.atan2(t.rotation.z, t.rotation.w)
        for i, d in enumerate(self.scan.ranges):
            if self.scan.range_min < d < self.scan.range_max:
                a = cap + self.scan.angle_min + i * self.scan.angle_increment
                point = (t.translation.x + d * math.cos(a), t.translation.y + d * math.sin(a))
                if math.dist(point, personne) < 0.6:
                    return True
        return False

    def pose(self, x, y, cap=0.0):
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.header.stamp = self.nav.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        p.pose.orientation.z, p.pose.orientation.w = math.sin(cap / 2), math.cos(cap / 2)
        return p

    def attendre(self, secondes):
        """Attend en temps simulé, en laissant ROS travailler."""
        fin = self.nav.get_clock().now().nanoseconds + secondes * 1e9
        while self.nav.get_clock().now().nanoseconds < fin:
            rclpy.spin_once(self.nav, timeout_sec=0.02)

    def annoncer(self, personne):
        """Publie la position de la personne (cap : du robot vers elle), bouge son corps."""
        x, y = personne
        rx, ry = self.robot() or personne
        but = self.pose(x, y, math.atan2(y - ry, x - rx))
        self.pub.publish(but)
        if self.corps:
            demande = SetEntityPose.Request()
            demande.entity.name, demande.entity.type = 'personne', demande.entity.MODEL
            demande.pose = but.pose
            self.corps.call_async(demande)
        return but

    def phase(self, nom, marcheur, vitesse, duree):
        """Fait marcher la personne ; renvoie les distances robot-personne."""
        self.eveil.publish(String(data='repos'))     # compte comme une activité
        distances, vues, echecs = [], [], 0
        depart = self.robot()
        debut = self.nav.get_clock().now().nanoseconds
        while (self.nav.get_clock().now().nanoseconds - debut) / 1e9 < duree:
            marcheur.avancer(vitesse * PERIODE)
            but = self.annoncer(marcheur.position())
            if self.nav.isTaskComplete():        # Nav2 a abandonné : on relance
                echecs += 1
                self.nav.goToPose(but, behavior_tree=ARBRE)
            self.attendre(PERIODE)
            if self.robot():
                distances.append(math.dist(self.robot(), marcheur.position()))
                vues.append(self.visible(marcheur.position()))
        print(f'{nom:34s} distance médiane {statistics.median(distances):.2f} m, '
              f'de {min(distances):.2f} à {max(distances):.2f}, fin {distances[-1]:.2f} ; '
              f'robot déplacé de {math.dist(depart, self.robot()):.1f} m ; '
              f'abandons de Nav2 : {echecs} ; '
              f'vue par le LiDAR : {100 * sum(vues) / len(vues):.0f} %', flush=True)

    def fermer(self):
        self.nav.cancelTask()
        if self.corps:
            os.killpg(self.pont.pid, signal.SIGTERM)     # ros2 run et le pont lui-même
            subprocess.run(['gz', 'service', '-s', f'/world/{MONDE}/remove', '--reqtype',
                            'gz.msgs.Entity', '--reptype', 'gz.msgs.Boolean', '--timeout',
                            '3000', '--req', 'name: "personne", type: MODEL'], check=False)


def main():
    options = argparse.ArgumentParser(description='Suivre une cible mobile avec Nav2')
    options.add_argument('--vitesse', type=float, default=0.4, help='marche (m/s)')
    options.add_argument('--vers', type=float, nargs=2, default=(-7.23, -12.95),
                         help='où va la personne (x y sur la carte)')
    options.add_argument('--corps', action='store_true', help='jambes vues par le LiDAR')
    o = options.parse_args()
    if os.environ.get('ROS_DOMAIN_ID', '0') == '0':
        sys.exit('Refus : simulation non isolée du vrai robot (voir en tête de fichier).')

    rclpy.init()
    essai = Essai(o.corps)
    limite = time.monotonic() + 15
    while essai.robot() is None and time.monotonic() < limite:
        rclpy.spin_once(essai.nav, timeout_sec=0.1)
    if essai.robot() is None:
        sys.exit('Position du robot inconnue : le placer sur la carte.')

    # La personne marche sur un chemin libre, calculé par Nav2 lui-même.
    chemin = essai.nav.getPath(essai.pose(*essai.robot()), essai.pose(*o.vers), use_start=True)
    if chemin is None:
        sys.exit('Pas de chemin libre vers cette destination.')
    marcheur = Marcheur([(p.pose.position.x, p.pose.position.y) for p in chemin.poses])
    marcheur.avancer(AVANCE)
    print(f'chemin de {marcheur.longueur:.1f} m ; personne à {o.vitesse} m/s, '
          f'{"avec" if o.corps else "sans"} corps visible par le LiDAR')
    try:
        essai.nav.goToPose(essai.annoncer(marcheur.position()), behavior_tree=ARBRE)
        moitie = (marcheur.longueur - AVANCE - 2) / 2 / o.vitesse
        essai.phase('elle marche', marcheur, o.vitesse, moitie)
        essai.phase('elle s\'arrête', marcheur, 0.0, 15)
        essai.phase('elle repart', marcheur, o.vitesse, moitie)
        essai.phase('elle s\'arrête', marcheur, 0.0, 12)
        essai.phase('elle revient vers le robot (0,6 m)', marcheur, -0.2, 3)
        essai.phase('elle reste tout près', marcheur, 0.0, 10)
        essai.phase('elle repart', marcheur, o.vitesse, 2.5 / o.vitesse)
        essai.phase('elle s\'arrête', marcheur, 0.0, 10)
    finally:
        essai.fermer()


if __name__ == '__main__':
    main()
