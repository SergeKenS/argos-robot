"""Le même banc avec Gazebo : robot (TurtleBot3), LiDAR et obstacles simulés en 3D."""
import atexit
import math
import os
import subprocess
import tempfile

from ament_index_python.packages import get_package_prefix
from banc import Banc, boite, monde
from nav_msgs.msg import Odometry
import numpy as np
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.srv import SetEntityPose
from sensor_msgs.msg import LaserScan

MONDE = 'banc'
LIDAR_X = -0.064          # m : place du LiDAR sur le TurtleBot3
RAYON = 0.22              # m : robot_radius de nav2_params.yaml
MODULES = [('physics', 'Physics'), ('user-commands', 'UserCommands'),
           ('scene-broadcaster', 'SceneBroadcaster'), ('imu', 'Imu')]


def forme(nom, pose, geometrie, choc=True):
    """Un objet fixe, en SDF."""
    solide = f'<collision name="c"><geometry>{geometrie}</geometry></collision>' if choc else ''
    return (f'<model name="{nom}"><static>true</static><pose>{pose}</pose><link name="l">{solide}'
            f'<visual name="v"><geometry>{geometrie}</geometry></visual></link></model>')


def cube(nom, x, y, longueur, largeur):
    return forme(nom, f'{x} {y} 0.4 0 0 0',
                 f'<box><size>{longueur} {largeur} 0.8</size></box>')


def ecrire_monde(cas):
    """Fichier SDF du cas demandé (lu par gazebo.launch.py)."""
    modules = ''.join(f'<plugin filename="gz-sim-{f}-system" name="gz::sim::systems::{n}"/>'
                      for f, n in MODULES)
    modules += ('<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">'
                '<render_engine>ogre2</render_engine></plugin>')
    sol = '<plane><normal>0 0 1</normal><size>40 40</size></plane>'
    cylindre = '<cylinder><radius>0.05</radius><length>0.8</length></cylinder>'
    objets = [forme('sol', '0 0 0 0 0 0', sol)]
    objets += [cube(f'boite{i}', *b) for i, b in enumerate(monde(cas)[0])]
    objets += [cube('surprise', 0, -15, 0.3, 0.4)]
    objets += [forme(f'jambe{i}', f'{i} -15 0.4 0 0 0', cylindre, choc=False) for i in range(4)]
    with tempfile.NamedTemporaryFile('w', suffix='.sdf', delete=False) as f:
        f.write(f'<?xml version="1.0"?><sdf version="1.9"><world name="{MONDE}">{modules}'
                '<light type="directional" name="s"><direction>-0.5 0.1 -0.9</direction></light>'
                + ''.join(objets) + '</world></sdf>')
    return f.name


class Gazebo(Banc):
    def __init__(self, cas, vitesse):
        super().__init__(cas, vitesse,
                         parameter_overrides=[Parameter('use_sim_time', value=True)])

    def brancher(self):
        programme = 'lib/ros_gz_bridge/parameter_bridge'
        pont = subprocess.Popen(
            [os.path.join(get_package_prefix('ros_gz_bridge'), programme),
             f'/world/{MONDE}/set_pose@ros_gz_interfaces/srv/SetEntityPose'])
        atexit.register(pont.terminate)
        self.deplacer = self.create_client(SetEntityPose, f'/world/{MONDE}/set_pose')
        self.create_subscription(Odometry, 'odom', self.lire_odom, 10)
        self.create_subscription(LaserScan, 'scan', self.lire_scan, qos_profile_sensor_data)
        self.create_timer(0.1, self.vivre)

    def lire_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.x, self.y, self.cap = p.x, p.y, 2 * math.atan2(q.z, q.w)
        self.v, self.w = m.twist.twist.linear.x, m.twist.twist.angular.z

    def lire_scan(self, m):
        d = np.array(m.ranges)
        d[(d < m.range_min) | (d > m.range_max)] = np.inf
        self.garder_points(d, m.angle_min + np.arange(len(d)) * m.angle_increment, LIDAR_X)

    def vivre(self):
        self.avancer(0.1)
        for i, (x, y) in enumerate(self.jambes()):
            self.placer(f'jambe{i}', x, y)

    def placer(self, nom, x, y):
        r = SetEntityPose.Request()
        r.entity.name, r.entity.type = nom, r.entity.MODEL
        r.pose.position.x, r.pose.position.y, r.pose.position.z = float(x), float(y), 0.4
        r.pose.orientation.w = 1.0
        self.deplacer.call_async(r)

    def poser(self, x, y, longueur, largeur):
        self.placer('surprise', x, y)
        self.murs = self.murs + boite(x, y, longueur, largeur)
        self.preparer_murs()

    def ecart(self, points):
        if len(points) == 0:
            return 9.0
        return float(np.min(np.hypot(points[:, 0] - self.x, points[:, 1] - self.y))) - RAYON
