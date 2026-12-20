"""Va-et-vient du corps sur place, pour les essais de la tête. LES ROUES TOURNENT.

Passe par le rôle Manuel avec LiDAR, comme la page : le robot ralentit devant un obstacle et
ses roues se libèrent si ce programme se tait. Arrêt définitif si :
  - STOP sur la page (onglet Manuel), ou le robot change de mode ;
  - il s'est déplacé de plus de DERIVE, ou a tourné de plus de ANGLE_MAX ;
  - l'odométrie se tait.
"""
import math
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

AMPLITUDE = 20.0            # ° de chaque côté
DERIVE = 0.12               # m
ANGLE_MAX = 35.0            # °
ROTATION_MAX = 1.3          # rad/s
GAIN = 2.0                  # rad/s par radian d'écart à la courbe voulue


class Pivot:
    def __init__(self, noeud, vitesse):
        """Vitesse : rotation la plus rapide de chaque va-et-vient (°/s)."""
        self.noeud, self.pulsation = noeud, vitesse / AMPLITUDE
        self.etat, self.pose, self.heure = None, None, 0.0
        self.depart, self.debut, self.raison = None, None, None
        dernier = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = noeud.create_publisher(Twist, '/argos/manuel/corps', 10)
        self.commande = noeud.create_publisher(String, '/argos/commande', 10)
        noeud.create_subscription(Twist, '/argos/manuel/corps', self.recevoir_ordre, 10)
        noeud.create_subscription(String, '/argos/etat', self.recevoir_etat, dernier)
        noeud.create_subscription(Odometry, '/odom', self.recevoir_odom, 10)
        noeud.create_timer(0.05, self.tourner)

    def recevoir_etat(self, m):
        self.etat = m.data
        if self.debut is not None and m.data != 'MANUEL lidar':
            self.arreter(f'le robot est passé en {m.data}')

    def recevoir_ordre(self, m):
        # Ce programme n'envoie jamais un vrai 0 pendant le mouvement : c'est la page.
        if self.debut is not None and m.linear.x == 0 and m.angular.z == 0:
            self.arreter('STOP reçu')

    def recevoir_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.pose, self.heure = (p.x, p.y, 2 * math.atan2(q.z, q.w)), time.monotonic()

    def demarrer(self):
        """Passe en Manuel avec LiDAR, puis commence. À appeler hors du fil de ROS."""
        self.commande.publish(String(data='manuel lidar'))
        fin = time.monotonic() + 10
        while self.etat != 'MANUEL lidar' or self.pose is None:
            if time.monotonic() > fin:
                raise SystemExit(f'Le robot n\'est pas passé en Manuel (état : {self.etat}).')
            time.sleep(0.05)
        time.sleep(1.0)
        self.raison, self.depart, self.debut = None, self.pose, time.monotonic()

    def tourner(self):
        if self.debut is None:
            return
        if time.monotonic() - self.heure > 0.3:
            return self.arreter('odométrie muette')
        x, y, cap = self.pose
        tourne = math.remainder(cap - self.depart[2], 2 * math.pi)
        if math.dist((x, y), self.depart[:2]) > DERIVE:
            return self.arreter('le robot s\'est déplacé')
        if abs(tourne) > math.radians(ANGLE_MAX):
            return self.arreter('il a trop tourné')
        t = time.monotonic() - self.debut
        ampleur = math.radians(AMPLITUDE) * min(1.0, t / 4)         # départ progressif
        voulu = ampleur * math.sin(self.pulsation * t)
        rotation = (ampleur * self.pulsation * math.cos(self.pulsation * t)
                    + GAIN * (voulu - tourne))
        rotation = max(-ROTATION_MAX, min(ROTATION_MAX, rotation))
        ordre = Twist()
        ordre.angular.z = rotation or 1e-6
        self.pub.publish(ordre)

    def arreter(self, raison='fini'):
        if self.debut is None:
            return
        self.debut, self.raison = None, raison
        self.pub.publish(Twist())               # vitesse 0 : le robot freine
        if raison != 'fini':
            print(f'PIVOT ARRÊTÉ : {raison}', flush=True)

    def finir(self):
        """Freine, puis rend le robot au repos."""
        self.arreter()
        for _ in range(8):
            self.pub.publish(Twist())
            time.sleep(0.05)
        self.commande.publish(String(data='repos'))
        time.sleep(0.2)
