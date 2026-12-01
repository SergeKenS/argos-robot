# 3 tours d'après les encodeurs seuls (aucun SLAM), en ralentissant à la fin pour
# s'arrêter juste. Comparer à l'œil avec un repère au sol (vérifie l'entraxe).
# Lancer avec pont_moteurs en marche : python3 essais/lidar/trois_tours.py
import math, time, rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
rclpy.init(); n = rclpy.create_node('trois_tours'); etat = {}
n.create_subscription(Odometry, 'odom', lambda m: etat.__setitem__('odom', m), 10)
pub = n.create_publisher(Twist, 'cmd_vel', 10)
def attendre(d):
    f = time.time() + d
    while time.time() < f: rclpy.spin_once(n, timeout_sec=0.01)
def cap():
    q = etat['odom'].pose.pose.orientation; return 2 * math.atan2(q.z, q.w)
attendre(3)
BUT = 3 * 2 * math.pi; tourne = 0.0; avant = cap(); t = Twist()
while tourne < BUT:
    reste = BUT - tourne
    t.angular.z = 0.4 if reste > math.radians(25) else 0.12   # lent sur les derniers 25°
    pub.publish(t); attendre(0.05)
    c = cap(); tourne += (c - avant + math.pi) % (2 * math.pi) - math.pi; avant = c
pub.publish(Twist()); attendre(0.3); pub.publish(Twist()); attendre(2)
c = cap(); tourne += (c - avant + math.pi) % (2 * math.pi) - math.pi
print(f'Tourné selon les encodeurs : {math.degrees(tourne):.1f}° (but 1080°)')
