# Tours complets sur place, lents (0,4 rad/s), en relevant la position du robot vue par SLAM
# (transformation map -> base_link). Position du LiDAR juste : le robot reste sur place.
# Compare aussi l'angle tourné selon SLAM et selon les encodeurs (vérifie l'entraxe).
# Lancé par tour_sur_place.sh (nombre de tours en argument, 1 par défaut).
import math, sys, time, rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformListener
from geometry_msgs.msg import PoseWithCovarianceStamped
rclpy.init(); n = rclpy.create_node('tour_sur_place')
tf = Buffer(); TransformListener(tf, n)
etat = {}
n.create_subscription(Odometry, 'odom', lambda m: etat.__setitem__('odom', m), 10)
pub = n.create_publisher(Twist, 'cmd_vel', 10)
nb_pose = [0]
n.create_subscription(PoseWithCovarianceStamped, 'pose', lambda m: nb_pose.__setitem__(0, nb_pose[0] + 1), 10)
def attendre(d):
    f = time.time() + d
    while time.time() < f: rclpy.spin_once(n, timeout_sec=0.02)
TOURS = int(sys.argv[1]) if len(sys.argv) > 1 else 1
ENTRAXE = 0.122   # m, valeur actuelle de base.yaml
def pose():
    t = tf.lookup_transform('map', 'base_link', rclpy.time.Time()).transform
    return t.translation.x, t.translation.y
def cap_slam():
    q = tf.lookup_transform('map', 'base_link', rclpy.time.Time()).transform.rotation
    return 2 * math.atan2(q.z, q.w)
def ecart(a, b):
    return (a - b + math.pi) % (2 * math.pi) - math.pi
def cap():
    q = etat['odom'].pose.pose.orientation; return 2 * math.atan2(q.z, q.w)
fin = time.time() + 20
while time.time() < fin:
    attendre(0.5)
    if 'odom' in etat and tf.can_transform('map', 'base_link', rclpy.time.Time()): break
else:
    sys.exit('SLAM pas prêt')
attendre(2)
depart = pose(); points = [depart]; tourne = 0.0; avant = cap()
tourne_slam = 0.0; avant_slam = cap_slam()
o0 = etat['odom'].pose.pose.position
t = Twist(); t.angular.z = 0.4
while tourne < TOURS * 2 * math.pi:
    pub.publish(t); attendre(0.1)
    c = cap(); tourne += ecart(c, avant); avant = c
    c = cap_slam(); tourne_slam += ecart(c, avant_slam); avant_slam = c
    points.append(pose())
pub.publish(Twist()); attendre(0.5); pub.publish(Twist()); attendre(2.5)
c = cap(); tourne += ecart(c, avant)
c = cap_slam(); tourne_slam += ecart(c, avant_slam)
points.append(pose())
print(f'  angle tourné : encodeurs {math.degrees(tourne):.1f}°, SLAM {math.degrees(tourne_slam):.1f}° '
      f'(écart {100*(tourne_slam/tourne - 1):+.2f} %) ; entraxe qui accorderait les encodeurs : '
      f'{1000*ENTRAXE*tourne/tourne_slam:.1f} mm (actuel {1000*ENTRAXE:.0f} mm)')
o1 = etat['odom'].pose.pose.position
cx = sum(p[0] for p in points) / len(points); cy = sum(p[1] for p in points) / len(points)
rayon = sum(math.hypot(p[0] - cx, p[1] - cy) for p in points) / len(points)
ecart_max = max(math.hypot(p[0] - depart[0], p[1] - depart[1]) for p in points)
print(f'  {len(points)} positions ; rayon moyen du tracé {100*rayon:.1f} cm ; écart max au départ {100*ecart_max:.1f} cm ; '
      f'écart final {100*math.hypot(points[-1][0]-depart[0], points[-1][1]-depart[1]):.1f} cm ; '
      f'déplacement selon les encodeurs {100*math.hypot(o1.x-o0.x, o1.y-o0.y):.1f} cm')
c = tf.lookup_transform('map', 'odom', rclpy.time.Time()).transform
print(f'  correction de SLAM (map -> odom) en fin de tour : {100*math.hypot(c.translation.x, c.translation.y):.1f} cm, '
      f'{math.degrees(2*math.atan2(c.rotation.z, c.rotation.w)):+.1f}° ; {nb_pose[0]} positions publiées par SLAM')
