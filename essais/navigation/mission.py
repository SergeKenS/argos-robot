# Envoie des commandes au répartiteur (comme la page) et suit la mission seconde par
# seconde : état, chaque étage des ordres de vitesse, obstacle devant, gardien.
# Usage : python3 mission.py "ajouter base" "ajouter couloir 7.91 -7.93" "appel couloir"
import json, math, sys, time, rclpy
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from nav2_msgs.msg import CollisionMonitorState
rclpy.init(); n = rclpy.create_node('mission')
d = {'nav': 0.0, 'final': 0.0, 'roues': 0.0, 'w': 0.0, 'devant': float('nan'), 'gardien': '-', 'etat': '?'}
q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
n.create_subscription(String, '/argos/etat', lambda m: d.__setitem__('etat', m.data), q)
n.create_subscription(String, '/argos/journal', lambda m: print('   journal :', json.loads(m.data).get('texte')), 10)
n.create_subscription(Twist, 'cmd_vel_nav', lambda m: d.__setitem__('nav', m.linear.x), 10)
n.create_subscription(Twist, 'cmd_vel', lambda m: d.__setitem__('final', m.linear.x), 10)
def odo(m): d['roues'] = m.twist.twist.linear.x; d['w'] = m.twist.twist.angular.z; d['pos'] = m.pose.pose.position
n.create_subscription(Odometry, 'odom', odo, 10)
n.create_subscription(CollisionMonitorState, 'collision_monitor_state',
                      lambda m: d.__setitem__('gardien', f'{m.action_type}:{m.polygon_name}' if m.action_type else '-'), 10)
def scan(m):
    v = [r for i, r in enumerate(m.ranges) if math.isfinite(r) and r > 0
         and abs(((math.degrees(m.angle_min + i * m.angle_increment) % 360) - 180)) <= 20]
    d['devant'] = min(v) if v else float('nan')
n.create_subscription(LaserScan, '/scan', scan, qos_profile_sensor_data)
pub = n.create_publisher(String, '/argos/commande', 10)
def attendre(s):
    f = time.time() + s
    while time.time() < f: rclpy.spin_once(n, timeout_sec=0.05)
attendre(1.0)
f = time.time() + 10   # attendre que le répartiteur écoute, sinon la commande se perd
while pub.get_subscription_count() == 0 and time.time() < f: attendre(0.1)
for c in sys.argv[1:]:
    print('>>', c); pub.publish(String(data=c)); attendre(1.0)
t0 = time.time(); p0 = d.get('pos'); chemin = 0.0; avant = p0; vmax = 0; prochain = 0
print('   t  état              contrôleur  final  roues  rot°/s  devant  gardien')
while time.time() - t0 < 90:
    attendre(0.1)
    if d.get('pos') and avant: chemin += math.hypot(d['pos'].x - avant.x, d['pos'].y - avant.y); avant = d['pos']
    vmax = max(vmax, abs(d['roues']))
    if time.time() - t0 >= prochain:
        prochain += 1.0
        print(f'{time.time()-t0:4.0f}  {d["etat"]:16s}  {d["nav"]:9.2f}  {d["final"]:5.2f}  {d["roues"]:5.2f}  {math.degrees(d["w"]):6.0f}  {d["devant"]:6.2f}  {d["gardien"]}')
    if time.time() - t0 > 3 and not d['etat'].startswith(('APPEL', 'PATROUILLE', 'BASE', 'RETOUR')): break
print(f'Fin : état {d["etat"]} après {time.time()-t0:.0f} s ; chemin parcouru {chemin:.2f} m (encodeurs), vitesse max {vmax:.2f} m/s')
