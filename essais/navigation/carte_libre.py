# Cherche, depuis la position AMCL du robot, les directions dégagées sur la carte :
# ligne droite où chaque case a au moins MARGE m de vide autour. Image : /tmp/libre.png
import math, sys, time, yaml, cv2, numpy as np, rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
MARGE, LONGUEUR = float(sys.argv[1]) if len(sys.argv) > 1 else 0.35, 3.0
info = yaml.safe_load(open('/home/serge/Documents/Projet/argos_ws/maps/maison.yaml'))
img = cv2.imread('/home/serge/Documents/Projet/argos_ws/maps/' + info['image'], -1)
res, (ox, oy, _) = info['resolution'], info['origin']
libre = (img > 250).astype(np.uint8)                      # blanc = libre (gris = inconnu, noir = obstacle)
dist = cv2.distanceTransform(libre, cv2.DIST_L2, 5) * res # distance au premier non-libre, en m
rclpy.init(); n = rclpy.create_node('carte_libre'); p = {}
q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
n.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', lambda m: p.__setitem__('m', m), q)
f = time.time() + 5
while 'm' not in p and time.time() < f: rclpy.spin_once(n, timeout_sec=0.1)
pose = p['m'].pose.pose; x, y = pose.position.x, pose.position.y
cap = 2 * math.atan2(pose.orientation.z, pose.orientation.w)
case = lambda X, Y: (int((X - ox) / res), img.shape[0] - 1 - int((Y - oy) / res))
cx, cy = case(x, y)
print(f'Robot : x {x:.2f} y {y:.2f} cap {math.degrees(cap):.0f}° ; dégagement autour de lui {dist[cy, cx]:.2f} m')
vue = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
resultats = []
for deg in range(0, 360, 10):
    a = math.radians(deg); libre_jusqua = 0.0
    for k in range(1, int(LONGUEUR / res) + 1):
        X, Y = x + k * res * math.cos(a), y + k * res * math.sin(a); i, j = case(X, Y)
        if not (0 <= j < img.shape[0] and 0 <= i < img.shape[1]) or dist[j, i] < MARGE: break
        libre_jusqua = k * res
    resultats.append((deg, libre_jusqua))
    fin = case(x + libre_jusqua * math.cos(a), y + libre_jusqua * math.sin(a))
    cv2.line(vue, (cx, cy), fin, (0, 160, 0) if libre_jusqua >= 2.5 else (0, 0, 220), 1)
cv2.arrowedLine(vue, (cx, cy), case(x + 0.5 * math.cos(cap), y + 0.5 * math.sin(cap)), (255, 0, 0), 2)
cv2.imwrite('/tmp/libre.png', cv2.resize(vue, None, fx=4, fy=4, interpolation=cv2.INTER_NEAREST))
ecart = lambda deg: abs((deg - math.degrees(cap) + 180) % 360 - 180)
bons = sorted([r for r in resultats if r[1] >= 2.5], key=lambda r: ecart(r[0]))
print('Directions dégagées sur 2,5 m (les plus proches du cap actuel d\u2019abord) :',
      ', '.join(f'{d}° ({l:.1f} m)' for d, l in bons[:8]) or 'aucune')
print('Meilleures longueurs :', ', '.join(f'{d}°:{l:.1f}' for d, l in sorted(resultats, key=lambda r: -r[1])[:6]))
