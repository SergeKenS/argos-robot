# Superpose le LiDAR à la carte (position AMCL) : points rouges = scan, bleu = robot.
# Mesure l'accord : part des points du scan à moins de 10 cm d'un mur de la carte.
import math, time, yaml, cv2, numpy as np, rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
info = yaml.safe_load(open('/home/serge/Documents/Projet/argos_ws/maps/maison.yaml'))
img = cv2.imread('/home/serge/Documents/Projet/argos_ws/maps/' + info['image'], -1)
res, (ox, oy, _) = info['resolution'], info['origin']; H = img.shape[0]
murs = (img < 50).astype(np.uint8)
dist_mur = cv2.distanceTransform(1 - murs, cv2.DIST_L2, 5) * res
rclpy.init(); n = rclpy.create_node('regard'); tf = Buffer(); TransformListener(tf, n); s = {}
n.create_subscription(LaserScan, '/scan', lambda m: s.__setitem__('m', m), qos_profile_sensor_data)
f = time.time() + 6
while time.time() < f:
    rclpy.spin_once(n, timeout_sec=0.1)
    if 'm' in s and tf.can_transform('map', 'laser', rclpy.time.Time()): break
m = s['m']; t = tf.lookup_transform('map', 'laser', rclpy.time.Time()).transform
lx, ly = t.translation.x, t.translation.y; la = 2 * math.atan2(t.rotation.z, t.rotation.w)
vue = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR); vue = cv2.resize(vue, None, fx=4, fy=4, interpolation=cv2.INTER_NEAREST)
pix = lambda X, Y: (int((X - ox) / res * 4), int((H - (Y - oy) / res) * 4))
bons = total = 0; proches = []
for i, r in enumerate(m.ranges):
    if not math.isfinite(r) or r < 0.05: continue
    a = la + m.angle_min + i * m.angle_increment; X, Y = lx + r * math.cos(a), ly + r * math.sin(a)
    ci, cj = int((X - ox) / res), H - 1 - int((Y - oy) / res)
    if 0 <= cj < H and 0 <= ci < img.shape[1]:
        total += 1; d = dist_mur[cj, ci]; bons += d < 0.10
        if d >= 0.20 and r < 2.0: proches.append((r, math.degrees(m.angle_min + i * m.angle_increment)))
    cv2.circle(vue, pix(X, Y), 2, (0, 0, 255), -1)
cv2.circle(vue, pix(lx, ly), 6, (255, 0, 0), -1)
cv2.line(vue, pix(lx, ly), pix(lx - 0.4 * math.cos(la), ly - 0.4 * math.sin(la)), (255, 0, 0), 2)  # avant = -x du LiDAR
x0, y0 = pix(lx, ly); cv2.imwrite('/tmp/regard.png', vue[max(0, y0 - 360):y0 + 360, max(0, x0 - 360):x0 + 360])
print(f'Accord LiDAR / carte : {100 * bons / max(total, 1):.0f} % des {total} points à moins de 10 cm d\u2019un mur de la carte')
print(f'Points à moins de 2 m qui ne sont PAS sur la carte (> 20 cm d\u2019un mur) : {len(proches)}', 
      ('; le plus proche ' + f'{min(proches)[0]:.2f} m' ) if proches else '')
