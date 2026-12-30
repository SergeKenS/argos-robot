# Sauve la position AMCL (sauver) ou la redonne à AMCL après un redémarrage (replacer).
import json, os, sys, time, rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
F = os.path.expanduser('~/argos_journaux/nav/pose.json')
rclpy.init(); n = rclpy.create_node('replacer')
q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
if sys.argv[1] == 'sauver':
    p = {}
    n.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', lambda m: p.__setitem__('m', m), q)
    f = time.time() + 5
    while 'm' not in p and time.time() < f: rclpy.spin_once(n, timeout_sec=0.1)
    o = p['m'].pose.pose
    json.dump([o.position.x, o.position.y, o.orientation.z, o.orientation.w], open(F, 'w')); print('sauvée', o.position.x, o.position.y)
else:
    x, y, z, w = json.load(open(F))
    pub = n.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
    m = PoseWithCovarianceStamped(); m.header.frame_id = 'map'
    m.pose.pose.position.x, m.pose.pose.position.y = x, y
    m.pose.pose.orientation.z, m.pose.pose.orientation.w = z, w
    m.pose.covariance[0] = m.pose.covariance[7] = 0.01; m.pose.covariance[35] = 0.01   # 10 cm, 6°
    # Attendre qu'AMCL écoute (sinon le message se perd), puis vérifier qu'il a pris la position.
    recu = {}
    n.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', lambda r: recu.__setitem__('m', r), q)
    f = time.time() + 20
    while pub.get_subscription_count() == 0 and time.time() < f: rclpy.spin_once(n, timeout_sec=0.1)
    pris = False
    while not pris and time.time() < f:
        m.header.stamp = n.get_clock().now().to_msg(); pub.publish(m)
        fin = time.time() + 1.0
        while time.time() < fin: rclpy.spin_once(n, timeout_sec=0.1)
        r = recu.get('m')
        pris = r is not None and abs(r.pose.pose.position.x - x) < 0.05 and abs(r.pose.pose.position.y - y) < 0.05
    print('replacée' if pris else 'ÉCHEC : position refusée par AMCL', x, y)
