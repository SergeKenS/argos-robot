# Sauve la position AMCL (sauver) ou la redonne à AMCL après un redémarrage (replacer).
import json, sys, time, rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
F = '/home/serge/argos_claude/nav/pose.json'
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
    time.sleep(1.0)
    for _ in range(3):
        m.header.stamp = n.get_clock().now().to_msg(); pub.publish(m); time.sleep(0.5)
    print('replacée', x, y)
