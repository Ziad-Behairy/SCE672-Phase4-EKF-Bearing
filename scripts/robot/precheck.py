import time, rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
rclpy.init(); n = rclpy.create_node('precheck'); pub = n.create_publisher(Twist, 'cmd_vel', 10)
rx, wmax, poses = [], [0.0], []
import math
def od(m):
    rx.append(time.time()); q = m.pose.pose.orientation
    poses.append((m.pose.pose.position.x, m.pose.pose.position.y, 2 * math.atan2(q.z, q.w)))
n.create_subscription(Odometry, 'odom', od, 50)
def js(m):
    if len(m.velocity) >= 4: wmax[0] = max(wmax[0], max(abs(v) for v in m.velocity[:4]))
n.create_subscription(JointState, 'joint_states', js, 10)
n.create_timer(0.3, lambda: pub.publish(Twist()))
t0 = time.time()
while time.time() - t0 < 10: rclpy.spin_once(n, timeout_sec=0.05)
g = [b - a for a, b in zip(rx, rx[1:])]
moved = math.hypot(poses[-1][0] - poses[0][0], poses[-1][1] - poses[0][1]); turned = abs(math.degrees(poses[-1][2] - poses[0][2]))
ok = len(rx) > 50 and max(g) < 1.5 and moved < 0.005 and turned < 0.5
print(f'odom {len(rx)} msgs/10 s, max gap {max(g):.2f} s, robot moved {moved*1000:.1f} mm, turned {turned:.2f} deg (peak wheel reading {wmax[0]:.1f} rad/s) ->', 'OK' if ok else 'NOT OK')
raise SystemExit(0 if ok else 1)
