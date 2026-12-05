#!/usr/bin/env bash
source ~/rm_setup.sh >/dev/null 2>&1 && source ~/ros2_ws/install/setup.bash && cd ~/sce672_phase4
python3 - <<'PY'
import math, rclpy
from std_msgs.msg import Float64MultiArray
rclpy.init(); n = rclpy.create_node('live_beta')
target = math.degrees(math.atan2(0.44, 2.01 + 0.007))
def cb(m):
    b = math.degrees(m.data[1])
    print(f'\r  tag angle now: {b:+6.2f} deg    should be about {target:+.2f} deg    difference {b-target:+5.2f} deg   ', end='', flush=True)
n.create_subscription(Float64MultiArray, 'tag/bearing', cb, 10)
print('Live tag angle (Ctrl+C to close)')
rclpy.spin(n)
PY
exec bash
