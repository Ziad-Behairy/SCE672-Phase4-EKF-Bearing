#!/usr/bin/env python3
"""CI only (never on the robot): a fake RoboMaster for a ROS 2 smoke test of the drive node and launch file.

Integrates cmd_vel into a pose in the DRIVER frame (camera side = driver -x, as on the real robot: drive_sign -1),
publishes /odom at 20 Hz with a 3 % odometry scale error, and publishes tag/bearing at 10 Hz computed from the TRUE
pose (as the tag detector would). Writes the true final pose to the file given as argv[1] when stopped.
"""
import json
import math
import random
import sys
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from ekf_bearing.ekf import expected_bearing  # noqa: E402
from ekf_bearing.params import load_params  # noqa: E402


class FakeRobot(Node):
    def __init__(self):
        super().__init__('fake_robot')
        self.prm = load_params()
        self.x = self.y = self.yaw = 0.0          # true pose, driver frame
        self.ox = self.oy = 0.0                   # odometry pose (scaled), driver frame
        self.v = self.w = 0.0
        self.t = 0.0
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.tag_pub = self.create_publisher(Float64MultiArray, 'tag/bearing', 10)
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        self.create_timer(0.05, self.step)
        self.create_timer(0.1, self.tag)

    def on_cmd(self, m):
        self.v, self.w = m.linear.x, m.angular.z

    def step(self):
        dt = 0.05
        self.t += dt
        dx, dy = self.v * math.cos(self.yaw) * dt, self.v * math.sin(self.yaw) * dt
        self.x += dx
        self.y += dy
        self.ox += 1.03 * dx
        self.oy += 1.03 * dy
        self.yaw += (self.w + 0.002) * dt         # small heading drift for the heading hold to fight
        m = Odometry()
        now = self.get_clock().now().to_msg()
        m.header.stamp = now
        m.pose.pose.position.x, m.pose.pose.position.y = self.ox, self.oy
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(self.yaw / 2), math.cos(self.yaw / 2)
        self.odom_pub.publish(m)

    def true_trial_pose(self):
        return [-self.x, -self.y, self.yaw]       # trial frame: +x = camera side = driver -x

    def tag(self):
        beta = expected_bearing(self.true_trial_pose(), self.prm['tag'], self.prm['robot']['cam_offset'])
        beta += random.gauss(0.0, 0.001)
        cam = self.prm['camera']
        u = cam['u0'] - cam['alpha'] * math.tan(beta)
        stamp = self.get_clock().now().nanoseconds * 1e-9
        self.tag_pub.publish(Float64MultiArray(data=[u, beta, 60.0, stamp]))


def main():
    rclpy.init()
    node = FakeRobot()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        Path(sys.argv[1]).write_text(json.dumps(dict(zip(('x', 'y', 'theta'), node.true_trial_pose()))))
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
