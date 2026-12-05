#!/usr/bin/env python3
"""Simulated RoboMaster EP for Phase 4: stands in for the robomaster_ros driver, nothing else changes.

Same topics as the driver: subscribes cmd_vel, publishes odom (nav_msgs/Odometry, pose in the driver's odom frame),
camera/image_color (sensor_msgs/Image, 1280x720 bgr8) and range_0 (sensor_msgs/Range). The real tag_detector and
drive_node run against it unchanged.

What is simulated (numbers in sim/world.yaml, per-trial values drawn from --seed):
  chassis   first-order speed lag (coasts after the stop), cmd_vel timeout 0.6 s like the driver, a per-trial turning
            disturbance while moving; the driver's +x points AWAY from the camera (drive_sign -1 on the real robot)
  odometry  distance scale error (a fixed one for the floor + per-trial variation), gyro yaw-rate bias, position
            noise, the odom frame does not start at zero, and with some probability one pose glitch (a jump)
  camera    pinhole with the course alpha, the vertical tag rendered in perspective at camera height from the TRUE
            pose, sensor noise, motion blur, one frame of latency; the tag leaves the image if the geometry says so
  start     placement error on the marks
On exit (SIGINT) the TRUE final pose in the marks frame is written to --truth-out (what a perfect tape would read).

    python3 sim/robomaster_sim.py --seed 101 --truth-out /tmp/truth.json
    python3 sim/robomaster_sim.py --tag-rel-lens 1.00 0.40 --truth-out /tmp/t.json     # alpha-check scene
"""
import argparse
import json
import math
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Range

HERE = Path(__file__).resolve().parent


class Camera:
    """Renders the vertical tag (black square on a white card) into a 1280x720 frame from the true robot pose."""

    def __init__(self, w, cam, tag_xy, tag_normal_angle, rng):
        self.c = cam
        self.W, self.H = int(cam['width']), int(cam['height'])
        lay = w['layout']
        self.h = lay['cam_height']
        self.tag = np.array([tag_xy[0], tag_xy[1], lay['cam_height']])
        n = np.array([math.cos(tag_normal_angle), math.sin(tag_normal_angle), 0.0])     # tag faces this way
        self.right = np.array([-n[1], n[0], 0.0])           # viewer's right when looking at the tag's face
        self.up = np.array([0.0, 0.0, 1.0])
        self.s, self.card = lay['tag_size'], lay['card_size']
        marker = cv2.imread(str(HERE / 'tag36h11_id3_8x8.png'), cv2.IMREAD_GRAYSCALE)
        self.marker = cv2.resize(marker, (160, 160), interpolation=cv2.INTER_NEAREST)
        self.white = np.full((16, 16), 255, np.uint8)
        # a room-like background: vertical gradient, a floor, a few soft shapes
        yy = np.linspace(0, 1, self.H)[:, None]
        bg = (150 - 40 * yy) * np.ones((1, self.W))
        bg[int(self.H * 0.62):, :] = 95
        for _ in range(12):
            x0, y0 = rng.integers(0, self.W - 200), rng.integers(0, int(self.H * 0.6))
            bg[y0:y0 + rng.integers(40, 200), x0:x0 + rng.integers(40, 300)] += rng.normal(0, 18)
        self.bg = cv2.GaussianBlur(np.clip(bg, 0, 255).astype(np.uint8), (0, 0), 3)
        self.rng = rng

    def project(self, pose, cam_offset, pts):
        x, y, th = pose
        c = np.array([x + cam_offset * math.cos(th), y + cam_offset * math.sin(th), self.h])
        f, l = np.array([math.cos(th), math.sin(th), 0.0]), np.array([-math.sin(th), math.cos(th), 0.0])
        out = []
        for p in pts:
            r = p - c
            Z = r @ f
            if Z < 0.05:
                return None
            out.append((self.c['u0'] + self.c['alpha'] * (-(r @ l)) / Z, self.c['v0'] + self.c['alpha'] * (-r[2]) / Z))
        return np.float32(out)

    def quad(self, size):
        a, b = self.right * size / 2, self.up * size / 2
        return [self.tag - a + b, self.tag + a + b, self.tag + a - b, self.tag - a - b]   # TL, TR, BR, BL

    def paste(self, img, src, dst):
        h, w = src.shape
        M = cv2.getPerspectiveTransform(np.float32([[0, 0], [w, 0], [w, h], [0, h]]), dst)
        warped = cv2.warpPerspective(src, M, (self.W, self.H), flags=cv2.INTER_LINEAR)
        mask = cv2.warpPerspective(np.full((h, w), 255, np.uint8), M, (self.W, self.H), flags=cv2.INTER_LINEAR)
        m = mask.astype(np.float32) / 255
        return (img * (1 - m) + warped * m).astype(np.uint8)

    def render(self, pose, cam_offset, speed):
        img = self.bg.copy()
        for src, size in ((self.white, self.card), (self.marker, self.s)):
            dst = self.project(pose, cam_offset, self.quad(size))
            if dst is not None and np.all(np.abs(dst) < 1e5):
                img = self.paste(img, src, dst)
        L = int(round(self.c['blur_px_per_mps'] * abs(speed)))
        if L >= 2:
            img = cv2.filter2D(img, -1, np.ones((1, L), np.float32) / L)
        img = np.clip(img + self.rng.normal(0, self.c['pixel_noise'], img.shape), 0, 255).astype(np.uint8)
        return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)


class SimRobot(Node):

    def __init__(self, a):
        super().__init__('robomaster_sim')
        w = yaml.safe_load(Path(a.world).read_text())
        rng = np.random.default_rng(a.seed)
        self.w, self.rng = w, rng
        od, ch, pl = w['odometry'], w['chassis'], w['placement']
        self.cam_offset = w['robot']['cam_offset']
        if a.tag_rel_lens:                                   # alpha check: robot exactly on the marks
            self.pose = np.zeros(3)
            fwd, left = a.tag_rel_lens
            tag = (self.cam_offset + fwd, left)
            normal = math.atan2(-left, -fwd)                 # facing the lens
        else:
            self.pose = np.array([rng.normal(0, pl['sigma_xy']), rng.normal(0, pl['sigma_xy']),
                                  rng.normal(0, pl['sigma_theta'])])
            tag = w['layout']['tag']
            normal = math.atan2(-tag[1], -tag[0]) + math.radians(w['layout']['tag_facing_deg'])
        self.start = self.pose.copy()
        self.scale = od['scale_day'] + rng.normal(0, od['scale_sigma'])
        self.gyro_bias = rng.normal(0, od['gyro_bias_sigma'])
        self.yaw_dist = rng.normal(0, ch['yaw_disturb_sigma'])
        self.glitch_at = rng.uniform(0.2, 1.0) if rng.random() < od['glitch_prob'] else None
        self.tau = ch['tau']
        self.odom = np.array(od['start_pose'], float)        # driver odom frame pose
        self.v = self.wz = 0.0
        self.cmd = (0.0, 0.0)
        self.cmd_time = -1e9
        self.travel = 0.0
        self.t = 0.0
        self.camera = Camera(w, w['camera'], tag, normal, rng)
        self.pending = None
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.img_pub = self.create_publisher(Image, 'camera/image_color', qos_profile_sensor_data)
        self.tof_pub = self.create_publisher(Range, 'range_0', qos_profile_sensor_data)
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        self.dt = 0.01
        self.last_phys = None
        self.last_odom_pub = -1e9
        self.create_timer(self.dt, self.physics)
        self.create_timer(1.0 / od['rate'], self.publish_odom)
        self.create_timer(1.0 / w['camera']['fps'], self.publish_image)
        self.create_timer(0.1, self.publish_tof)
        self.truth = dict(seed=a.seed, start=[float(v) for v in self.start], odom_scale_error=float(self.scale),
                          gyro_bias=float(self.gyro_bias), yaw_disturbance=float(self.yaw_dist),
                          glitch_at_m=self.glitch_at, tag_true=list(map(float, tag)))
        self.get_logger().info(f'sim robot seed {a.seed}: start error ({self.start[0]*1000:+.1f} mm, '
                               f'{self.start[1]*1000:+.1f} mm, {math.degrees(self.start[2]):+.2f} deg), odometry scale '
                               f'{self.scale*100:+.2f} %, gyro bias {self.gyro_bias:+.4f} rad/s')

    def on_cmd(self, m):
        self.cmd = (-m.linear.x, m.angular.z)                # camera-forward = driver -x
        self.cmd_time = self.t

    def physics(self):
        # real elapsed time, not the nominal timer period: under load (rendering + detection) the timer runs late,
        # and a fixed dt would make the simulated robot slower than real time
        now = self.get_clock().now().nanoseconds * 1e-9
        dt = min(max(now - self.last_phys, 0.0), 0.1) if self.last_phys is not None else 0.0
        self.last_phys = now
        if dt <= 0.0:
            return
        self.t += dt
        v_cmd, w_cmd = self.cmd if self.t - self.cmd_time < 0.6 else (0.0, 0.0)    # chassis_timeout 0.6
        k = dt / self.tau
        self.v += k * (v_cmd - self.v)
        self.wz += k * (w_cmd - self.wz)
        w_true = self.wz + self.yaw_dist * min(abs(self.v) / 0.15, 1.0)
        x, y, th = self.pose
        ds, dth = self.v * dt, w_true * dt
        self.pose = np.array([x + ds * math.cos(th), y + ds * math.sin(th), th + dth])
        self.travel += abs(ds)
        # odometry: what the wheels and gyro report, in the driver's frame (+x away from the camera)
        ds_o, dth_o = ds * (1 + self.scale), dth + self.gyro_bias * dt
        ox, oy, oyaw = self.odom
        self.odom = np.array([ox - ds_o * math.cos(oyaw), oy - ds_o * math.sin(oyaw), oyaw + dth_o])

    def publish_odom(self):
        # the driver publishes at a steady rate: never two messages bunched together after a stalled timer
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last_odom_pub < 0.7 / self.w['odometry']['rate']:
            return
        self.last_odom_pub = now
        m = Odometry()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id, m.child_frame_id = 'odom', 'base_link'
        n = self.w['odometry']['noise_m']
        x, y = self.odom[0] + self.rng.normal(0, n), self.odom[1] + self.rng.normal(0, n)
        if self.glitch_at is not None and self.travel >= self.glitch_at:
            x += self.w['odometry']['glitch_jump']           # one wild pose, like the real driver's glitch
            self.glitch_at = None
            self.get_logger().warn('odometry pose glitch injected')
        m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y)
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(self.odom[2] / 2), math.cos(self.odom[2] / 2)
        m.twist.twist.linear.x = float(-self.v)
        m.twist.twist.angular.z = float(self.wz)
        self.odom_pub.publish(m)

    def publish_image(self):
        stamp = self.get_clock().now().to_msg()
        frame = self.camera.render(self.pose, self.cam_offset, self.v)
        if self.pending is not None:                         # one frame of latency, stamped at capture
            img, st = self.pending
            m = Image()
            m.header.stamp, m.header.frame_id = st, 'camera'
            m.height, m.width, m.encoding, m.step = img.shape[0], img.shape[1], 'bgr8', img.shape[1] * 3
            m.data = img.tobytes()
            self.img_pub.publish(m)
        self.pending = (frame, stamp)

    def publish_tof(self):
        m = Range()
        m.header.stamp = self.get_clock().now().to_msg()
        m.range = 3.0                                        # nothing in front of the robot
        self.tof_pub.publish(m)

    def write_truth(self, path):
        x, y, th = self.pose
        self.truth.update(final=dict(x=float(x), y=float(y), theta=float(th)), sim_time=self.t)
        Path(path).write_text(json.dumps(self.truth, indent=2))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--world', default=str(HERE / 'world.yaml'))
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--truth-out', required=True)
    ap.add_argument('--tag-rel-lens', type=float, nargs=2, metavar=('FORWARD', 'LEFT'))
    a = ap.parse_args()
    rclpy.init()
    node = SimRobot(a)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.write_truth(a.truth_out)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
