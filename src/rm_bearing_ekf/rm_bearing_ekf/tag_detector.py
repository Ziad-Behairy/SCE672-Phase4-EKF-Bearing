"""Camera side of Phase 4: the bearing to ONE tag, from its image column only (adapted from Phase 3).

pupil-apriltags finds tag36h11 `target_id` in camera/image_color (720p, 1280 px wide). No pose, no intrinsics,
no range: only the column u of the tag centre is used, with the course pinhole value alpha from params.yaml:

    beta = atan((u0 - u) / alpha)          + = tag LEFT of the image centre (u < 640), same as +y = left

Published on tag/bearing (std_msgs/Float64MultiArray) as [u_px, beta, decision_margin, image_stamp_s].
Detections weaker than min_decision_margin are not published (blur, partial tag at the image edge).
Only the newest frame is processed; if the images stop for 2 s (Wi-Fi reconnect) the subscription is recreated.
save_frames_dir (optional): every processed frame, annotated (tag box, ID, u, beta), saved as <stamp_ns>.jpg
for scripts/make_video.py.
"""
import math
import os

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from pupil_apriltags import Detector
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Float64MultiArray

from rm_bearing_ekf.core import find_repo_root, import_ekf


class TagBearingDetector(Node):

    def __init__(self):
        super().__init__('tag_detector')
        root = find_repo_root(self.declare_parameter('repo_root', '').value)
        ekf_mod, params_mod = import_ekf(root)
        self.bearing_from_column = ekf_mod.bearing_from_column      # one formula, shared with the EKF code
        prm = params_mod.load_params(root / 'config' / 'params.yaml')
        det, cam = prm['detector'], prm['camera']
        self.target_id = int(det['target_id'])
        self.min_margin = float(det['min_decision_margin'])
        self.alpha, self.u0 = float(cam['alpha']), float(cam['u0'])
        self.image_topic = det.get('image_topic', 'camera/image_color')
        self.save_dir = os.path.expanduser(self.declare_parameter('save_frames_dir', '').value)
        if self.save_dir:
            os.makedirs(self.save_dir, exist_ok=True)

        self.detector = Detector(families='tag36h11', quad_decimate=float(det['quad_decimate']), refine_edges=True)
        self.bridge = CvBridge()
        self.latest_image = None
        self.n_frames = self.n_hits = self.n_weak = 0
        self.last_margin = None
        self.image_sub = None
        self.subscribe_camera()
        self.last_image_time = self.get_clock().now()
        self.pub = self.create_publisher(Float64MultiArray, 'tag/bearing', 10)
        self.debug_pub = self.create_publisher(Image, 'tag/debug_image', 1)
        self.create_timer(1.0 / float(det['rate']), self.process)
        self.create_timer(1.0, self.image_watchdog)
        self.create_timer(5.0, self.report)
        self.get_logger().info(f'Tag {self.target_id} on {self.image_topic}: beta = atan(({self.u0:.0f} - u)/'
                               f'{self.alpha:.1f}), min margin {self.min_margin:.0f}'
                               + (f', saving frames to {self.save_dir}' if self.save_dir else ''))

    def subscribe_camera(self):
        if self.image_sub is not None:
            self.destroy_subscription(self.image_sub)
        self.image_sub = self.create_subscription(Image, self.image_topic, self.on_image, qos_profile_sensor_data)

    def image_watchdog(self):
        silent = (self.get_clock().now() - self.last_image_time).nanoseconds * 1e-9
        if silent > 2.0:
            self.get_logger().warn(f'No camera image for {silent:.1f} s: re-subscribing')
            self.subscribe_camera()
            self.last_image_time = self.get_clock().now()

    def on_image(self, msg):
        self.latest_image = msg
        self.last_image_time = self.get_clock().now()

    def process(self):
        msg, self.latest_image = self.latest_image, None
        if msg is None:
            return
        self.n_frames += 1
        gray = self.bridge.imgmsg_to_cv2(msg, 'mono8')
        detections = self.detector.detect(gray)                     # no pose: the column is all we need
        target = next((d for d in detections if d.tag_id == self.target_id), None)
        reading = None
        if target is not None:
            self.last_margin = float(target.decision_margin)
            if target.decision_margin >= self.min_margin:
                u = float(target.center[0])
                beta = self.bearing_from_column(u, self.alpha, self.u0)
                stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
                self.pub.publish(Float64MultiArray(data=[u, beta, float(target.decision_margin), stamp]))
                self.n_hits += 1
                reading = (u, beta)
            else:
                self.n_weak += 1
        if self.debug_pub.get_subscription_count() > 0 or self.save_dir:
            self.annotate(msg, detections, reading)

    def annotate(self, msg, detections, reading):
        img = self.bridge.imgmsg_to_cv2(msg, 'bgr8').copy()
        h, w = img.shape[:2]
        cv2.line(img, (w // 2, 0), (w // 2, h), (255, 255, 255), 1)
        for det in detections:
            ok = det.tag_id == self.target_id and det.decision_margin >= self.min_margin
            color = (0, 200, 0) if ok else (0, 160, 255)
            cv2.polylines(img, [det.corners.astype(np.int32)], True, color, 3)
            cx, cy = det.center.astype(int)
            cv2.putText(img, f'ID {det.tag_id}', (cx - 30, cy - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.9, color, 2)
        if reading is not None:
            u, beta = reading
            cv2.line(img, (int(u), 0), (int(u), h), (0, 200, 0), 1)
            cv2.putText(img, f'u = {u:.1f} px   beta = {math.degrees(beta):+.2f} deg', (20, 40),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.1, (0, 200, 0), 3)
        if self.debug_pub.get_subscription_count() > 0:
            out = self.bridge.cv2_to_imgmsg(img, 'bgr8')
            out.header = msg.header
            self.debug_pub.publish(out)
        if self.save_dir:
            stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            small = cv2.resize(img, (640, 360), interpolation=cv2.INTER_AREA)
            cv2.imwrite(os.path.join(self.save_dir, f'{stamp_ns}.jpg'), small, [cv2.IMWRITE_JPEG_QUALITY, 85])

    def report(self):
        margin = '' if self.last_margin is None else f', last decision margin {self.last_margin:.0f}'
        self.get_logger().info(f'{self.n_frames / 5.0:.1f} frames/s, tag {self.target_id} published {self.n_hits}, '
                               f'too weak {self.n_weak}{margin}')
        self.n_frames = self.n_hits = self.n_weak = 0


def main():
    rclpy.init()
    node = TagBearingDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
