"""Phase 4 drive node: straight drive past the tag, live bearing EKF, trial logging.

    WAIT    stand still until /odom runs and the detector has given `fixes_before_start` tag fixes
    DRIVE   straight, `path_length` on the ODOMETRY distance, heading held on the ODOMETRY yaw (never on the tag,
            so the camera stays an independent sensor for the filter)
    STOP    zero command until the wheels stand still
    SETTLE  `settle_time` s standing still (the robot may still coast; every /odom increment keeps being logged)
    DONE    summary.json written, node exits (the launch file then shuts the detector down)

Every /odom message -> one log row ('odom', ds, dtheta) and one EKF prediction (13B.3).
Every tag fix       -> one log row ('cam', u_px, beta) and one EKF correction (13A.4, 13A.5).
The log is data/trials/trial_NN/log.csv in the exact scripts/replay.py format, so the replay reproduces the
live filter; summary.json holds the final odometry-only pose, the EKF pose and P.

Subscribes: odom (nav_msgs/Odometry), tag/bearing (std_msgs/Float64MultiArray from tag_detector),
            range_0 (sensor_msgs/Range, front ToF, safety stop only)
Publishes:  cmd_vel, ekf/state = [x, y, theta, sigma_x, sigma_y, sigma_theta, odo_x, odo_y, odo_theta, mode]
All numbers: config/params.yaml of the repo (single source).
"""
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Range
from std_msgs.msg import Float64MultiArray

from rm_bearing_ekf.core import (DONE, DRIVE, SETTLE, STOP, WAIT, DriveController, OdomIncrements, TrialLog,
                                 archive_existing, find_repo_root, import_ekf, stamp_to_sec, trial_dir,
                                 yaw_from_quaternion)

MODES = [WAIT, DRIVE, STOP, SETTLE, DONE]


class BearingDriveNode(Node):

    def __init__(self):
        super().__init__('bearing_drive')
        self.trial = int(self.declare_parameter('trial', 0).value)
        self.calib = bool(self.declare_parameter('calib', False).value)
        self.root = find_repo_root(self.declare_parameter('repo_root', '').value)
        self.ekf_mod, params_mod = import_ekf(self.root)
        self.prm = params_mod.load_params(self.root / 'config' / 'params.yaml')
        drive = dict(self.prm['drive'])
        if self.calib:
            drive['fixes_before_start'] = 0          # calibration drives do not need the tag
        self.drive_cfg = drive

        self.folder = trial_dir(self.root, self.trial, self.calib)
        old = archive_existing(self.folder)
        if old:
            self.get_logger().warn(f'{self.folder.name} existed: moved the old run to {old}')
        self.log = TrialLog(self.folder)

        self.ekf = params_mod.make_ekf(self.prm)
        self.odo = OdomIncrements.from_params(drive)
        self.odo_pose = np.zeros(3)                    # odometry alone, same motion model, never corrected
        self.ctrl = DriveController(self.prm['path_length'], drive)
        self.have_odom = False
        self.last_odom_rx = None                       # PC time of the last /odom message (stall watchdog)
        self.odom_stale = float(drive.get('odom_stale', 0.30))
        self.stall_pauses = 0
        # The driver calls the SDK's drive_speed for every cmd_vel and WAITS for the robot's ack inside the same loop
        # that publishes /odom and the camera: at 20 Hz one late ack froze both for seconds (2026-12-05, zero-speed
        # test: 20 stalls in 20 s at 20 Hz, none without cmd_vel). Send only on change, plus a keep-alive.
        self.cmd_keepalive = float(drive.get('cmd_keepalive', 0.20))
        self.last_cmd = None
        self.last_cmd_time = -1e9
        self.in_stall = False
        self.tof = None
        self.n_cam = self.n_cam_rejected = 0
        self.last_gain = None
        self.finished = False

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.state_pub = self.create_publisher(Float64MultiArray, 'ekf/state', 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, 50)
        self.create_subscription(Float64MultiArray, 'tag/bearing', self.on_tag, 50)
        self.create_subscription(Range, 'range_0', self.on_tof, qos_profile_sensor_data)

        self.t_start_unix = time.time()
        self.t0 = self.t_prev = self.now()
        self.next_print = 0.0
        self.create_timer(1.0 / drive['control_rate'], self.tick)
        tag = self.prm['tag']
        kind = 'Calibration drive' if self.calib else 'Trial'
        self.get_logger().info(
            f'{kind} {self.trial}: drive {self.prm["path_length"]:.2f} m, tag at ({tag[0]:.3f}, {tag[1]:.3f}) m, '
            f'cam_offset {self.prm["robot"]["cam_offset"]:.3f} m, alpha {self.prm["camera"]["alpha"]:.1f} px. '
            f'Logging to {self.folder}')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def t(self):
        return self.now() - self.t0

    # ------------------------------------------------------------ sensors
    def on_odom(self, msg):
        if self.finished:
            return
        self.have_odom = True
        self.last_odom_rx = self.now()
        p = msg.pose.pose
        inc = self.odo.update(stamp_to_sec(msg.header.stamp), p.position.x, p.position.y,
                              yaw_from_quaternion(p.orientation))
        if inc is None:
            return
        ds, dth = inc
        self.odo_pose = self.ekf_mod.motion(self.odo_pose, ds, dth)
        self.ekf.predict(ds, dth)                                   # 13B.3
        self.log.odom(self.t(), ds, dth)

    def on_tag(self, msg):
        if self.finished or len(msg.data) < 2:
            return
        u_px, beta = float(msg.data[0]), float(msg.data[1])
        rep = self.ekf.correct(beta)                                # 13A.4, 13A.5 (gated)
        self.log.cam(self.t(), u_px, beta)
        self.n_cam += 1
        if rep['accepted']:
            self.last_gain = rep['K']
        else:
            self.n_cam_rejected += 1

    def on_tof(self, msg):
        self.tof = float(msg.range)

    # ------------------------------------------------------------ loop
    def tick(self):
        if self.finished:
            return
        now = self.now()
        dt = min(max(now - self.t_prev, 1e-3), 0.2)
        self.t_prev = now
        stalled = self.last_odom_rx is not None and now - self.last_odom_rx > self.odom_stale
        if stalled and self.ctrl.mode == DRIVE:
            # No /odom: the robot would drive blind (2026-12-05: it reached the wall). Hold still until data returns.
            self.send(0.0, 0.0)
            if not self.in_stall:
                self.in_stall = True
                self.stall_pauses += 1
                self.get_logger().warn(f'/odom stalled {now - self.last_odom_rx:.2f} s: holding still')
            return
        if self.in_stall:
            self.in_stall = False
            self.get_logger().info('/odom back: driving on')
        before = self.ctrl.mode
        n_fixes = self.n_cam - self.n_cam_rejected
        speed, turn = self.ctrl.update(now, dt, self.odo.travelled, self.odo.heading, n_fixes, self.have_odom,
                                       self.tof, self.odo.speed)
        self.send(speed, turn)
        if self.ctrl.mode != before:
            why = f' ({self.ctrl.stop_reason})' if self.ctrl.mode in (STOP, DONE) and self.ctrl.stop_reason else ''
            self.get_logger().info(f'{before} -> {self.ctrl.mode}{why}')

        x = self.ekf.x
        sx, sy, sth = self.ekf.sigmas()
        self.state_pub.publish(Float64MultiArray(data=[float(v) for v in (
            *x, sx, sy, sth, *self.odo_pose, MODES.index(self.ctrl.mode))]))
        t = self.t()
        if t >= self.next_print:
            print(f't={t:5.1f}s {self.ctrl.mode:6s} EKF x={x[0]:.3f}±{sx:.3f} y={x[1]:+.3f}±{sy:.3f} '
                  f'th={math.degrees(x[2]):+.1f}deg | odom x={self.odo_pose[0]:.3f} y={self.odo_pose[1]:+.3f} '
                  f'| cam {self.n_cam} ({self.n_cam_rejected} gated) glitches {self.odo.glitches}', flush=True)
            self.next_print += 0.5
            self.log.flush()
        if self.ctrl.mode == DONE:
            self.finish()

    def send(self, speed, turn, force=False):
        now = self.now()
        cmd_pair = (round(speed, 3), round(turn, 3))
        stop_now = cmd_pair == (0.0, 0.0) and self.last_cmd != (0.0, 0.0)    # a stop never waits
        if not (force or stop_now) and now - self.last_cmd_time < self.cmd_keepalive:
            return                                                        # at most 1/cmd_keepalive = 5 Hz
        self.last_cmd, self.last_cmd_time = cmd_pair, now
        cmd = Twist()
        cmd.linear.x = float(self.drive_cfg['drive_sign'] * speed)
        cmd.angular.z = float(turn)
        self.cmd_pub.publish(cmd)

    # ------------------------------------------------------------ end
    def finish(self, reason=None):
        if self.finished:
            return
        self.finished = True
        for _ in range(5):                                          # repeat: one message may get lost on Wi-Fi
            self.send(0.0, 0.0, force=True)
        if reason:
            self.ctrl.stop_reason = reason
        x, P = self.ekf.x, self.ekf.P
        sx, sy, sth = self.ekf.sigmas()
        summary = {
            'trial': self.trial, 'calibration_drive': self.calib,
            'valid': bool(self.ctrl.valid), 'stop_reason': self.ctrl.stop_reason,
            'path_length': self.prm['path_length'],
            'odom_only_final': [float(v) for v in self.odo_pose],          # x, y, theta (m, m, rad)
            'odom_travelled': float(self.odo.travelled),
            'stall_pauses': int(self.stall_pauses),
            'ekf_final': [float(v) for v in x],
            'ekf_sigma_final': [float(sx), float(sy), float(sth)],
            'P_final': [[float(v) for v in row] for row in P],
            'K_last_accepted': None if self.last_gain is None else [float(v) for v in self.last_gain],
            'n_odom_increments': self.odo.n, 'n_odom_glitches': self.odo.glitches,
            'n_cam': self.n_cam, 'n_cam_gated': self.n_cam_rejected,
            't_start_unix': self.t_start_unix,                              # wall clock of t = 0 in log.csv (video)
            'drive_time_s': None if self.ctrl.drive_started is None else self.now() - self.ctrl.drive_started,
            'params': self.prm,
        }
        path = self.log.write_summary(summary)
        o = self.odo_pose
        self.get_logger().info(
            f'{"Drive" if self.calib else "Trial"} {self.trial} done ({self.ctrl.stop_reason}). '
            f'odometry ({o[0]:.3f}, {o[1]:+.3f}) m, EKF ({x[0]:.3f}±{sx:.3f}, {x[1]:+.3f}±{sy:.3f}) m. {path}')
        if self.calib:
            print('NEXT: tape the drive, then answer scripts/calib_odom.py (it is waiting for you).', flush=True)
        elif self.ctrl.valid:
            print(f'NEXT: tape the final robot centre, then run:\n  python3 scripts/add_measurement.py {self.trial} '
                  f'--front-rear <X_front> <Y_front> <Y_rear>    (or: add_measurement.py {self.trial} <x> <y>)',
                  flush=True)
        else:
            print(f'NOT VALID ({self.ctrl.stop_reason}). Put the robot back on the marks and run trial {self.trial} '
                  f'again: ros2 launch rm_bearing_ekf bearing_ekf.launch.py trial:={self.trial}', flush=True)

    def shutdown(self):
        for _ in range(5):
            self.send(0.0, 0.0)
        if not self.finished:
            self.finish('interrupted (Ctrl+C)')


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)     # keep rclpy alive so the stop goes out
    node = BearingDriveNode()
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()                                             # zero command whatever happened
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
