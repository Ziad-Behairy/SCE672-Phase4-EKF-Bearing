"""Everything of the Phase 4 drive node that does not need ROS, so it is unit tested on any machine.

    OdomIncrements   /odom POSE messages -> signed increments (ds, dtheta) in the trial frame, with the Phase 3
                     glitch guard (impossible speed / turn rate / long gap -> pair skipped and counted)
    DriveController  WAIT -> DRIVE -> STOP -> SETTLE -> DONE. Straight drive of path_length on the ODOMETRY
                     distance, heading held on the ODOMETRY yaw. The tag never steers (independent sensor).
    TrialLog         data/trials/trial_NN/log.csv in the exact scripts/replay.py format + summary.json

Reused from Phase 3 (phase3_node.py, controller.py, trial_logger.py), cut down to a straight drive.
"""
import csv
import json
import math
import os
import shutil
import sys
import time
from pathlib import Path

LOG_COLUMNS = ['t', 'type', 'ds', 'dtheta', 'u_px', 'beta']      # scripts/replay.py reads exactly these

WAIT, DRIVE, STOP, SETTLE, DONE = 'WAIT', 'DRIVE', 'STOP', 'SETTLE', 'DONE'


# ---------------------------------------------------------------- repo and config
def find_repo_root(hint=''):
    """The Phase 4 repo (holds config/params.yaml and ekf_bearing/).

    Order: explicit hint (launch argument repo_root) -> $PHASE4_ROOT -> the real path of this file (colcon
    --symlink-install links back into the repo) -> the current directory and its parents."""
    candidates = []
    if hint:
        candidates.append(Path(os.path.expanduser(hint)))
    if os.environ.get('PHASE4_ROOT'):
        candidates.append(Path(os.path.expanduser(os.environ['PHASE4_ROOT'])))
    here = Path(__file__).resolve()
    candidates += list(here.parents)
    cwd = Path.cwd().resolve()
    candidates += [cwd, *cwd.parents]
    for c in candidates:
        if (c / 'config' / 'params.yaml').is_file() and (c / 'ekf_bearing' / 'ekf.py').is_file():
            return c.resolve()
    raise RuntimeError('Phase 4 repo not found: pass repo_root:=/path/to/repo or export PHASE4_ROOT=/path/to/repo')


def import_ekf(repo_root):
    """Make the repo's ekf_bearing package importable (single copy of the filter, no duplicate in ROS)."""
    root = str(repo_root)
    if root not in sys.path:
        sys.path.insert(0, root)
    import ekf_bearing.ekf as ekf_module
    import ekf_bearing.params as params_module
    return ekf_module, params_module


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def stamp_to_sec(stamp):
    return stamp.sec + 1e-9 * stamp.nanosec


# ---------------------------------------------------------------- odometry increments
class OdomIncrements:
    """Signed odometry increments from consecutive /odom poses (Phase 3 odom_source: pose).

    ds     = odom_v_sign * (displacement projected on the previous odom yaw)   + = toward the camera side
    dtheta = odom_w_sign * wrap(yaw - previous yaw)                             + = CCW
    The driver's +x points away from the camera (drive_sign -1), hence odom_v_sign -1 on this robot.
    """

    def __init__(self, v_sign=-1.0, w_sign=1.0, max_jump=0.25, max_dyaw=0.50):
        # The driver stamps /odom with the PC RECEIVE time, so after a Wi-Fi stall the queued poses arrive in a
        # burst with near-equal stamps: a speed test (ds/dt) would throw real motion away (2026-12-05, trial 1).
        # The pose is integrated on the robot, so a difference over a gap is still correct: only an impossible
        # JUMP between two consecutive messages is a glitch.
        self.v_sign, self.w_sign = float(v_sign), float(w_sign)
        self.max_jump, self.max_dyaw = float(max_jump), float(max_dyaw)
        self.prev = None            # (stamp, x, y, yaw) of the last pose
        self.glitches = 0
        self.n = 0                  # accepted increments
        self.travelled = 0.0        # sum of ds (odometry alone, never corrected)
        self.heading = 0.0          # sum of dtheta = odometry heading in the trial frame (0 at the start)
        self.speed = 0.0            # last accepted ds/dt (for the STOP "standing still" check)

    @classmethod
    def from_params(cls, drive):
        return cls(drive['odom_v_sign'], drive['odom_w_sign'], drive.get('odom_max_jump', 0.25),
                   drive.get('odom_max_dyaw', 0.50))

    def update(self, stamp, x, y, yaw):
        """One /odom pose. Returns (ds, dtheta) or None (first message, duplicate stamp, or glitch skipped)."""
        prev, self.prev = self.prev, (stamp, x, y, yaw)
        if prev is None:
            return None
        dt = stamp - prev[0]
        if dt < 0:
            self.prev = prev                                 # out-of-order message: keep the older pose
            return None                                      # (dt ~ 0 is a burst after a stall: still real motion)
        forward = (x - prev[1]) * math.cos(prev[3]) + (y - prev[2]) * math.sin(prev[3])
        dyaw = wrap(yaw - prev[3])
        if abs(forward) > self.max_jump or abs(dyaw) > self.max_dyaw:
            # Impossible for this robot: a pose glitch of the driver (Phase 3 trial 0: -0.72 m/s standing still)
            # or a Wi-Fi reconnect that restarted /odom. Skip the pair; the next message continues from here.
            self.glitches += 1
            return None
        ds, dth = self.v_sign * forward, self.w_sign * dyaw
        self.n += 1
        self.travelled += ds
        self.heading = wrap(self.heading + dth)
        self.speed = ds / max(dt, 0.05)                # a burst has dt ~ 0
        return ds, dth


# ---------------------------------------------------------------- drive state machine
def clamp(v, limit):
    return max(-limit, min(limit, v))


class DriveController:
    """WAIT (N tag fixes + odometry) -> DRIVE (path_length on odometry, heading hold on odometry yaw) ->
    STOP (zero command until the wheels stand still) -> SETTLE (settle_time) -> DONE.
    update() returns (speed, turn_rate): speed + = toward the camera side, turn + = CCW."""

    def __init__(self, path_length, drive):
        self.L = float(path_length)
        self.c = dict(drive)
        self.mode = WAIT
        self.mode_started = None
        self.speed_cmd = 0.0
        self.stop_reason = ''
        self.drive_started = None
        self.still_since = None

    @property
    def valid(self):
        return self.stop_reason == 'path_length reached'

    def _switch(self, mode, now, reason=None):
        self.mode, self.mode_started = mode, now
        if reason is not None:
            self.stop_reason = reason
        if mode == DRIVE:
            self.drive_started = now

    def abort(self, now, reason):
        if self.mode in (WAIT, DRIVE):
            self._switch(STOP, now, reason)
        self.speed_cmd = 0.0

    def update(self, now, dt, travelled, heading, n_fixes, have_odom, tof=None, odom_speed=0.0):
        c = self.c
        if self.mode_started is None:
            self.mode_started = now
        elapsed = now - self.mode_started

        if self.mode == WAIT:
            if have_odom and n_fixes >= c['fixes_before_start']:
                self._switch(DRIVE, now)                 # starts moving on the next tick
            elif elapsed > c['wait_limit']:
                why = 'no /odom' if not have_odom else f'tag seen {n_fixes}/{c["fixes_before_start"]} times'
                self._switch(DONE, now, f'{why} in {c["wait_limit"]:.0f} s (safety)')
            return self._halt()

        if self.mode == DRIVE:
            reason = self._why_stop(elapsed, travelled, tof)
            if reason:
                self._switch(STOP, now, reason)
                return self._halt()
            to_go = self.L - travelled
            target = min(c['max_speed'], max(c['min_speed'], c['slowdown_gain'] * to_go))
            self.speed_cmd += clamp(target - self.speed_cmd, c['max_accel'] * dt)
            turn = clamp(-c['heading_gain'] * heading, c['max_turn_rate'])     # odometry yaw only
            return self.speed_cmd, turn

        if self.mode == STOP:
            if abs(odom_speed) < c['stop_speed']:
                self.still_since = now if self.still_since is None else self.still_since
            else:
                self.still_since = None
            if (self.still_since is not None and now - self.still_since >= 0.2) or elapsed >= c['stop_time']:
                self._switch(SETTLE, now)
            return self._halt()

        if self.mode == SETTLE and elapsed >= c['settle_time']:
            self._switch(DONE, now)
        return self._halt()

    def _why_stop(self, elapsed, travelled, tof):
        c = self.c
        if travelled >= self.L:
            return 'path_length reached'
        if tof is not None and c['tof_ignore_below'] < tof <= c['tof_stop']:
            return f'ToF {tof:.3f} m (safety)'
        if elapsed >= c['drive_limit']:
            return f'drive timeout {c["drive_limit"]:.0f} s (safety)'
        return ''

    def _halt(self):
        self.speed_cmd = 0.0
        return 0.0, 0.0


# ---------------------------------------------------------------- trial log
def trial_dir(repo_root, n, calib=False):
    base = Path(repo_root) / 'data' / ('calibration' if calib else 'trials')
    return base / (f'drive_{int(n):02d}' if calib else f'trial_{int(n):02d}')


def archive_existing(folder):
    """A re-run of the same N: move the old run to data/discarded/ (kept, never mixed into the results)."""
    folder = Path(folder)
    if folder.exists() and any(folder.iterdir()):
        dest = folder.parents[1] / 'discarded' / f'{folder.parent.name}_{folder.name}_{time.strftime("%Y%m%d_%H%M%S")}'
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.move(str(folder), str(dest))
        return dest
    return None


class TrialLog:
    """log.csv: one row per accepted /odom increment ('odom', ds, dtheta) and per tag fix ('cam', u_px, beta),
    in the order the live EKF used them, so scripts/replay.py reproduces the live filter exactly."""

    def __init__(self, folder):
        self.folder = Path(folder)
        self.folder.mkdir(parents=True, exist_ok=True)
        self._fh = open(self.folder / 'log.csv', 'w', newline='')
        self._w = csv.writer(self._fh)
        self._w.writerow(LOG_COLUMNS)
        self.rows = 0

    def odom(self, t, ds, dtheta):
        self._w.writerow([f'{t:.4f}', 'odom', f'{ds:.7f}', f'{dtheta:.7f}', '', ''])
        self.rows += 1

    def cam(self, t, u_px, beta):
        self._w.writerow([f'{t:.4f}', 'cam', '', '', f'{u_px:.2f}', f'{beta:.7f}'])
        self.rows += 1

    def flush(self):
        self._fh.flush()

    def close(self):
        if not self._fh.closed:
            self._fh.close()

    def write_summary(self, summary):
        self.close()
        path = self.folder / 'summary.json'
        path.write_text(json.dumps(summary, indent=2))
        return path
