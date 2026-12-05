"""Shared helpers for the Phase 4 scripts: paths, params.yaml, the calibration JSON, and (only when asked) a ROS 2
listener on tag/bearing. Importing this file does not need ROS; rclpy is imported inside collect_bearings()."""
import json
import math
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from ekf_bearing.params import PARAMS_FILE, load_params  # noqa: E402,F401

CALIB_DIR = ROOT / 'data' / 'calibration'
CALIB_JSON = CALIB_DIR / 'calibration.json'
TRIALS_DIR = ROOT / 'data' / 'trials'


def read_calibration():
    return json.loads(CALIB_JSON.read_text()) if CALIB_JSON.exists() else {}


def update_calibration(key, value):
    """Merge one entry into data/calibration/calibration.json (each script owns one key)."""
    CALIB_DIR.mkdir(parents=True, exist_ok=True)
    data = read_calibration()
    data[key] = value
    CALIB_JSON.write_text(json.dumps(data, indent=2))
    return CALIB_JSON


def next_step(*commands):
    print('\nNEXT:')
    for c in commands:
        print(f'  {c}')


def now_str():
    return time.strftime('%Y-%m-%d %H:%M:%S')


def collect_bearings(n, timeout=60.0, topic='tag/bearing'):
    """Listen to tag/bearing (from tag_detector) until n readings arrived. Returns [(t, u_px, beta, margin)]."""
    try:
        import rclpy
        from std_msgs.msg import Float64MultiArray
    except ImportError:
        raise SystemExit('ROS 2 not found: run   source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash')
    rclpy.init()
    node = rclpy.create_node('phase4_bearing_listener')
    got = []
    node.create_subscription(Float64MultiArray, topic,
                             lambda m: got.append((time.time(), float(m.data[0]), float(m.data[1]), float(m.data[2]))), 50)
    t0, last = time.time(), -1
    try:
        while len(got) < n and time.time() - t0 < timeout:
            rclpy.spin_once(node, timeout_sec=0.1)
            if len(got) // 25 != last:
                last = len(got) // 25
                print(f'  {len(got)}/{n} readings ({time.time() - t0:.0f} s)', flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    if len(got) < n:
        print(f'WARNING: only {len(got)} of {n} readings in {timeout:.0f} s. Is the detector running and the tag in '
              f'view?\n  ros2 run rm_bearing_ekf tag_detector      and      ros2 topic hz /tag/bearing')
    return got


def std(values):
    m = sum(values) / len(values)
    return math.sqrt(sum((v - m) ** 2 for v in values) / max(len(values) - 1, 1))
