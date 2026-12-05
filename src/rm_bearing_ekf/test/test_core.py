"""Drive-node logic without ROS: a recorded-style /odom + tag message sequence goes through the same code the node
uses (OdomIncrements -> TrialLog, BearingEKF from params.yaml), then the signs of the increments are checked and
scripts/replay.py must reproduce the live filter from the log exactly."""
import csv
import importlib.util
import math
import sys
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

PKG = Path(__file__).resolve().parents[1]
ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(PKG))
sys.path.insert(0, str(ROOT))
from rm_bearing_ekf.core import (DONE, DRIVE, LOG_COLUMNS, SETTLE, STOP, WAIT, DriveController,  # noqa: E402
                                 OdomIncrements, TrialLog, find_repo_root, stamp_to_sec, yaw_from_quaternion)
from ekf_bearing.ekf import bearing_from_column, expected_bearing  # noqa: E402
from ekf_bearing.params import load_params, make_ekf  # noqa: E402


def load_replay():
    spec = importlib.util.spec_from_file_location('replay', ROOT / 'scripts' / 'replay.py')
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def odom_msg(t, x, y, yaw):
    """Shape of nav_msgs/Odometry as the node reads it (header.stamp, pose.pose.position/orientation)."""
    sec = int(t)
    q = NS(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))
    return NS(header=NS(stamp=NS(sec=sec, nanosec=int(round((t - sec) * 1e9)))),
              pose=NS(pose=NS(position=NS(x=x, y=y, z=0.0), orientation=q)))


def recorded_drive(turn_rate=0.0, glitch_at=None, n=60, speed=0.15, dt=0.05):
    """This robot drives toward the camera side = the driver's -x (drive_sign -1), starting at an arbitrary odom pose."""
    msgs, x, y, yaw, t = [], 3.0, -1.0, 0.3, 100.0
    for k in range(n):
        msgs.append(odom_msg(t, x, y, yaw))
        if glitch_at is not None and k == glitch_at:
            msgs.append(odom_msg(t + 0.01, x + 0.5, y, yaw))       # driver glitch: 0.5 m jump in 10 ms
            msgs.append(odom_msg(t + 0.02, x, y, yaw))              # back to normal
            t += 0.02
        x -= speed * dt * math.cos(yaw)                             # body -x direction in the odom frame
        y -= speed * dt * math.sin(yaw)
        yaw += turn_rate * dt
        t += dt
    return msgs


def feed(msgs, folder=None, tag_columns=()):
    prm = load_params()
    odo = OdomIncrements.from_params(prm['drive'])
    ekf = make_ekf(prm)
    log = TrialLog(folder) if folder else None
    incs = []
    for k, m in enumerate(msgs):
        p = m.pose.pose
        inc = odo.update(stamp_to_sec(m.header.stamp), p.position.x, p.position.y, yaw_from_quaternion(p.orientation))
        if inc is not None:
            incs.append(inc)
            ekf.predict(*inc)
            if log:
                log.odom(0.05 * k, *inc)
        if k < len(tag_columns) and tag_columns[k] is not None:
            u = tag_columns[k]
            beta = bearing_from_column(u, prm['camera']['alpha'], prm['camera']['u0'])
            ekf.correct(beta)
            if log:
                log.cam(0.05 * k, u, beta)
    if log:
        log.close()
    return odo, ekf, np.array(incs)


def test_forward_drive_gives_positive_ds_and_right_length():
    odo, _, incs = feed(recorded_drive())
    assert len(incs) == 59
    assert np.all(incs[:, 0] > 0), 'moving toward the camera side must give ds > 0 (odom_v_sign -1, drive_sign -1)'
    assert odo.travelled == pytest.approx(59 * 0.15 * 0.05, rel=1e-6)
    assert np.allclose(incs[:, 1], 0.0, atol=1e-9)


def test_left_turn_gives_positive_dtheta():
    _, _, incs = feed(recorded_drive(turn_rate=0.2))
    assert np.all(incs[:, 1] > 0) and np.all(incs[:, 0] > 0)
    assert incs[:, 1].sum() == pytest.approx(59 * 0.2 * 0.05, rel=1e-6)


def test_glitch_is_skipped_and_counted():
    odo, _, incs = feed(recorded_drive(glitch_at=10))
    assert odo.glitches == 2                       # jump out and jump back
    assert np.all(incs[:, 0] > 0)
    assert odo.travelled < 59 * 0.15 * 0.05        # the glitched interval is lost, not added


def test_tag_left_gives_positive_beta():
    assert bearing_from_column(400.0) > 0 > bearing_from_column(900.0)
    prm = load_params()
    assert expected_bearing([0, 0, 0], prm['tag'], prm['robot']['cam_offset']) > 0   # tag is on the left (+y)


def test_log_is_replay_format_and_replay_reproduces_live_filter(tmp_path):
    prm = load_params()
    msgs = recorded_drive(turn_rate=0.01)
    cols = []
    for k, m in enumerate(msgs):            # a tag column every 3rd message, from a truth pose a bit off odometry
        if k % 3:
            cols.append(None)
            continue
        travelled = 0.95 * 0.15 * 0.05 * k
        beta = expected_bearing([travelled, 0.01, 0.0], prm['tag'], prm['robot']['cam_offset'])
        cols.append(prm['camera']['u0'] - prm['camera']['alpha'] * math.tan(beta))
    folder = tmp_path / 'trial_01'
    _, ekf_live, _ = feed(msgs, folder, cols)
    with open(folder / 'log.csv', newline='') as fh:
        rows = list(csv.DictReader(fh))
    assert list(rows[0].keys()) == LOG_COLUMNS
    assert {r['type'] for r in rows} == {'odom', 'cam'}
    assert all(float(r['ds']) > 0 for r in rows if r['type'] == 'odom')
    replay = load_replay()
    ekf_replay, path, gains, odo_path, _ = replay.run(rows, prm)
    assert ekf_replay.x == pytest.approx(ekf_live.x, abs=1e-6)       # logged values are rounded to 1e-7
    assert ekf_replay.P == pytest.approx(ekf_live.P, rel=1e-4, abs=1e-12)
    assert odo_path[-1, 0] > 0


def test_controller_states_and_heading_hold():
    prm = load_params()
    c = DriveController(prm['path_length'], prm['drive'])
    t, travelled = 0.0, 0.0
    assert c.update(t, 0.05, 0, 0, n_fixes=0, have_odom=True) == (0.0, 0.0) and c.mode == WAIT
    c.update(t := t + 0.05, 0.05, 0, 0, n_fixes=prm['drive']['fixes_before_start'], have_odom=True)
    assert c.mode == DRIVE
    v, w = c.update(t := t + 0.05, 0.05, 0.0, heading=0.05, n_fixes=10, have_odom=True)
    assert v > 0 and w < 0                         # robot turned left (+heading) -> turn right to hold 0
    while c.mode == DRIVE:
        v, _ = c.update(t := t + 0.05, 0.05, travelled, 0.0, 10, True)
        travelled += v * 0.05
    assert c.mode == STOP and c.valid and travelled >= prm['path_length']
    while c.mode != DONE:
        assert c.update(t := t + 0.05, 0.05, travelled, 0.0, 10, True, odom_speed=0.0) == (0.0, 0.0)
        assert c.mode in (STOP, SETTLE, DONE)


def test_tof_safety_stop_is_invalid():
    prm = load_params()
    c = DriveController(prm['path_length'], dict(prm['drive'], fixes_before_start=0))
    c.update(0.0, 0.05, 0, 0, 0, True)
    c.update(0.05, 0.05, 0.1, 0, 0, True, tof=0.10)
    assert c.mode == STOP and not c.valid and 'ToF' in c.stop_reason


def test_repo_root_found():
    assert find_repo_root() == ROOT.resolve()


def test_package_xml_is_valid_xml_and_ament_python():
    """colcon-ros silently builds the package as plain Python (no ament index -> 'package not found' in ros2
    launch) if package.xml does not parse, e.g. with '--' inside an XML comment."""
    import xml.dom.minidom
    doc = xml.dom.minidom.parse(str(PKG / 'package.xml'))
    assert doc.getElementsByTagName('name')[0].firstChild.data == 'rm_bearing_ekf'
    assert doc.getElementsByTagName('build_type')[0].firstChild.data == 'ament_python'


def test_stall_burst_keeps_the_distance():
    """2026-12-05 on the robot: /odom stalls, then the queued poses arrive in a burst stamped with the PC receive
    time (dt ~ 1 ms). The distance driven during the stall must still be counted, not thrown away as glitches."""
    msgs = recorded_drive()
    burst = []
    for k, m in enumerate(msgs):
        if 20 <= k < 40:                                    # 1 s of poses delivered in a burst 1 ms apart
            t = 101.0 + 0.001 * (k - 20)
            m = odom_msg(t + 0.0, m.pose.pose.position.x, m.pose.pose.position.y, 0.3)
        elif k >= 40:
            sec = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 + 0.1
            m = odom_msg(sec, m.pose.pose.position.x, m.pose.pose.position.y, 0.3)
        burst.append(m)
    odo, _, _ = feed(burst)
    assert odo.glitches == 0
    assert abs(odo.travelled - 59 * 0.15 * 0.05) < 1e-6
