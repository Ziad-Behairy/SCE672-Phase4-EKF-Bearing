"""Script maths that must agree with the filter: the odometry-noise conversion, the tape-to-centre conversion and the
params.yaml writer. No ROS."""
import csv
import math
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
sys.path.insert(0, str(ROOT))
import add_measurement  # noqa: E402
import apply_calibration  # noqa: E402
import calib_odom  # noqa: E402
from ekf_bearing.ekf import BearingEKF  # noqa: E402


def test_odom_calibration_reproduces_measured_rms_in_the_filter(tmp_path):
    """k_s, k_th from calib_odom, put into BearingEKF and integrated over the same increments, must give a final
    1-sigma equal to the measured RMS along and across the path (P0 = 0, so only Q contributes)."""
    ds = [0.0] * 40 + [0.0075] * 160 + [0.0002] * 20          # still, driving 1.2 m, coasting
    log = tmp_path / 'log.csv'
    with open(log, 'w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(['t', 'type', 'ds', 'dtheta', 'u_px', 'beta'])
        for i, d in enumerate(ds):
            w.writerow([i * 0.05, 'odom', d, 0.0, '', ''])
    n, s2, s2r2, r2 = calib_odom.log_sums(log)
    rms_a, rms_l = 0.021, 0.013
    k_s, k_th = calib_odom.per_step_gains(rms_a, rms_l, s2, s2r2, r2)
    ekf = BearingEKF([0, 0, 0], np.zeros((3, 3)), (2.0, 0.45), k_s, k_th, 0.001)
    for d in ds:
        ekf.predict(d, 0.0)
    sx, sy, _ = ekf.sigmas()
    assert n == len(ds)
    assert sx == pytest.approx(rms_a, rel=1e-3)
    assert sy == pytest.approx(rms_l, rel=2e-2)               # linearisation of the heading -> lateral coupling


def test_centre_from_front_rear():
    x, y, th = add_measurement.centre_from_front_rear(1.04, 0.0, 0.0, 0.16, 0.16)
    assert (x, y, th) == pytest.approx((1.04, 0.0, 0.0))     # straight: centre moved as much as the front
    x, y, th = add_measurement.centre_from_front_rear(1.04, 0.02, 0.0, 0.16, 0.16)
    assert th == pytest.approx(math.asin(0.02 / 0.32)) and 0 < y < 0.02


def test_params_writer_keeps_comments_and_sections():
    lines = ['tag: [2.00, 0.45]   # m MEASURE', 'robot:', '  cam_offset: 0.12  # MEASURE', 'noise:',
             '  sigma_bearing: 0.004   # rad', '  gate: 6.63']
    apply_calibration.set_value(lines, None, 'tag', '[2.10, 0.40]')
    apply_calibration.set_value(lines, 'noise', 'sigma_bearing', '0.0011')
    apply_calibration.set_value(lines, 'robot', 'cam_offset', '0.118')
    assert lines[0].startswith('tag: [2.10, 0.40]') and lines[0].endswith('# m measured ' + lines[0].split()[-1])
    assert lines[4].split('#')[0].split() == ['sigma_bearing:', '0.0011'] and lines[4].endswith('# rad')
    assert lines[2].split('#')[0].split() == ['cam_offset:', '0.118']
    with pytest.raises(KeyError):
        apply_calibration.set_value(lines, 'robot', 'sigma_bearing', '1')
