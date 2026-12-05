import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ekf_bearing.ekf import (BearingEKF, bearing_jacobian, dead_reckon, expected_bearing,  # noqa: E402
                             motion, motion_jacobians, bearing_from_column)

TAG = (2.0, 0.45)


def numeric_jac(fun, x, eps=1e-6):
    x = np.asarray(x, float)
    f0 = np.atleast_1d(fun(x))
    J = np.zeros((f0.size, x.size))
    for k in range(x.size):
        d = np.zeros_like(x); d[k] = eps
        J[:, k] = (np.atleast_1d(fun(x + d)) - np.atleast_1d(fun(x - d))) / (2 * eps)
    return J


@pytest.mark.parametrize('c', [0.0, 0.12])
def test_bearing_jacobian_matches_central_difference(c):
    x = np.array([0.4, -0.03, 0.05])
    J = numeric_jac(lambda s: expected_bearing(s, TAG, c), x)
    assert bearing_jacobian(x, TAG, c) == pytest.approx(J, abs=1e-6)


def test_motion_jacobians_match_central_difference():
    x = np.array([0.3, 0.02, 0.1]); ds, dth = 0.01, 0.002
    F, G = motion_jacobians(x, ds)
    assert F == pytest.approx(numeric_jac(lambda s: motion(s, ds, dth), x), abs=1e-6)
    assert G == pytest.approx(numeric_jac(lambda u: motion(x, u[0], u[1]), np.array([ds, dth])), abs=1e-6)


def test_bearing_sign_left_positive():
    assert expected_bearing([0, 0, 0], TAG) > 0
    assert bearing_from_column(100) > 0 and bearing_from_column(1180) < 0


def test_covariance_grows_in_prediction_and_shrinks_in_correction():
    ekf = BearingEKF([0, 0, 0], np.diag([1e-4, 1e-4, 3e-4]), TAG, 0.03, 0.05, 0.005)
    p0 = np.trace(ekf.P)
    for _ in range(50):
        ekf.predict(0.01, 0.0)
    p1 = np.trace(ekf.P)
    ekf.correct(expected_bearing(ekf.x, TAG))
    assert p1 > p0 and np.trace(ekf.P) < p1
    assert np.allclose(ekf.P, ekf.P.T)


def test_ekf_beats_odometry_on_simulated_drift():
    """Odometry with a 4 % scale error and a small heading bias; bearings with noise. EKF should end closer."""
    rng = np.random.default_rng(1)
    true = np.array([0.0, 0.0, 0.0]); n = 120; ds_true = 1.2 / n
    inc, betas, truth = [], [], [true]
    for _ in range(n):
        true = motion(true, ds_true, 0.0005)
        truth.append(true)
        inc.append((ds_true * 1.04, 0.0))
        betas.append(expected_bearing(true, TAG) + rng.normal(0, 0.004))
    odo = dead_reckon([0, 0, 0], inc)[-1]
    ekf = BearingEKF([0, 0, 0], np.diag([1e-4, 1e-4, 3e-4]), TAG, 0.04, 0.05, 0.004)
    for (ds, dth), b in zip(inc, betas):
        ekf.predict(ds, dth)
        ekf.correct(b)
    err_odo = np.hypot(*(odo[:2] - truth[-1][:2]))
    err_ekf = np.hypot(*(ekf.x[:2] - truth[-1][:2]))
    assert err_ekf < err_odo
