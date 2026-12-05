"""Load config/params.yaml (the single source of every number) and build the filter from it.

Used by the ROS 2 drive node (live EKF) and by the scripts, so the live filter and the offline replay are built
from the same numbers in the same way (scripts/replay.py builds it identically; a test checks they agree).
No ROS here.
"""
from pathlib import Path

import numpy as np
import yaml

from ekf_bearing.ekf import BearingEKF

REPO_ROOT = Path(__file__).resolve().parents[1]
PARAMS_FILE = REPO_ROOT / 'config' / 'params.yaml'


def load_params(path=None):
    return yaml.safe_load(Path(path or PARAMS_FILE).read_text())


def initial_covariance(prm):
    s = prm['start']
    return np.diag([s['sigma_xy'] ** 2, s['sigma_xy'] ** 2, s['sigma_theta'] ** 2])


def make_ekf(prm, propagate_cov=True):
    """BearingEKF at the start pose (0, 0, 0) with Q, R, P0, tag and camera offset from params.yaml."""
    n = prm['noise']
    return BearingEKF([0.0, 0.0, 0.0], initial_covariance(prm), prm['tag'], n['sigma_ds_per_m'],
                      n['sigma_dth_per_m'], n['sigma_bearing'], cam_offset=prm['robot']['cam_offset'],
                      propagate_cov=propagate_cov, gate=n.get('gate'))
