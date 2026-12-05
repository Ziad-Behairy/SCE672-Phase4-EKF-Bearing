"""Phase 4 EKF: pose (x, y, heading) of the RoboMaster, predicted with odometry, corrected with the camera
bearing to ONE fixed tag beside the path. Pure numpy, no ROS, so it runs and tests on Windows too.

Frame: origin = robot centre at the start, +x = commanded driving direction, +y = left, heading CCW from +x.

Prediction (motion model driven by odometry increments u = (ds, dtheta) between two /odom messages):
    x'     = x + ds cos(theta)
    y'     = y + ds sin(theta)
    theta' = theta + dtheta
    P'     = F P F^T + G Q G^T                          (13B.3, covariance propagation through motion)
Correction with one bearing beta (rad, + = tag to the left of the camera axis):
    h(x)   = atan2(ty - cy, tx - cx) - theta,  camera at (cx, cy) = (x, y) + c (cos theta, sin theta)
    S      = H P H^T + R ;  K = P H^T / S                (13A.4, Kalman gain; S is 1x1, no matrix inverse)
    x      = x + K wrap(beta - h)
    P      = (I - K H) P                                 (13A.5, covariance correction; no ad hoc shrink)
"""
import numpy as np

IDX_X, IDX_Y, IDX_TH = 0, 1, 2


def wrap(angle):
    return float(np.arctan2(np.sin(angle), np.cos(angle)))


def motion(state, ds, dtheta):
    x, y, th = state
    return np.array([x + ds * np.cos(th), y + ds * np.sin(th), wrap(th + dtheta)])


def motion_jacobians(state, ds):
    """F = df/dx and G = df/du at the state BEFORE the step."""
    th = state[IDX_TH]
    F = np.array([[1.0, 0.0, -ds * np.sin(th)],
                  [0.0, 1.0,  ds * np.cos(th)],
                  [0.0, 0.0, 1.0]])
    G = np.array([[np.cos(th), 0.0],
                  [np.sin(th), 0.0],
                  [0.0,        1.0]])
    return F, G


def expected_bearing(state, tag, cam_offset=0.0):
    x, y, th = state
    dx = tag[0] - (x + cam_offset * np.cos(th))
    dy = tag[1] - (y + cam_offset * np.sin(th))
    return wrap(np.arctan2(dy, dx) - th)


def bearing_jacobian(state, tag, cam_offset=0.0):
    """H = dh/dx, a 1x3 row."""
    x, y, th = state
    dx = tag[0] - (x + cam_offset * np.cos(th))
    dy = tag[1] - (y + cam_offset * np.sin(th))
    q = dx * dx + dy * dy
    return np.array([[dy / q, -dx / q, -cam_offset * (dx * np.cos(th) + dy * np.sin(th)) / q - 1.0]])


def bearing_from_column(u, alpha=905.0, u0=640.0):
    """Course pinhole model, 720p (1280 px wide): beta = arctan((u0 - u)/alpha), left of centre positive."""
    return float(np.arctan((u0 - u) / alpha))


class BearingEKF:
    """
    sigma_ds_per_m   std of the odometry distance error per metre travelled  -> Q[0,0] = (k_s |ds|)^2
    sigma_dth_per_m  std of the heading increment error per metre travelled  -> Q[1,1] = (k_th |ds|)^2 + floor
    sigma_bearing    std of one camera bearing (rad)                          -> R = sigma_bearing^2
    propagate_cov    False = optional investigation: P is NOT pushed through the motion (13B.3 omitted),
                     the measurement correction (13A.4, 13A.5) is kept.
    gate             chi-square gate on d^2 = e^2/S (None = off). 6.63 = 99 % for one number.
    """

    def __init__(self, x0, P0, tag, sigma_ds_per_m, sigma_dth_per_m, sigma_bearing,
                 cam_offset=0.0, propagate_cov=True, gate=6.63, sigma_dth_floor=1e-4):
        self.x = np.array(x0, dtype=float)
        self.P = np.array(P0, dtype=float)
        self.tag = (float(tag[0]), float(tag[1]))
        self.k_s, self.k_th, self.th_floor = sigma_ds_per_m, sigma_dth_per_m, sigma_dth_floor
        self.R = sigma_bearing ** 2
        self.c = cam_offset
        self.propagate_cov = propagate_cov
        self.gate = gate

    def Q(self, ds):
        return np.diag([(self.k_s * abs(ds)) ** 2, (self.k_th * abs(ds)) ** 2 + self.th_floor ** 2])

    def predict(self, ds, dtheta):
        F, G = motion_jacobians(self.x, ds)
        self.x = motion(self.x, ds, dtheta)
        if self.propagate_cov:
            self.P = F @ self.P @ F.T + G @ self.Q(ds) @ G.T          # 13B.3

    def correct(self, beta):
        H = bearing_jacobian(self.x, self.tag, self.c)
        e = wrap(beta - expected_bearing(self.x, self.tag, self.c))
        S = float((H @ self.P @ H.T)[0, 0]) + self.R
        d2 = e * e / S
        if self.gate is not None and d2 > self.gate:
            return {'accepted': False, 'e': e, 'S': S, 'd2': d2, 'K': None}
        K = (self.P @ H.T).ravel() / S                                 # 13A.4
        self.x = self.x + K * e
        self.x[IDX_TH] = wrap(self.x[IDX_TH])
        self.P = (np.eye(3) - np.outer(K, H)) @ self.P                 # 13A.5
        self.P = 0.5 * (self.P + self.P.T)                             # rounding only, not a shrink factor
        return {'accepted': True, 'e': e, 'S': S, 'd2': d2, 'K': K}

    def sigmas(self):
        return np.sqrt(np.maximum(np.diag(self.P), 0.0))


def dead_reckon(x0, increments):
    """Odometry alone: the same motion model with no correction. Returns the (N+1)x3 path."""
    path = [np.array(x0, float)]
    for ds, dth in increments:
        path.append(motion(path[-1], ds, dth))
    return np.array(path)
