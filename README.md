# SCE-672 Phase 4: Kalman Filter for Robot Localization (bearing to one tag)

Ziad Aboelkhir, KFUPM, Advanced Robotics (SCE-672), Prof. Aamer Iqbal Bhatti. DJI RoboMaster EP Core, Ubuntu 24.04, ROS 2 Jazzy.

The robot drives 1.20 m in a straight line past a fixed tag beside its path. An EKF estimates its pose
(x, y, heading): prediction from the motion model with odometry increments, correction from the camera bearing
to the tag, beta = atan((640 - u)/905).

- Kalman gain (13A.4): `K = P H^T / (H P H^T + R)`
- Covariance correction (13A.5): `P = (I - K H) P`
- Covariance propagation (13B.3): `P = F P F^T + G Q G^T`

Code: `ekf_bearing/ekf.py` (filter, no ROS), `scripts/replay.py` (table, trajectories, optional gain study),
`config/params.yaml` (all numbers), `src/rm_bearing_ekf/` (ROS 2 nodes).

```bash
pip install -r requirements.txt
pytest -q                       # filter tests (Jacobians by central difference, P grows/shrinks)
python scripts/replay.py --demo # pipeline check on synthetic trials
python scripts/replay.py        # real trials in data/trials/
```
Video: [INSERT_YOUTUBE_URL]
