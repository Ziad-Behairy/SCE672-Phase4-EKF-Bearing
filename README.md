# SCE-672 Phase 4: Kalman Filter for Robot Localization (bearing to one tag)

Ziad Aboelkhir, KFUPM, Advanced Robotics (SCE-672), Prof. Aamer Iqbal Bhatti. DJI RoboMaster EP Core, Ubuntu 24.04, ROS 2 Jazzy.

**Repository:** https://github.com/Ziad-Behairy/SCE672-Phase4-EKF-Bearing
**Video:** [results/video/phase4_demo.mp4](results/video/phase4_demo.mp4)

The robot drives 1.20 m in a straight line past a fixed tag beside its path. An EKF estimates its pose
(x, y, heading): prediction from the motion model with odometry increments, correction from the camera bearing
to the tag, beta = atan((640 - u)/alpha), alpha = 905 px (course value, checked on the day). The tag never steers
the robot: heading is held on the odometry yaw, so the camera stays an independent sensor.

- Kalman gain (13A.4): `K = P H^T / (H P H^T + R)`
- Covariance correction (13A.5): `P = (I - K H) P`
- Covariance propagation (13B.3): `P = F P F^T + G Q G^T`

## Results (8 trials on the real robot, 2026-12-05/06)
| | odometry only | EKF |
|---|---:|---:|
| mean final position error | 0.86 cm | 1.28 cm |
| along-track bias (mean $e_x$) | +0.69 cm | +0.99 cm (all 8 > 0) |
| $\lvert e\rvert \le 1\sigma$ (x / y) | | 4 / 4 of 8 |

Camera measured on the robot: alpha = 633.6 px, u0 = 632.5 px (course value 905 px rejected). The odometry was already
within about 1 cm, and the bearing carried a small systematic bias while driving, so the EKF was not better than
odometry here; a simulation with the real robot model and the same code reproduced this (odometry
2.67 cm, EKF 3.12 cm, `sim/output/`). Full analysis: `report/main.pdf`.
Four robustness fixes found on the robot (driver blocking on `cmd_vel`, stall watchdog, burst-safe glitch guard,
wheel-speed mode against the chassis gyro heading hold) are described in the report, Section 3.1.

## Layout
```
ekf_bearing/          the filter, pure numpy (ekf.py) + building it from params.yaml (params.py)
src/rm_bearing_ekf/   ROS 2 package: tag_detector, drive_node (WAIT->DRIVE->STOP->SETTLE->DONE), launch file
config/params.yaml    EVERY number (filter, layout, camera, detector, drive): single source
scripts/              sign_check, check_alpha, calib_bearing, calib_odom, apply_calibration, add_measurement,
                      replay, fill_report, make_video
report/               LaTeX report (Phase 3 template), filled by scripts/fill_report.py
docs/RUN_ON_ROBOT.md  the run-day checklist, power-on to 10 trials
run_all.sh            after the trials: replay -> fill report -> PDF -> Overleaf zip -> video
```

## Use
```bash
python3 -m pytest -q                 # filter, drive-node logic, script maths (no ROS needed)
python3 scripts/replay.py --demo     # pipeline check on synthetic trials (marked DEMO; delete them afterwards)
```
On the robot: start with [docs/START_LINUX.md](docs/START_LINUX.md), then follow [docs/RUN_ON_ROBOT.md](docs/RUN_ON_ROBOT.md);
run each trial with `scripts/robot/run_trial.sh N`. After the trials, one command:
```bash
./run_all.sh                         # results/table.md, figures, report/main.pdf, report/overleaf_upload.zip, video
```
CI (GitHub Actions) builds the ROS 2 package with `colcon build --symlink-install` on ROS 2 Jazzy, runs a simulated
trial through the real launch file, and compiles the report.

On the ROS PC install the Python libraries from apt (see RUN_ON_ROBOT step 0) and only `pupil-apriltags` from pip:
pip's numpy 2 breaks `cv_bridge`. `requirements.txt` is for machines without ROS.
