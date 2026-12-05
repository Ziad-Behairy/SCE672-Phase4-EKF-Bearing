# SCE-672 Phase 4: EKF localisation with a bearing to one tag (RoboMaster EP Core)

Student: Ziad Aboelkhir, KFUPM, Prof. Aamer Iqbal Bhatti. Ubuntu 24.04, ROS 2 Jazzy, `robomaster_ros` driver, 720p.
The deadline has PASSED. Optimise for: correct, complete, submitted today. No camera calibration: use the course
value alpha = 905 px (1280-wide picture), u0 = 640.

## What the sheet requires (do not drop any of it)
1. EKF prediction from motion model + odometry, bearing correction, Kalman gain (13A.4), covariance correction
   (13A.5), covariance propagation through motion (13B.3). State Q and R and how they were chosen.
2. Bearing update and covariance correction are our own code, (I-KH)P. No ad hoc shrink factor.
3. 8-10 trials, same conditions. Per trial: final position by odometry alone and by EKF, plus tape-measured truth.
4. Table: per-trial position error for both, EKF 1-sigma for x and y (sqrt diag P), mean error per method,
   trajectory plot, consistency of |error| vs 1-sigma (few trials caveat).
5. Optional: same log, full EKF vs no covariance propagation, plot one Kalman gain component vs reading number.
6. Submit: report (method, setup, Q, R, results, errors, discussion), GitHub link, video.

## What is already done and tested (do not rewrite)
- `ekf_bearing/ekf.py`  pure-numpy EKF, state (x, y, theta), predict(ds, dtheta), correct(beta),
  `propagate_cov=False` switch for the optional part, camera offset in h(x) and H. `pytest -q` passes.
- `scripts/replay.py`  reads `data/trials/trial_NN/{log.csv, measured.json}`, writes `results/table.{md,csv}`,
  `results/fig_trajectories.png`, `results/fig_gain_optional.png`. `--demo` makes synthetic trials.
- `config/params.yaml` single source of all numbers.

## Your jobs, in order (full step-by-step version: docs/CLAUDE_CODE_PROMPT.md)
Reference code: clone https://github.com/Ziad-Behairy/SCE672-Phase3-RoboMaster-Odometry next to this repo.
Reuse from it: `tag_detector.py`, `phase3_node.py` (odom pose handling, glitch guard, safe stop, ToF stop),
`trial_logger.py`, `controller.py`, `scripts/add_measurement.py`, `scripts/make_video.py`, `report/` template.

1. ROS 2 package `src/rm_bearing_ekf/` (ament_python):
   - `tag_detector.py`: pupil-apriltags tag36h11 on `camera/image_color` (720p). For the target ID publish
     `tag/bearing` = [u_px (tag centre column), beta = atan((640-u)/905), decision_margin, stamp].
     No pose, no intrinsics, no range. Save annotated frames optionally for the video.
   - `drive_node.py`: WAIT (need N tag fixes) -> DRIVE straight `path_length` with heading held on /odom yaw
     (NOT steered by the tag: the camera must be an independent sensor) -> STOP -> settle 2 s -> DONE.
     Use Phase 3's `odom_source: pose` (twist lags) and its glitch guard. Each /odom message -> one row
     `odom, ds, dtheta` (signed increments in the trial frame). Each tag message -> one row `cam, u_px, beta`.
     Also run `BearingEKF` live and publish `ekf/state` so the video can show it. Write
     `data/trials/trial_NN/log.csv` exactly in the replay format, plus `summary.json` (final odom-only and EKF pose, P).
   - launch file `bearing_ekf.launch.py trial:=N` that starts detector + node (driver launched separately:
     `ros2 launch robomaster_ros ep.launch conn_type:=sta video_resolution:=720 chassis_timeout:=0.6 tof_0:=true`).
2. `scripts/calib_bearing.py`: robot parked, tag in view, log >=200 frames -> std of beta -> `sigma_bearing`
   (floor 1/905 rad). Save CSV to `data/calibration/`.
3. `scripts/calib_odom.py`: three straight drives of `path_length`; user types tape distance; RMS(tape - odom)
   / distance -> `sigma_ds_per_m`. Lateral end offset / distance -> basis for `sigma_dth_per_m`. Save CSV.
   (The same three drives are Phase 5 step N7 if the drive length is ~D/2: log them in a shared format.)
4. `scripts/add_measurement.py N x y` -> `measured.json` (tape, robot centre, trial frame).
5. After trials: `python scripts/replay.py` -> table and figures. Then the report (LaTeX, Phase 3 template,
   Overleaf zip) and the video (Phase 3 `make_video.py`: camera frames + top view + EKF state).

## Sign and frame rules (these broke things in Phases 2-3)
- Phase 3 config: `drive_sign: -1.0`, `odom_v_sign: -1.0`. Re-check with a 10 cm push before trial 1.
- beta > 0 means tag LEFT of image centre (u < 640) and +y is left. Check: put the tag left, read beta > 0.
- Frame: origin = robot centre at start, +x = driving direction. Tag position measured in this frame.
- `cam_offset` = robot centre -> camera along x. Measure it.

## Rules
- Keep `ekf_bearing/` ROS-free. Run `pytest -q` after any change to it.
- Never tune Q or R on the trial errors. They come from the calibration runs only.
- Keep the repo clean: code, config, data/trials, results, report, docs. No large raw bags.

## Check alpha before trusting it (2 minutes, not a calibration)
Phase 2 camera_info gave fx = 628.6 px at 720p; the course gives alpha = 905 px. Put the tag at a taped
(1.00 m ahead, 0.40 m left of the camera), read u, alpha = (640 - u)/0.4. Use the value this supports; say so.
