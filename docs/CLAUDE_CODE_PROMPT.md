# Prompt to paste into Claude Code (Linux, inside the unzipped sce672-phase4-ekf-bearing folder)

You are finishing SCE-672 Project Phase 4 (EKF localisation with a camera bearing to one tag) for Ziad Aboelkhir.
The deadline has passed, so the goal is: everything built, tested and pushed, so that the ONLY thing left is
running the robot and taping positions. Read `CLAUDE.md` (the full job list and rules) and
`docs/SCE672_Project_Phase_4.pdf` (the assignment) before doing anything.

Machine: Ubuntu 24.04, ROS 2 Jazzy, `robomaster_ros` driver already installed and working from Phases 1-3.
Do NOT move the robot, launch the driver or send any cmd_vel yourself. Ask Ziad before anything touches the robot.

## Step 1: GitHub repository
1. `git init`, commit the scaffold as it is ("Phase 4 scaffold: EKF core and tests").
2. Create the public repo and push: `gh repo create Ziad-Behairy/SCE672-Phase4-EKF-Bearing --public --source . --push`
   (if `gh` is not logged in, stop and ask Ziad to run `gh auth login`).
3. Commit after every step below with a clear message, and push at the end.

## Step 2: environment check
- `pip install -r requirements.txt` (use `--break-system-packages` or the venv from Phase 3, whichever Phase 3 used).
- `pytest -q` must show 6 passed. `python scripts/replay.py --demo` must write the table and two figures;
  then delete the demo trials (`data/trials/`) and demo results so they are never mixed with real data.

## Step 3: reference code
Clone `https://github.com/Ziad-Behairy/SCE672-Phase3-RoboMaster-Odometry` into `../phase3_ref` (outside this repo).
Read its `src/rm_odom_ekf/` (tag_detector.py, phase3_node.py, controller.py, trial_logger.py, config/robot.yaml),
`scripts/add_measurement.py`, `scripts/make_video.py`, `docs/RUN_ON_ROBOT.md` and `report/`.
Copy what is reusable; do not import from the Phase 3 repo at run time.

## Step 4: ROS 2 package `src/rm_bearing_ekf/` (ament_python), exactly as CLAUDE.md "Your jobs" item 1
- `tag_detector.py`: tag36h11, one target ID (parameter, default 3), publishes `tag/bearing`
  [u_px, beta, decision_margin, stamp], beta = atan((640 - u)/alpha) with alpha from config. No intrinsics.
  Optional `save_frames_dir` for the video (annotated frames: box, ID, beta).
- `drive_node.py`: WAIT -> DRIVE -> STOP -> SETTLE -> DONE, straight `path_length`, heading held on /odom yaw,
  never steered by the tag. Reuse Phase 3's pose-based odometry, glitch guard, ToF safety stop and drive_limit.
  Logs `data/trials/trial_NN/log.csv` in the exact replay format and `summary.json`. Runs `ekf_bearing.BearingEKF`
  live, publishes `ekf/state`. All numbers come from one YAML (merge with `config/params.yaml`, single source).
- `launch/bearing_ekf.launch.py trial:=N`.
- `colcon build --symlink-install` must succeed. Add a unit test that feeds a recorded-style message sequence
  to the logging/odometry-increment code (no ROS needed) and checks the increments' signs.

## Step 5: scripts
- `scripts/check_alpha.py`: tag at taped (forward, left) -> reads N frames of u -> prints alpha = (640-u)/(left/forward).
- `scripts/calib_bearing.py`: parked, >= 200 frames -> sigma_bearing (floor 1/alpha) -> writes into a calibration JSON.
- `scripts/calib_odom.py`: three drives, asks the tape distance and lateral offset after each -> sigma_ds_per_m,
  sigma_dth_per_m. Save the raw numbers to `data/calibration/odom_drives.csv` (Phase 5 reuses them as N7).
- `scripts/apply_calibration.py`: writes the measured sigmas into `config/params.yaml` and prints the diff.
- `scripts/add_measurement.py N x y` -> `data/trials/trial_NN/measured.json`.
- Every script has `--help` and prints the exact next command to run.

## Step 6: run-day checklist `docs/RUN_ON_ROBOT.md`
One page, numbered, copy-paste commands, from "power on the robot" to "10 trials done". Include: driver launch line
(720p, sta, tof_0), sign check (10 cm push: ds > 0 forward; tag on the left -> beta > 0), alpha check, measuring
cam_offset and the tag position with tape, calibration runs, then the trial loop (place robot on marks -> launch
trial N -> tape final robot centre -> add_measurement). Include a trial sheet table to fill by hand.
Also note the layout: start (0,0) heading +x, drive 1.20 m, vertical tag at about (2.00, +0.45) so it stays inside
+-35 deg of the image for the whole drive.

## Step 7: report and video, ready to fill
- `report/` LaTeX from the Phase 3 template (KFUPM logo, same style), sections: overview, method (state, motion
  model, F, G, Q with 13B.3, bearing model, H, K with 13A.4, P with 13A.5, gating), setup (sketch, tag position,
  start pose, path), Q and R and how they were measured, results (table + trajectory figure + consistency of
  errors vs 1-sigma), optional investigation (gain plot), discussion (role of bearing, K, P, error sources,
  only bearing -> along-track weakly observed until the angle changes, few trials), conclusions.
  Tables and numbers are pulled from `results/` by a script (`scripts/fill_report.py`), so after the trials one
  command fills everything. Use clearly marked placeholders until real data exist. Never invent results.
- `scripts/make_video.py` adapted from Phase 3: camera frames with the tag box + top view with EKF and odometry
  paths + the final table. Phone footage of the robot can be added by Ziad.
- `Makefile` or `run_all.sh`: `replay -> fill_report -> build PDF -> overleaf zip`.

## Definition of done (report this list back to Ziad, ticked)
- [ ] Repo on GitHub, pushed, README updated with the repo link and a placeholder for the video link
- [ ] `pytest -q` green, `colcon build` green
- [ ] Demo pipeline ran end to end, demo data deleted
- [ ] `docs/RUN_ON_ROBOT.md` complete; nothing left to code on the run day
- [ ] After the trials, one command produces the table, figures, filled report PDF and video
