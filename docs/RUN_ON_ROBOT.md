# Run day: Phase 4 on the robot (Ubuntu 24.04, ROS 2 Jazzy)

Nothing to code. Every script prints the next command. Bring: steel tape (mm), masking tape and marker, the
**tag36h11 ID 3** print (155 mm black square) fixed **vertical** on a box at camera height, phone and tripod, a box to
lift the wheels, a charged battery, and this sheet. Three terminals: **T1** driver, **T2** nodes, **T3** scripts.
In every new terminal: `source ~/rm_setup.sh && source ~/ros2_ws/install/setup.bash && cd ~/sce672_phase4`
(no `rm_setup.sh`? use `source /opt/ros/jazzy/setup.bash`).

**0. Once, before the lab (PC only, no robot).**
```bash
git clone https://github.com/Ziad-Behairy/SCE672-Phase4-EKF-Bearing ~/sce672_phase4
ln -s ~/sce672_phase4/src/rm_bearing_ekf ~/ros2_ws/src/rm_bearing_ekf
cd ~/ros2_ws && colcon build --symlink-install --packages-select rm_bearing_ekf && source install/setup.bash
sudo apt install -y python3-numpy python3-matplotlib python3-yaml python3-pytest python3-opencv \
     latexmk texlive-latex-extra texlive-fonts-extra texlive-pictures
pip install --break-system-packages pupil-apriltags      # as in Phases 2-3 (skip if it is already there)
cd ~/sce672_phase4 && python3 -m pytest -q               # expect: all passed
```
Do not `pip install -r requirements.txt` on the ROS PC: pip's numpy 2 breaks `cv_bridge`. The apt packages are the same libraries.

**1. Power on the robot** (router/STA mode as in Phases 2-3), wait for the chime. **T1**, the driver:
```bash
ros2 launch robomaster_ros ep.launch conn_type:=sta video_resolution:=720 chassis_timeout:=0.6 tof_0:=true chassis_twist_to_wheel_speeds:=true
```
`chassis_twist_to_wheel_speeds:=true` is required (2026-12-05): in the default speed mode the chassis firmware holds a gyro
heading and turned the robot by itself after it had been lifted. Boot the robot on the floor and do not touch it until
the chime. Run every trial with `scripts/robot/run_trial.sh N` (arm pose, 10 s zero-speed check, then the launch).
Check in T3: `ros2 topic hz /odom` (≈ 20+ Hz) and `ros2 topic hz /camera/image_color` (≈ 15-30 Hz).

**2. Sign check (2 min).** T2: `ros2 run rm_bearing_ekf tag_detector`. T3: `python3 scripts/sign_check.py`.
Push the robot **10 cm forward** (camera side) by hand: `sum ds` ≈ **+0.10**. Enter, turn it ~20° **left**: `sum dtheta` ≈ **+0.35**.
Hold the tag **left** in the camera view: **beta > 0**. Wrong sign → flip `drive.odom_v_sign` / `drive.odom_w_sign` in
`config/params.yaml` and repeat. Then drive direction (floor clear, 2 s creep, T3):
`timeout 2 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: -0.05}}"`. The robot must creep
**toward the camera side** and `sum ds` grow; if it goes backwards, set `drive.drive_sign: 1.0`.

**3. Alpha check (2 min).** Tag at **1.00 m ahead of the lens and 0.40 m to the left** (tape both). T3:
`python3 scripts/check_alpha.py --forward 1.00 --left 0.40`. It says whether 905 px holds; if not, apply what it prints.

**4. Lay out the floor and tape the geometry.** Masking-tape a straight **path line** (≥ 1.7 m) and a **start mark S**
across it. The robot starts with its chassis front centre on S, axis on the line; put tape around the wheels so it goes
back to the same spot. Origin = robot centre at the start, +x along the line, +y to the left.
Measure (mm): `front_offset` (robot centre = mid-axle → chassis front edge), `rear_offset` (centre → rear edge),
`cam_offset` (centre → camera lens along the axis). Place the tag **vertical**, facing the start, turned ~20° toward the
path, centre at **x ≈ 2.00 m from the origin** (= 2.00 − front_offset from S along the line) and **y ≈ 0.45 m left** of
the line. Tape its centre: x = front_offset + (S → tag along the line), y = offset to the left. Then (your numbers):
```bash
python3 scripts/apply_calibration.py --no-calibration --tag 2.003 0.448 --cam-offset 0.118 --front-offset 0.158 --rear-offset 0.162
```
It prints the **layout check**. With alpha = 905 the planned (2.00, 0.45) puts the tag at the image edge at the end of
the drive. If it says TOO CLOSE, move the tag to about **(2.10, 0.40)**, tape it again and rerun the line. Test a
layout without writing: add `--dry-run`.

**5. Bearing noise R (1 min).** Robot parked on S, tag at its place, detector still in T2:
`python3 scripts/calib_bearing.py --frames 300`. Then **Ctrl+C the detector in T2** (the launch file starts its own).

**6. Odometry noise Q (10 min).** `python3 scripts/calib_odom.py`. It drives 3 times (1.20 m, tag not needed). After
each drive it asks: **tape distance** along the line from S to the chassis front centre, and **lateral offset** of the
robot centre (average of the front-centre and rear-centre offsets from the line, + = left). Put the robot back on S each time.

**7. Apply and commit.** `python3 scripts/apply_calibration.py` (shows the diff), then
`git add config/params.yaml data/calibration && git commit -m "Phase 4 calibration" && git push`.
Do not change `params.yaml` again until all trials are done.

**8. Dry run, wheels on the box.** `ros2 launch rm_bearing_ekf bearing_ekf.launch.py trial:=99`: check
`WAIT -> DRIVE -> STOP -> SETTLE -> DONE` and the wheels turn the right way. Then `rm -r data/trials/trial_99`.

**9. The trials, N = 1 … 10** (same room, light, tag; battery > 50 %):
1. Place the robot on the marks. Don't touch it after this.
2. T2: `ros2 launch rm_bearing_ekf bearing_ekf.launch.py trial:=N` (for the 2 filmed trials add `save_frames:=true`,
   start the phone first and note the phone time when you press Enter).
3. Wait for `Trial N done (path_length reached)`. Anything else = NOT VALID: put it back and run the same N again.
4. Tape without moving the robot (twice, mm): **X_front** = S → chassis front centre along the line,
   **Y_front**, **Y_rear** = front-centre and rear-centre offsets from the line (+ left).
5. T3: `python3 scripts/add_measurement.py N --front-rear X_front Y_front Y_rear` (prints both errors). Fill the sheet.

**10. After trial 10.** `./run_all.sh` → table, figures, `report/main.pdf`, `report/overleaf_upload.zip`, video.
For the 3D panel of the real EP model in the video, use the Phase 3 video venv:
`VIDEO_PYTHON="env -u PYTHONPATH $HOME/phase3_video_venv/bin/python" ./run_all.sh` (without it the video has no 3D panel).
`git add data results report && git commit -m "Phase 4 trials and report" && git push`. Upload the video, put its
link in `README.md` and `\videolink` in `report/main.tex`, write the two red TBD paragraphs (discussion, conclusion),
run `./run_all.sh --no-video` again and submit.

### Trial sheet
Date ____ Room ____ Battery ____ % front_offset ____ rear_offset ____ cam_offset ____ tag ( ____ , ____ ) alpha ____

| N | Time | Stop reason | X_front (m) | Y_front (m) | Y_rear (m) | EKF err (cm) | Odom err (cm) | Filmed | Notes |
|---|---|---|---|---|---|---|---|---|---|
| 1 | | | | | | | | | |
| 2 | | | | | | | | | |
| 3 | | | | | | | | | |
| 4 | | | | | | | | | |
| 5 | | | | | | | | | |
| 6 | | | | | | | | | |
| 7 | | | | | | | | | |
| 8 | | | | | | | | | |
| 9 | | | | | | | | | |
| 10 | | | | | | | | | |

| Symptom | Fix |
|---|---|
| Stays in WAIT | tag not seen: `ros2 run rqt_image_view rqt_image_view /tag/debug_image`; light, angle; the detector log prints the decision margin, lower `detector.min_decision_margin` if it is just under it |
| Ends `ToF ... (safety)` | something in front of the ToF sensor |
| Many `glitches` in summary.json | Wi-Fi: router mode, phone hotspot off |
| `tag/bearing` published twice as fast as expected | a second detector still runs in T2: Ctrl+C it |
