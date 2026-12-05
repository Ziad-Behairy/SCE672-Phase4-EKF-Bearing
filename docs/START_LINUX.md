# Start here on the Linux robot PC

What happens when you boot Linux to do the real run. The detailed steps are in [RUN_ON_ROBOT.md](RUN_ON_ROBOT.md);
this page is the order and where the data goes.

## 1. Get the code (PC only, robot off)
- First time: run **step 0** of RUN_ON_ROBOT.md (clone to `~/sce672_phase4`, link into `~/ros2_ws/src`,
  `colcon build`, apt packages, `pupil-apriltags`, `pytest`, expect all passed).
- Already cloned: `cd ~/sce672_phase4 && git pull` then
  `cd ~/ros2_ws && colcon build --symlink-install --packages-select rm_bearing_ekf`.
- `config/params.yaml` must still show the placeholders (`sigma_ds_per_m: 0.03`, `sigma_bearing: 0.004`):
  the real calibration writes the real values.

## 2. Robot day (robot on)
RUN_ON_ROBOT.md steps 1 to 10, in order:
1. Driver (T1), rates check.
2. Sign check (`sign_check.py`).
3. Alpha check (`check_alpha.py`).
4. Floor layout, tape, `apply_calibration.py --no-calibration ...` and the layout check.
5. Bearing noise R (`calib_bearing.py`).
6. Odometry noise Q (`calib_odom.py`, 3 drives).
7. `apply_calibration.py`, commit and push the calibration.
8. Dry run on the box (trial 99, then delete it).
9. Trials 1 to 10 (`bearing_ekf.launch.py trial:=N`, then `add_measurement.py`). Film 2 of them
   with the phone and `save_frames:=true`.
10. `VIDEO_PYTHON="env -u PYTHONPATH $HOME/phase3_video_venv/bin/python" ./run_all.sh`.

## 3. Where the data goes (real and simulation never mix)
| What | Folder | Made by |
|---|---|---|
| Real calibration | `data/calibration/`, `config/params.yaml` | robot day steps 5-7 |
| Real trials | `data/trials/trial_NN/` | robot day step 9 |
| Real results, figures, report, video | `results/`, `report/` | `run_all.sh` |
| Simulation (SIMULATION label) | `sim/output/` | GitHub Actions `sim.yml`, never on the robot PC |

`replay.py` refuses to mix demo, sim and real trials.

## 4. Push and merge
```bash
git add config/params.yaml data results report
git commit -m "Phase 4 trials and report"
git pull --rebase      # the simulation results may have been pushed to sim/output/ meanwhile
git push
```
The two never touch the same files, so the rebase has no conflicts. After that, the comparison of real and simulated
trials is done from `results/` and `sim/output/`.

## 5. Prompt for the Claude Code session in VS Code (Linux)
Open `~/sce672_phase4` in VS Code, start Claude Code, paste:

```text
You are helping me run SCE-672 Phase 4 on the real RoboMaster EP. Repo: ~/sce672_phase4 (Ubuntu 24.04, ROS 2 Jazzy).
Read CLAUDE.md, docs/START_LINUX.md and docs/RUN_ON_ROBOT.md first, then follow RUN_ON_ROBOT.md step by step.
Rules:
- Explain to me in Egyptian Arabic, commands in code blocks, one step at a time; wait for my output before the next step.
- I control the robot. Never move it, send cmd_vel or launch a drive without my explicit OK for that step.
- Never invent or edit measurements: tape values come only from me. params.yaml changes only via scripts/apply_calibration.py.
- Do not touch sim/output/ (simulation data). Real data only in data/ and results/.
- If a check fails (sign, alpha, layout, NOT VALID trial), stop, show me the output and the fix from RUN_ON_ROBOT.md.
Start with step 0 check: git pull, colcon build, pytest. The robot is being powered on now.
```
