# SCE-672 Phases 4 and 5: plan

## What each project needs
| | Phase 4 (late, finish first) | Phase 5 (big one) |
|---|---|---|
| Estimate | robot pose (x, y, heading) during a straight drive | positions of 3 fixed tags and their 3 pairwise distances |
| Sensors | odometry (prediction) + camera bearing to 1 tag | ToF range once + odometry once + relative bearings to 3 tags at 2 stops |
| Filter | EKF with Q and R, eqs 13A.4, 13A.5, 13B.3 | 4-state scalar-update KF, steps K11-K24, no Q |
| Calibration | bearing noise (parked frames), odometry noise (3 drives) | sigma_rel (N3-N5), ToF at 3 distances x 50 (N6), 3 drives (N7) |
| Trials | 8-10: final pose by odometry, by EKF, by tape | 5: range, travel, tag positions, pairwise vs tape |
| Must show | error table, mean errors, 1-sigma of x and y, trajectories, consistency | signed errors, MAE, range, ellipses, K27 sensor vs odometry, K28 mean d2 |
| Optional | full EKF vs no covariance propagation, K vs reading number | none |
| Submit | report, GitHub link, video | report (sketch/photo + plot), GitHub link with K11-K24 test, YouTube video |

## Reused from earlier phases
- Phase 3 repo: tag detector (pupil-apriltags on 720p), `/odom` pose handling and glitch guard, ToF `range_0`
  subscription, safe stop, trial logger, `add_measurement.py`, `make_video.py`, LaTeX report template.
- Phase 2 repo: driver launch line, sign conventions (`drive_sign -1`, `odom_v_sign -1`), AprilTag PDF.
- Not reused: Phase 3 range from tag pose and its intrinsics. Both phases now use the course alpha = 905 px.

## Already done here (tested)
- Phase 4: EKF core + 6 tests + replay script that writes the table, trajectory plot and optional gain plot.
- Phase 5: K6-K29 estimator + test that reproduces every number of the worked example (6 passed).

## Schedule
**Step 0, Windows, 10 min.** Create both GitHub repos and push the scaffolds (commands in the reply).

**Step 1, Linux with Claude Code, ~2 h.** In each repo run `claude`, say: "Read CLAUDE.md and do the jobs in
order; stop and ask me before running anything on the robot." It builds the ROS packages from the Phase 3 code.

**Step 2, lab session 1 (Phase 4 + shared calibration), ~3 h.**
1. Sign check (10 cm push), alpha check (tag at 1.00 m ahead, 0.40 m left).
2. Bearing noise: park, 200+ frames.
3. Three straight drives with tape: gives Phase 4 `sigma_ds_per_m`. If you drive ~1.2 m, this is also Phase 5 N7.
4. Phase 4 trials 1-10, tape the final robot centre after each. Film 2 of them for the video.
5. Same evening: `python scripts/replay.py`, report, video, submit Phase 4.

**Step 3, lab session 2 (Phase 5), ~3 h.**
1. Board with the three tags at D = 2.4 m (or 1.6-2.0 if detection is weak), squared to the path.
2. N6 ToF at three distances x 50, N3-N5 sigma_rel at halfway.
3. Five trials. Write all five estimates. THEN tape the three pairwise distances.
4. `scripts/evaluate.py`, report, video to the course YouTube channel, submit.

## Risks to check first
- alpha 905 vs Phase 2 fx 628.6: a wrong alpha is a scale error in every bearing (Phase 5 map size).
- AprilTag detection at 2.4 m on 720p with a vertical print; the sheet's 3 m figure is for DJI's own markers.
- The camera cannot turn: Phase 4 tag must stay inside +-35 deg for the whole drive (tag at (2.0, 0.45) with a
  1.2 m drive ends at 29 deg).
- Heading must be held by odometry, not steered by the tag, or the camera stops being an independent sensor.
