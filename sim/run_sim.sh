#!/usr/bin/env bash
# Simulated run day on any Ubuntu 24.04 + ROS 2 Jazzy machine (the package must be built, see RUN_ON_ROBOT step 0):
#
#   source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash
#   sim/run_sim.sh            # ~10 min: calibration + 10 trials + table, figures, report, video
#   TRIALS=8 sim/run_sim.sh
#
# Runs in a scratch copy of the repo, so config/params.yaml and data/ of the repo are NEVER touched (no mixing with the
# real run day). The results land in sim/output/ (data, calibration, params used, results, report files, video,
# sim_truth.json with the true poses and the random errors of every trial).
set -euo pipefail
REPO="$(cd "$(dirname "$0")/.." && pwd)"
WORK="${SIM_WORK:-$(mktemp -d)/phase4_sim}"
OUT="$REPO/sim/output"
PY=${PYTHON:-python3}

echo "repo: $REPO"
echo "scratch copy: $WORK"
mkdir -p "$WORK"
(cd "$REPO" && git ls-files | grep -v -E '^(data/trials/|data/calibration/|results/.+|sim/output/)' | tar -cf - -T -) \
  | (cd "$WORK" && tar -xf -)
mkdir -p "$WORK/data" "$WORK/results"

ros2 pkg prefix rm_bearing_ekf >/dev/null || { echo "build and source the workspace first (RUN_ON_ROBOT step 0)"; exit 1; }
# start the ros2 daemon OUTSIDE the tee pipe: a daemon started inside it inherits the pipe and tee never ends
ros2 daemon start >/dev/null 2>&1 || true
(cd "$WORK" && $PY sim/sim_day.py --work "$WORK" --trials "${TRIALS:-10}") 2>&1 | tee "$WORK/sim_day.log"

echo "== collecting into sim/output"
rm -rf "$OUT"
mkdir -p "$OUT/config" "$OUT/data" "$OUT/report"
cp "$WORK/config/params.yaml" "$OUT/config/"
cp -r "$WORK/data/calibration" "$WORK/data/trials" "$OUT/data/"
[ -d "$WORK/data/discarded" ] && cp -r "$WORK/data/discarded" "$OUT/data/"
cp -r "$WORK/results" "$OUT/results"
cp -r "$WORK/report/generated" "$WORK/report/figures" "$OUT/report/"
cp "$WORK/report/overleaf_upload.zip" "$OUT/report/"
[ -f "$WORK/report/main.pdf" ] && cp "$WORK/report/main.pdf" "$OUT/report/report_simulation.pdf"
cp "$WORK/sim_truth.json" "$WORK/sim_world.yaml" "$WORK/sim_day.log" "$OUT/"
echo "DONE: $OUT"
echo "the full report folder (for the PDF) is $WORK/report"
