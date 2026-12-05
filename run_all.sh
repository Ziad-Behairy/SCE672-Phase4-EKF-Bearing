#!/usr/bin/env bash
# After the trials, ONE command: table + figures -> filled report -> PDF -> Overleaf zip -> video.
#
#   ./run_all.sh                      # everything (video of the trial with saved camera frames)
#   ./run_all.sh --no-video           # skip the video (it takes a minute or two)
#   VIDEO_ARGS="--trial 3 --phone ~/Videos/trial3.mp4 --phone-offset 2.4" ./run_all.sh
#   VIDEO_PYTHON="env -u PYTHONPATH $HOME/phase3_video_venv/bin/python" ./run_all.sh   # 3D panel, real EP model
#
# Outputs: results/table.{md,csv}, results/summary.json, results/fig_*.png, report/main.pdf,
#          report/overleaf_upload.zip, results/video/phase4_trial_NN.mp4
set -euo pipefail
cd "$(dirname "$0")"
PY=${PYTHON:-python3}
VIDEO=1
for a in "$@"; do
  case "$a" in
    --no-video) VIDEO=0 ;;
    -h|--help) sed -n '2,10p' "$0"; exit 0 ;;
    *) echo "unknown option $a"; exit 2 ;;
  esac
done

echo "== 1/5 replay: table and figures"
$PY scripts/replay.py
$PY scripts/analysis_extra.py

echo "== 2/5 fill the report"
$PY scripts/fill_report.py --no-zip

echo "== 3/5 build the PDF"
if command -v latexmk >/dev/null 2>&1; then
  (cd report && latexmk -pdf -interaction=nonstopmode -halt-on-error main.tex >/dev/null) \
    && echo "report/main.pdf" || { echo "LaTeX failed: see report/main.log"; exit 1; }
elif command -v pdflatex >/dev/null 2>&1; then
  (cd report && for i in 1 2; do pdflatex -interaction=nonstopmode -halt-on-error main.tex >/dev/null; done) \
    && echo "report/main.pdf" || { echo "LaTeX failed: see report/main.log"; exit 1; }
else
  echo "no LaTeX here (sudo apt install latexmk texlive-latex-extra texlive-fonts-extra): use the Overleaf zip"
fi

echo "== 4/5 Overleaf zip"
$PY scripts/fill_report.py --zip-only

if [ "$VIDEO" = 1 ]; then
  echo "== 5/5 video"
  # VIDEO_PYTHON: a python with pyrender for the 3D panel of the real EP model, e.g. the Phase 3 video venv:
  #   VIDEO_PYTHON="env -u PYTHONPATH $HOME/phase3_video_venv/bin/python" ./run_all.sh
  # shellcheck disable=SC2086
  ${VIDEO_PYTHON:-$PY} scripts/make_video.py ${VIDEO_ARGS:-}
else
  echo "== 5/5 video skipped (--no-video)"
fi

echo
echo "DONE. Check report/main.pdf, then:"
echo "  git add data results report && git commit -m 'Phase 4 trials and report' && git push"
echo "  upload results/video/*.mp4, put the link in README.md and report/main.tex (\\videolink), ./run_all.sh --no-video"
