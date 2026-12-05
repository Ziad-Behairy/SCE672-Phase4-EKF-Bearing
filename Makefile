# Same pipeline as run_all.sh, step by step. `make` = everything after the trials.
PY ?= python3

.PHONY: all test replay report pdf zip video build
all:
	./run_all.sh

test:
	$(PY) -m pytest -q

replay:
	$(PY) scripts/replay.py

report: replay
	$(PY) scripts/fill_report.py --no-zip

pdf: report
	cd report && latexmk -pdf -interaction=nonstopmode -halt-on-error main.tex

zip:
	$(PY) scripts/fill_report.py --zip-only

video:
	$(PY) scripts/make_video.py

build:
	cd ~/ros2_ws && colcon build --symlink-install --packages-select rm_bearing_ekf
