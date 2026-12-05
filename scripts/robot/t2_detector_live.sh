#!/usr/bin/env bash
source ~/rm_setup.sh >/dev/null 2>&1 && source ~/ros2_ws/install/setup.bash && cd ~/sce672_phase4
ros2 run rm_bearing_ekf tag_detector 2>&1 | tee ~/sce672_phase4/log/t2_detector.log
