#!/usr/bin/env bash
N=$1; EXTRA=$2
source ~/rm_setup.sh >/dev/null 2>&1 && source ~/ros2_ws/install/setup.bash && cd ~/sce672_phase4
ros2 launch rm_bearing_ekf bearing_ekf.launch.py trial:=$N $EXTRA 2>&1 | tee ~/sce672_phase4/log/trial_$N.log
exec bash
