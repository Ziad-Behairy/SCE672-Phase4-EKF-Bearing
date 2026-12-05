#!/usr/bin/env bash
source ~/rm_setup.sh && source ~/ros2_ws/install/setup.bash && cd ~/sce672_phase4
ros2 launch robomaster_ros ep.launch conn_type:=sta video_resolution:=720 chassis_timeout:=0.6 tof_0:=true chassis_twist_to_wheel_speeds:=true 2>&1 | tee ~/sce672_phase4/log/t1_driver.log
exec bash
