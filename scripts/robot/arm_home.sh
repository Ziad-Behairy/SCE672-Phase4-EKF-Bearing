#!/usr/bin/env bash
# Move the camera arm to the pose all calibration was measured in (Phase 3 saved pose) and verify it.
source ~/rm_setup.sh >/dev/null 2>&1; source ~/ros2_ws/install/setup.bash
X=0.123; Z=0.067; TOL=0.006
timeout 15 ros2 action send_goal /move_arm robomaster_msgs/action/MoveArm "{x: $X, z: $Z, relative: false}" >/dev/null 2>&1
sleep 1
read PX PZ < <(timeout 5 ros2 topic echo --once /arm_position 2>/dev/null | awk '/^  x:/{x=$2} /^  z:/{z=$2} END{print x, z}')
python3 -c "
x,z=$PX,$PZ; ok=abs(x-$X)<=$TOL and abs(z-$Z)<=$TOL
print(f'arm now x={x:.3f} z={z:.3f}  target x=$X z=$Z  ->', 'OK' if ok else 'NOT OK')"
