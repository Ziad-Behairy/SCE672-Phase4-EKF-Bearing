#!/usr/bin/env bash
# One trial, safely: fresh driver session (clears the chassis gyro heading hold, like A1's SDK off/on), arm home,
# 10 s zero-speed check (wheels still, /odom not freezing), then the trial launch in its own window.
N=$1; EXTRA=$2; L=~/sce672_phase4/log; S=$(cd "$(dirname "$0")" && pwd); mkdir -p $L
source ~/rm_setup.sh >/dev/null 2>&1; source ~/ros2_ws/install/setup.bash
echo "== 1. driver"
if timeout 3 ros2 topic echo --once /odom --field header.stamp.sec >/dev/null 2>&1; then
  echo "   running, no restart (wheel mode: no gyro heading hold to clear)"
else
  echo "   not running: starting it"
  gnome-terminal --title="T1 driver" -- bash -c $S/t1_driver.sh
  for i in $(seq 1 40); do sleep 1; timeout 2 ros2 topic echo --once /odom --field header.stamp.sec >/dev/null 2>&1 && break; done
  timeout 2 ros2 topic echo --once /odom --field header.stamp.sec >/dev/null 2>&1 || { echo "STOP: driver has no /odom"; exit 1; }
  sleep 8
fi
echo "== 2. arm home"; $S/arm_home.sh | tee /dev/stderr | grep -q "OK$" || { echo "STOP: arm not at its pose"; exit 1; }
echo "== 3. zero-speed check (robot must not move)"
for attempt in 1 2; do
  python3 $S/precheck.py && break
  [ $attempt = 2 ] && { echo "STOP: zero-speed check failed twice, trial NOT started"; exit 1; }
  echo "   retrying the check once"; sleep 2
done
[ "$N" = check ] && { echo "ALL CHECKS OK (no trial started)"; exit 0; }
echo "== 4. trial $N"; rm -f $L/trial_$N.log
gnome-terminal --title="T2 TRIAL $N" -- bash -c "$S/trial.sh $N $EXTRA"
for i in $(seq 1 75); do sleep 2; grep -qE "Trial $N done|NOT VALID|Traceback|process has died" $L/trial_$N.log 2>/dev/null && { sleep 4; break; }; done
grep -E "bearing_drive\]: " $L/trial_$N.log | sed 's/.*bearing_drive\]: //' | grep -v Logging | uniq -c | tail -12
