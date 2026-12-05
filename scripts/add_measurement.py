#!/usr/bin/env python3
"""Type in the tape-measured final position of the robot CENTRE for trial N (trial frame: origin = robot centre at
the start, +x = driving direction, +y = left). Writes data/trials/trial_NN/measured.json. No ROS needed.

    python3 scripts/add_measurement.py 3 1.214 0.006
        x, y of the robot centre directly (m)

    python3 scripts/add_measurement.py 3 --front-rear 1.052 0.009 0.004
        what is easy to tape (m):  X_front  distance along the taped line, start mark -> chassis front centre now
                                   Y_front  offset of the chassis front centre from the line, + = left
                                   Y_rear   offset of the chassis rear centre from the line, + = left
        The start mark is where the chassis front centre was at the start, i.e. at x = front_offset.
        Centre: heading th = asin((Y_front - Y_rear)/(front_offset + rear_offset)),
                x = front_offset + X_front - front_offset cos th,  y = Y_front - front_offset sin th

It then prints the odometry-only and EKF errors of this trial (from summary.json) and the next command.
"""
import argparse
import json
import math

from p4common import TRIALS_DIR, load_params, next_step, now_str


def centre_from_front_rear(x_front, y_front, y_rear, front, rear):
    th = math.asin(max(-1.0, min(1.0, (y_front - y_rear) / (front + rear))))
    return front + x_front - front * math.cos(th), y_front - front * math.sin(th), th


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('trial', type=int, help='trial number N')
    ap.add_argument('xy', type=float, nargs='*', help='x y of the robot centre (m)')
    ap.add_argument('--front-rear', type=float, nargs=3, metavar=('X_FRONT', 'Y_FRONT', 'Y_REAR'))
    ap.add_argument('--note', default='', help='anything odd in this trial (kept in measured.json)')
    ap.add_argument('--force', action='store_true', help='write even if the trial has no log.csv')
    a = ap.parse_args()
    if bool(a.front_rear) == (len(a.xy) == 2) or (a.xy and len(a.xy) != 2):
        ap.error('give either  x y  or  --front-rear X_FRONT Y_FRONT Y_REAR')
    folder = TRIALS_DIR / f'trial_{a.trial:02d}'
    if not (folder / 'log.csv').exists() and not a.force:
        raise SystemExit(f'{folder}/log.csv not found: run the trial first '
                         f'(ros2 launch rm_bearing_ekf bearing_ekf.launch.py trial:={a.trial}) or use --force')
    prm = load_params()
    rec = dict(time=now_str(), note=a.note)
    if a.front_rear:
        f, r = prm['robot']['front_offset'], prm['robot']['rear_offset']
        x, y, th = centre_from_front_rear(*a.front_rear, f, r)
        rec.update(method='front-rear', raw=dict(x_front=a.front_rear[0], y_front=a.front_rear[1],
                                                 y_rear=a.front_rear[2], front_offset=f, rear_offset=r),
                   theta_tape=th)
        print(f'robot centre: x = {x:.4f} m, y = {y:+.4f} m (heading from the tape {math.degrees(th):+.2f} deg)')
    else:
        x, y = a.xy
        rec.update(method='centre')
    rec.update(x=x, y=y)
    folder.mkdir(parents=True, exist_ok=True)
    (folder / 'measured.json').write_text(json.dumps(rec, indent=2))

    summ = folder / 'summary.json'
    if summ.exists():
        s = json.loads(summ.read_text())
        ox, oy, _ = s['odom_only_final']
        ex, ey, _ = s['ekf_final']
        sx, sy, _ = s['ekf_sigma_final']
        print(f'trial {a.trial}: tape ({x:.4f}, {y:+.4f})')
        print(f'  odometry only ({ox:.4f}, {oy:+.4f})  error {100 * math.hypot(ox - x, oy - y):.2f} cm')
        print(f'  EKF           ({ex:.4f}, {ey:+.4f})  error {100 * math.hypot(ex - x, ey - y):.2f} cm   '
              f'|ex| {100 * abs(ex - x):.2f} vs sigma_x {100 * sx:.2f} cm, |ey| {100 * abs(ey - y):.2f} vs sigma_y '
              f'{100 * sy:.2f} cm')
        if not s.get('valid', True):
            print(f'  WARNING: this trial is NOT valid ({s.get("stop_reason")}). Run it again with the same N.')
    print(f'-> {folder / "measured.json"}')
    done = sorted(p.parent.name for p in TRIALS_DIR.glob('trial_*/measured.json'))
    print(f'{len(done)} trial(s) measured: {", ".join(d[-2:] for d in done)}')
    if len(done) >= 8:
        next_step(f'ros2 launch rm_bearing_ekf bearing_ekf.launch.py trial:={a.trial + 1}    # if you do more (max 10)',
                  './run_all.sh          # table, figures, filled report PDF, Overleaf zip and video')
    else:
        next_step(f'ros2 launch rm_bearing_ekf bearing_ekf.launch.py trial:={a.trial + 1}')


if __name__ == '__main__':
    main()
