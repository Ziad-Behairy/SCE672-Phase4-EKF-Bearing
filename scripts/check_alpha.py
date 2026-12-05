#!/usr/bin/env python3
"""Check the course value alpha (905 px at 720p) before trusting it. Two minutes, not a calibration.

Put the tag at a taped position relative to the CAMERA LENS: `forward` metres ahead along the robot's axis and
`left` metres to the left (+ = left). Robot parked, driver and detector running:

    ros2 run rm_bearing_ekf tag_detector                       # terminal 2 (driver already in terminal 1)
    python3 scripts/check_alpha.py --forward 1.00 --left 0.40  # terminal 3

It reads N frames of the tag centre column u and prints
    alpha = (640 - u) / (left / forward)
next to the config value (params.yaml camera.alpha) and the Phase 2 camera_info fx = 628.6 px.
Saves the frames to data/calibration/alpha_check.csv and the result to data/calibration/calibration.json.
Use the value the check supports (apply it with scripts/apply_calibration.py --alpha ...) and say so in the report.
"""
import argparse
import csv
import math

from p4common import CALIB_DIR, collect_bearings, load_params, next_step, now_str, std, update_calibration

FX_PHASE2 = 628.6


def alpha_from(u_mean, forward, left, u0=640.0):
    return (u0 - u_mean) / (left / forward)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--forward', type=float, default=1.00, help='tape, camera lens -> tag centre along the axis (m)')
    ap.add_argument('--left', type=float, default=0.40, help='tape, sideways offset of the tag centre, + = left (m)')
    ap.add_argument('--frames', type=int, default=100, help='frames to average (default 100)')
    ap.add_argument('--timeout', type=float, default=60.0)
    ap.add_argument('--csv', help='recompute from a saved alpha_check.csv instead of listening to ROS')
    a = ap.parse_args()
    prm = load_params()
    u0, alpha_cfg = prm['camera']['u0'], prm['camera']['alpha']

    if a.csv:
        with open(a.csv, newline='') as fh:
            us = [float(r['u_px']) for r in csv.DictReader(fh)]
    else:
        print(f'Reading {a.frames} frames of tag/bearing (tag at {a.forward:.3f} m ahead, {a.left:+.3f} m left) ...')
        rows = collect_bearings(a.frames, a.timeout)
        if not rows:
            raise SystemExit('No tag readings: nothing saved.')
        CALIB_DIR.mkdir(parents=True, exist_ok=True)
        with open(CALIB_DIR / 'alpha_check.csv', 'w', newline='') as fh:
            w = csv.writer(fh)
            w.writerow(['t_unix', 'u_px', 'beta', 'decision_margin', 'forward', 'left'])
            for r in rows:
                w.writerow([f'{r[0]:.3f}', f'{r[1]:.2f}', f'{r[2]:.6f}', f'{r[3]:.1f}', a.forward, a.left])
        us = [r[1] for r in rows]

    u = sum(us) / len(us)
    alpha = alpha_from(u, a.forward, a.left, u0)
    true_angle = math.degrees(math.atan2(a.left, a.forward))
    print(f'\n{len(us)} frames: u = {u:.1f} px (std {std(us):.2f} px), true angle {true_angle:+.2f} deg')
    print(f'alpha = (640 - u)/(left/forward) = {alpha:.1f} px')
    print(f'  config (course value) {alpha_cfg:.1f} px  -> differs by {100 * (alpha / alpha_cfg - 1):+.1f} %')
    print(f'  Phase 2 camera_info fx {FX_PHASE2:.1f} px -> differs by {100 * (alpha / FX_PHASE2 - 1):+.1f} %')
    print(f'  with the config alpha this tag would read {math.degrees(math.atan((u0 - u) / alpha_cfg)):+.2f} deg '
          f'(true {true_angle:+.2f} deg)')
    update_calibration('alpha_check', dict(time=now_str(), forward=a.forward, left=a.left, n=len(us), u_mean=u,
                                           u_std=std(us), alpha_measured=alpha, alpha_config=alpha_cfg,
                                           fx_phase2=FX_PHASE2))
    if abs(alpha / alpha_cfg - 1) <= 0.03:
        print('\nVERDICT: the course value is supported (within 3 %). Keep it.')
        next_step('python3 scripts/calib_bearing.py --frames 300      # robot parked, tag at its trial position')
    else:
        print(f'\nVERDICT: the course value is NOT supported. Use the measured value ({alpha:.0f} px), repeat the check '
              'once at another left offset to confirm, and say so in the report.')
        next_step(f'python3 scripts/apply_calibration.py --alpha {alpha:.1f}',
                  'python3 scripts/check_alpha.py --forward 1.00 --left -0.40     # confirm on the other side')


if __name__ == '__main__':
    main()
