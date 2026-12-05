#!/usr/bin/env python3
"""Measure the camera bearing noise R = sigma_bearing^2 with the robot PARKED and the tag in view.

Park the robot on the start marks, tag at its trial position, driver + detector running:

    ros2 run rm_bearing_ekf tag_detector              # terminal 2 (driver already in terminal 1)
    python3 scripts/calib_bearing.py --frames 300      # terminal 3, at least 200 frames

    sigma_bearing = max(std(beta), 1/alpha)            (floor: one pixel of the tag centre column)

The robot does not move, so every frame sees the same true angle and the spread is the measurement noise.
Saves the frames to data/calibration/bearing_frames.csv and the result to data/calibration/calibration.json.
"""
import argparse
import csv
import math

from p4common import CALIB_DIR, collect_bearings, load_params, next_step, now_str, std, update_calibration


def sigma_from(betas, alpha):
    s = std(betas)
    return max(s, 1.0 / alpha), s


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--frames', type=int, default=300, help='frames to record (at least 200, default 300)')
    ap.add_argument('--timeout', type=float, default=120.0)
    ap.add_argument('--csv', help='recompute from a saved bearing_frames.csv instead of listening to ROS')
    a = ap.parse_args()
    if a.frames < 200 and not a.csv:
        raise SystemExit('Use at least 200 frames (--frames 200 or more).')
    prm = load_params()
    alpha = prm['camera']['alpha']

    if a.csv:
        with open(a.csv, newline='') as fh:
            rows = [(float(r['t_unix']), float(r['u_px']), float(r['beta']), float(r['decision_margin']))
                    for r in csv.DictReader(fh)]
    else:
        print(f'Recording {a.frames} frames of tag/bearing. Do not touch the robot or the tag ...')
        rows = collect_bearings(a.frames, a.timeout)
        if len(rows) < 200:
            raise SystemExit(f'Only {len(rows)} readings (< 200): nothing saved. Check the tag is in view and lit.')
        CALIB_DIR.mkdir(parents=True, exist_ok=True)
        with open(CALIB_DIR / 'bearing_frames.csv', 'w', newline='') as fh:
            w = csv.writer(fh)
            w.writerow(['t_unix', 'u_px', 'beta', 'decision_margin'])
            for r in rows:
                w.writerow([f'{r[0]:.3f}', f'{r[1]:.2f}', f'{r[2]:.7f}', f'{r[3]:.1f}'])

    us, betas, margins = [r[1] for r in rows], [r[2] for r in rows], [r[3] for r in rows]
    sigma, raw = sigma_from(betas, alpha)
    rate = (len(rows) - 1) / (rows[-1][0] - rows[0][0]) if len(rows) > 1 and rows[-1][0] > rows[0][0] else float('nan')
    print(f'\n{len(rows)} frames at {rate:.1f} /s: u = {sum(us) / len(us):.2f} px (std {std(us):.3f} px), '
          f'beta = {math.degrees(sum(betas) / len(betas)):+.3f} deg, decision margin {min(margins):.0f}..{max(margins):.0f}')
    print(f'std(beta) = {raw:.6f} rad ({math.degrees(raw):.4f} deg); floor 1/alpha = {1 / alpha:.6f} rad')
    print(f'sigma_bearing = {sigma:.6f} rad  ->  R = {sigma ** 2:.3e} rad^2'
          + ('   (floor used: the parked spread is below one pixel)' if sigma > raw else ''))
    update_calibration('bearing', dict(time=now_str(), n=len(rows), rate_hz=rate, u_mean=sum(us) / len(us),
                                       u_std=std(us), beta_mean=sum(betas) / len(betas), beta_std=raw,
                                       floor=1 / alpha, sigma_bearing=sigma, alpha=alpha,
                                       margin_min=min(margins), margin_max=max(margins)))
    next_step('python3 scripts/calib_odom.py          # three straight drives with the tape')


if __name__ == '__main__':
    main()
