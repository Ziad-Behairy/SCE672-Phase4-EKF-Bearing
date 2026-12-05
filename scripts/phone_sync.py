#!/usr/bin/env python3
"""Find --phone-offset for make_video.py automatically: the phone time (s) at log t = 0 of a trial.

    python3 scripts/phone_sync.py --trial 99 --phone video_input/phone.mp4

The robot's speed profile from the trial log (ds/dt of the odometry increments) is matched against the amount of
motion in the phone video (mean absolute difference of consecutive frames, downscaled). The offset with the highest
normalised correlation wins. A HANDHELD phone that follows the robot adds its own
motion: check the plot and the frames, and pass a visually checked offset to make_video.py if they disagree. Prints the offset and how well it fits; writes results/video/phone_sync_trialNN.png.
"""
import argparse
import csv
from pathlib import Path

import cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt   # noqa: E402
import numpy as np                # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
HZ = 10.0


def log_speed(trial):
    rows = list(csv.DictReader(open(ROOT / 'data' / 'trials' / f'trial_{trial:02d}' / 'log.csv', newline='')))
    od = [(float(r['t']), float(r['ds'])) for r in rows if r['type'] == 'odom']
    t = np.array([o[0] for o in od])
    s = np.cumsum([o[1] for o in od])
    grid = np.arange(0.0, t[-1] + 2.0, 1.0 / HZ)
    pos = np.interp(grid, t, s)
    v = np.gradient(pos, 1.0 / HZ)
    return grid, np.clip(v, 0, None)


def phone_motion(path, max_seconds=None):
    cap = cv2.VideoCapture(str(path))
    fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    step = max(1, int(round(fps / HZ)))
    prev, vals, times = None, [], []
    k = 0
    while True:
        ok = cap.grab()
        if not ok:
            break
        if k % step == 0:
            ok, img = cap.retrieve()
            if not ok:
                break
            g = cv2.GaussianBlur(cv2.cvtColor(cv2.resize(img, (160, 90)), cv2.COLOR_BGR2GRAY), (5, 5), 0)
            g = g.astype(np.float32)
            if prev is not None:
                vals.append(float(np.abs(g - prev).mean()))
                times.append(k / fps)
            prev = g
        k += 1
        if max_seconds and k / fps > max_seconds:
            break
    return np.array(times), np.array(vals), fps, n / fps


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--trial', type=int, required=True)
    ap.add_argument('--phone', required=True)
    a = ap.parse_args()
    lt, lv = log_speed(a.trial)
    pt, pv, fps, dur = phone_motion(a.phone)
    grid = np.arange(0.0, pt[-1], 1.0 / HZ)
    pm = np.interp(grid, pt, pv)
    pm = (pm - pm.mean()) / (pm.std() + 1e-9)
    lz = (lv - lv.mean()) / (lv.std() + 1e-9)
    best, best_c = 0.0, -1e9
    for i in range(0, max(1, len(pm) - len(lz) + 1)):              # full overlap only
        seg = pm[i:i + len(lz)]
        c = float(np.dot(seg, lz[:len(seg)]) / len(seg))
        if c > best_c:
            best_c, best = c, i / HZ
    print(f'phone: {dur:.1f} s at {fps:.1f} fps; trial {a.trial}: {lt[-1]:.1f} s of log')
    print(f'phone offset = {best:.2f} s  (correlation {best_c:.2f}; > 0.5 is a clear match)')
    out = ROOT / 'results' / 'video'
    out.mkdir(parents=True, exist_ok=True)
    fig, ax = plt.subplots(figsize=(8, 2.6), dpi=120)
    ax.plot(grid, pm, lw=1, color='#69707A', label='phone motion (z)')
    ax.plot(lt + best, lz, lw=2, color='#2A78D6', label='robot speed from log (z), shifted')
    ax.set_xlabel('phone time (s)'), ax.legend(loc='upper right', fontsize=8)
    fig.tight_layout(), fig.savefig(out / f'phone_sync_trial{a.trial:02d}.png'), plt.close(fig)
    print(out / f'phone_sync_trial{a.trial:02d}.png')
    print(f'OFFSET {best:.2f}')


if __name__ == '__main__':
    main()
