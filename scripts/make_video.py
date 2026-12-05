#!/usr/bin/env python3
"""Phase 4 video from a trial's own logs (adapted from the Phase 3 dashboard): robot camera with the tag box,
top view with the EKF and odometry-only paths, the filter numbers, then the final results table.

    python3 scripts/make_video.py                         # trial with saved camera frames (else the first trial)
    python3 scripts/make_video.py --trial 3               # a given trial
    python3 scripts/make_video.py --trial 3 --phone ~/Videos/phase4_trial3.mp4 --phone-offset 2.4
                                                          # phone footage in the top-left panel, synced
    python3 scripts/make_video.py --trial 3 --stills 0 5 12   # PNG stills only (check the layout quickly)

Camera frames come from the filmed trial (launch with save_frames:=true -> data/frames/trial_NN/<time>/).
Every panel is drawn from what the robot logged (log.csv, summary.json), the EKF path is the replay of that log
with params.yaml, so it is the same filter as in the report. --phone-offset: phone time (s) at log t = 0.
Output: results/video/phase4_trial_NN.mp4 (15 fps, 1280x720).
"""
import argparse
import csv
import json
import math
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt                  # noqa: E402
import numpy as np                               # noqa: E402
from matplotlib.patches import Ellipse, Polygon, Rectangle   # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from ekf_bearing.ekf import bearing_from_column, motion  # noqa: E402
from ekf_bearing.params import load_params, make_ekf     # noqa: E402

BG, PANEL, EDGE, TEXT, MUTED = '#070b12', '#0e1520', '#1c2735', '#eef3f8', '#8c99aa'
BLUE, GREEN, ORANGE, RED = '#4da3ff', '#3ddc97', '#ffb547', '#ff5d6c'
ROBOT_L, ROBOT_W = 0.32, 0.24
W, H, DPI = 1280, 720, 100


# ---------------------------------------------------------------- data
def trial_folders():
    return sorted((ROOT / 'data' / 'trials').glob('trial_*'))


def frames_for(n, t_start):
    """Annotated camera frames of trial n whose stamps fall in this run, as [(t, path)]."""
    best = []
    for d in sorted((ROOT / 'data' / 'frames' / f'trial_{n:02d}').glob('*')):
        fr = [(int(f.stem) * 1e-9 - t_start, f) for f in sorted(d.glob('*.jpg')) if f.stem.isdigit()]
        fr = [f for f in fr if -30.0 < f[0] < 300.0]
        if len(fr) > len(best):
            best = fr
    return best


def replay_timed(folder, prm):
    """Run the filter over log.csv keeping the time of every state (same filter as scripts/replay.py)."""
    with open(folder / 'log.csv', newline='') as fh:
        rows = list(csv.DictReader(fh))
    ekf = make_ekf(prm)
    odo = np.zeros(3)
    out = dict(t=[0.0], x=[ekf.x.copy()], P=[ekf.P.copy()], odo=[odo.copy()], cam_t=[], cam_beta=[], cam_ok=[])
    for r in rows:
        t = float(r['t'])
        if r['type'] == 'odom':
            ds, dth = float(r['ds']), float(r['dtheta'])
            ekf.predict(ds, dth)
            odo = motion(odo, ds, dth)
        elif r['type'] == 'cam':
            beta = float(r['beta']) if r['beta'] else bearing_from_column(float(r['u_px']), prm['camera']['alpha'],
                                                                          prm['camera']['u0'])
            rep = ekf.correct(beta)
            out['cam_t'].append(t), out['cam_beta'].append(beta), out['cam_ok'].append(rep['accepted'])
        else:
            continue
        out['t'].append(t), out['x'].append(ekf.x.copy()), out['P'].append(ekf.P.copy()), out['odo'].append(odo.copy())
    return {k: np.array(v) for k, v in out.items()}


# ---------------------------------------------------------------- drawing
def style(ax, title, sub=''):
    ax.set_facecolor(PANEL)
    for s in ax.spines.values():
        s.set_color(EDGE)
    ax.tick_params(colors=MUTED, labelsize=8)
    ax.set_title(title, loc='left', color=TEXT, fontsize=11, fontweight='bold', pad=4)
    if sub:
        ax.text(1.0, 1.01, sub, transform=ax.transAxes, ha='right', va='bottom', color=MUTED, fontsize=8)


def placeholder(ax, title, msg):
    style(ax, title)
    ax.set_xticks([]), ax.set_yticks([])
    ax.text(0.5, 0.5, msg, transform=ax.transAxes, ha='center', va='center', color=MUTED, fontsize=11)


def robot_poly(x, y, th):
    c, s = math.cos(th), math.sin(th)
    pts = [(-ROBOT_L / 2, -ROBOT_W / 2), (ROBOT_L / 2, -ROBOT_W / 2), (ROBOT_L / 2, ROBOT_W / 2), (-ROBOT_L / 2, ROBOT_W / 2)]
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in pts]


def draw_top(ax, d, i, t, prm, small=False):
    tx, ty = prm['tag']
    c = prm['robot']['cam_offset']
    style(ax, 'Top view', 'trial frame (m)')
    ax.set_xlim(-0.3, tx + 0.3), ax.set_ylim(-0.35, ty + 0.25)
    ax.set_aspect('equal', adjustable='box')
    ax.grid(color=EDGE, lw=.6, alpha=.6)
    ax.add_patch(Rectangle((tx - 0.012, ty - 0.08), 0.024, 0.16, facecolor='white'))
    ax.text(tx, ty + 0.10, f'tag ({tx:.2f}, {ty:.2f})', color=TEXT, fontsize=8, ha='center')
    ax.plot([0, prm['path_length']], [0, 0], color=MUTED, ls='--', lw=1)
    ax.plot(d['odo'][:i + 1, 0], d['odo'][:i + 1, 1], color=GREEN, lw=2, label='odometry only')
    ax.plot(d['x'][:i + 1, 0], d['x'][:i + 1, 1], color=BLUE, lw=2.4, label='EKF')
    x, y, th = d['x'][i]
    cx, cy = x + c * math.cos(th), y + c * math.sin(th)
    recent = [k for k, tc in enumerate(d['cam_t']) if 0 <= t - tc < 0.3]
    for k in recent:
        ax.plot([cx, tx], [cy, ty], color=ORANGE if d['cam_ok'][k] else RED, lw=1.8,
                alpha=max(0.0, 1 - (t - d['cam_t'][k]) / 0.3))
    P = d['P'][i][:2, :2]
    vals, vecs = np.linalg.eigh(P)
    vals = np.clip(vals, 1e-12, None)
    ang = math.degrees(math.atan2(vecs[1, 1], vecs[0, 1]))
    ax.add_patch(Ellipse((x, y), 2 * 2 * 5 * math.sqrt(vals[1]), 2 * 2 * 5 * math.sqrt(vals[0]), angle=ang,
                         facecolor=BLUE, alpha=.2, edgecolor=BLUE))
    ax.add_patch(Polygon(robot_poly(x, y, th), closed=True, facecolor='#3a4656', edgecolor=TEXT, lw=1.2))
    ax.annotate('', xy=(x + 0.18 * math.cos(th), y + 0.18 * math.sin(th)), xytext=(x, y),
                arrowprops=dict(arrowstyle='-|>', color=ORANGE, lw=2))
    ax.plot([], [], color=ORANGE, lw=2, label='bearing fix')
    ax.add_patch(Ellipse((0, 0), 0, 0, facecolor=BLUE, alpha=.2, label='2σ ×5'))
    if not small:
        ax.legend(loc='upper left', fontsize=7.5, facecolor=PANEL, edgecolor=EDGE, labelcolor=TEXT)


_SCENE = {}


def scene3d(prm):
    """The real EP model (video_tools/ep3d.py, from Phase 3), built once. None if pyrender/meshes are missing."""
    if 'scene' not in _SCENE:
        try:
            sys.path.insert(0, str(ROOT / 'video_tools'))
            from ep3d import EPScene
            _SCENE['scene'] = EPScene(tag=prm['tag'], path_length=prm['path_length'],
                                      front=prm['robot']['front_offset'])
        except Exception as e:                     # noqa: BLE001 - any missing piece: video without the 3D panel
            print(f'3D panel off ({type(e).__name__}: {e}). For the real-robot 3D model run with the Phase 3 video '
                  f'venv and the robomaster_description meshes (see video_tools/ep3d.py).')
            _SCENE['scene'] = None
    return _SCENE['scene']


def draw_3d(ax, sc, d, i, t):
    x, y, th = d['x'][i]
    ray, ok = None, True
    for k, tc in enumerate(d['cam_t']):
        if 0 <= t - tc < 0.3:
            ray, ok = max(0.0, 1 - (t - tc) / 0.3), d['cam_ok'][k]
    img = sc.render(x, y, th, ekf_path=d['x'][:i + 1, :2], odom_path=d['odo'][:i + 1, :2], P2=d['P'][i][:2, :2],
                    ray=ray, ray_ok=ok)
    style(ax, '3D replay · real EP model', 'pose = EKF estimate')
    ax.imshow(img, aspect='auto'), ax.set_xticks([]), ax.set_yticks([])
    ax.legend(handles=[plt.Line2D([], [], color=BLUE, lw=3, label='EKF'),
                       plt.Line2D([], [], color=GREEN, lw=3, label='odometry only'),
                       plt.Line2D([], [], color=ORANGE, lw=3, label='bearing fix'),
                       Ellipse((0, 0), 1, 1, facecolor=BLUE, alpha=.3, edgecolor=BLUE, label='2σ ×5')],
              loc='upper left', fontsize=7.5, facecolor=PANEL, edgecolor=EDGE, labelcolor=TEXT, framealpha=.9)


def draw_numbers(ax, d, i, t, compact=False):
    ax.set_facecolor(PANEL)
    ax.set_xticks([]), ax.set_yticks([])
    for s in ax.spines.values():
        s.set_color(EDGE)
    ax.set_title('Filter', loc='left', color=TEXT, fontsize=11, fontweight='bold', pad=4)
    x, P, o = d['x'][i], d['P'][i], d['odo'][i]
    s = np.sqrt(np.clip(np.diag(P), 0, None))
    n_cam = sum(1 for tc in d['cam_t'] if tc <= t)
    last = [b for tc, b in zip(d['cam_t'], d['cam_beta']) if tc <= t]
    lines = [('PREDICT  odometry', GREEN, f'x {o[0]:.3f}  y {o[1]:+.3f} m  θ {math.degrees(o[2]):+.1f}°'),
             ('CORRECT  camera bearing', ORANGE, f'β {math.degrees(last[-1]):+.2f}°  fixes {n_cam}' if last else '—'),
             ('ESTIMATE  EKF', BLUE, f'x {x[0]:.3f}±{s[0]:.3f}  y {x[1]:+.3f}±{s[1]:.3f} m'),
             ('', BLUE, f'θ {math.degrees(x[2]):+.2f}° ± {math.degrees(s[2]):.2f}°')]
    if compact:                                     # narrow panel: value under its label
        lines[2:4] = [(lines[2][0], BLUE, lines[2][2].replace('  y', '\ny')), ('', BLUE, lines[3][2])]
        yy = 0.92
        for label, col, val in lines:
            if label:
                ax.text(0.04, yy, label, transform=ax.transAxes, color=col, fontsize=8.5, fontweight='bold', va='top')
                yy -= 0.085
            ax.text(0.06, yy, val, transform=ax.transAxes, color=TEXT, fontsize=8.5, va='top', family='monospace')
            yy -= 0.085 * (1 + val.count('\n')) + 0.04
        return
    yy = 0.82
    for label, col, val in lines:
        ax.text(0.03, yy, label, transform=ax.transAxes, color=col, fontsize=10, fontweight='bold', va='center')
        ax.text(0.97, yy, val, transform=ax.transAxes, color=TEXT, fontsize=10, ha='right', va='center',
                family='monospace')
        yy -= 0.2


def render(d, t, prm, n, cam_img=None, phone_img=None, demo=False, sc=None):
    fig = plt.figure(figsize=(W / DPI, H / DPI), dpi=DPI, facecolor=BG)
    i = int(np.clip(np.searchsorted(d['t'], t, side='right') - 1, 0, len(d['t']) - 1))
    fig.text(0.01, 0.965, 'RoboMaster EP · EKF with a camera bearing to one tag', color=TEXT, fontsize=16,
             fontweight='bold', va='center')
    fig.text(0.01, 0.925, 'SCE-672 Phase 4 · odometry predicts, the bearing corrects', color=MUTED, fontsize=10,
             va='center')
    fig.text(0.99, 0.95, f'trial {n}   t = {max(t, 0):4.1f} s', color=TEXT, fontsize=13, ha='right', va='center',
             family='monospace')
    if demo:
        fig.text(0.99, 0.905, demo, color=RED, fontsize=12, ha='right', va='center',
                 fontweight='bold')
    ax = fig.add_axes([0.01, 0.47, 0.32, 0.38])
    if phone_img is not None:
        style(ax, 'Robot (phone)')
        ax.imshow(phone_img, aspect='auto'), ax.set_xticks([]), ax.set_yticks([])
    else:
        placeholder(ax, 'Robot (phone)', 'simulated run:\nno phone footage' if demo.startswith('SIM')
                    else 'add phone footage with\n--phone video.mp4')
    ax = fig.add_axes([0.01, 0.03, 0.32, 0.40])
    if cam_img is not None:
        style(ax, "Robot's camera", 'green box = tag, β from the column')
        ax.imshow(cam_img, aspect='auto'), ax.set_xticks([]), ax.set_yticks([])
    else:
        placeholder(ax, "Robot's camera", 'no saved frames for this trial\n(launch with save_frames:=true)')
    if sc is not None:
        draw_3d(fig.add_axes([0.37, 0.45, 0.62, 0.44]), sc, d, i, t)
        draw_top(fig.add_axes([0.37, 0.03, 0.36, 0.36]), d, i, t, prm, small=True)
        draw_numbers(fig.add_axes([0.75, 0.03, 0.24, 0.36]), d, i, t, compact=True)
    else:
        draw_top(fig.add_axes([0.37, 0.30, 0.62, 0.59]), d, i, t, prm)
        draw_numbers(fig.add_axes([0.37, 0.03, 0.62, 0.22]), d, i, t)
    fig.canvas.draw()
    img = np.asarray(fig.canvas.buffer_rgba())[:, :, :3].copy()
    plt.close(fig)
    return img


def render_table(prm):
    fig = plt.figure(figsize=(W / DPI, H / DPI), dpi=DPI, facecolor=BG)
    fig.text(0.5, 0.93, 'Results: final position error per trial', color=TEXT, fontsize=20, fontweight='bold',
             ha='center')
    path = ROOT / 'results' / 'summary.json'
    if not path.exists():
        fig.text(0.5, 0.5, 'run scripts/replay.py first', color=MUTED, fontsize=16, ha='center')
    else:
        s = json.loads(path.read_text())
        hdr = ['trial', 'odometry err (cm)', 'EKF err (cm)', 'σx (cm)', 'σy (cm)', '|ex|≤σx', '|ey|≤σy']
        cells = [[r['trial'], f"{100 * r['err_odo']:.1f}", f"{100 * r['err_ekf']:.1f}", f"{100 * r['sig_x']:.1f}",
                  f"{100 * r['sig_y']:.1f}", 'yes' if r['within_1sig_x'] else 'no',
                  'yes' if r['within_1sig_y'] else 'no'] for r in s['rows']]
        cells.append(['mean', f"{100 * s['mean_err_odo']:.1f}", f"{100 * s['mean_err_ekf']:.1f}", '', '',
                      f"{s['within_1sig_x']}/{s['n_trials']}", f"{s['within_1sig_y']}/{s['n_trials']}"])
        ax = fig.add_axes([0.08, 0.08, 0.84, 0.78])
        ax.axis('off')
        tab = ax.table(cellText=cells, colLabels=hdr, loc='upper center', cellLoc='center')
        tab.auto_set_font_size(False)
        tab.set_fontsize(12)
        tab.scale(1, 1.6)
        for (r, _), cell in tab.get_celld().items():
            cell.set_edgecolor(EDGE)
            cell.set_facecolor(PANEL if r else '#13304f')
            cell.get_text().set_color(TEXT)
            if r == len(cells):
                cell.get_text().set_fontweight('bold')
        label = {'demo': 'DEMO DATA (synthetic): not real results',
                 'sim': 'SIMULATION: simulated RoboMaster, not robot data'}.get(s.get('kind', 'demo' if s.get('demo') else ''))
        if label:
            fig.text(0.5, 0.04, label, color=RED, fontsize=16, ha='center')
    fig.canvas.draw()
    img = np.asarray(fig.canvas.buffer_rgba())[:, :, :3].copy()
    plt.close(fig)
    return img


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--trial', type=int, help='trial number (default: first trial with saved camera frames)')
    ap.add_argument('--phone', help='phone video of the robot during this trial')
    ap.add_argument('--phone-offset', type=float, default=0.0, help='phone time (s) at log t = 0')
    ap.add_argument('--fps', type=float, default=15.0)
    ap.add_argument('--stills', type=float, nargs='*', help='only write PNG stills at these times (s)')
    ap.add_argument('--table-seconds', type=float, default=5.0, help='length of the results table at the end')
    ap.add_argument('--out', default=str(ROOT / 'results' / 'video'))
    ap.add_argument('--no-3d', action='store_true', help='no 3D panel of the real EP model (2D top view only)')
    a = ap.parse_args()
    import cv2
    prm = load_params()
    folders = [f for f in trial_folders() if (f / 'log.csv').exists()]
    if not folders:
        sys.exit('No trials in data/trials: run a trial first.')
    if a.trial is None:
        def has_frames(f):
            s = json.loads((f / 'summary.json').read_text()) if (f / 'summary.json').exists() else {}
            return bool(frames_for(int(f.name[-2:]), s.get('t_start_unix', 0.0))) if s else False
        folder = next((f for f in folders if has_frames(f)), folders[0])
    else:
        folder = ROOT / 'data' / 'trials' / f'trial_{a.trial:02d}'
        if not (folder / 'log.csv').exists():
            sys.exit(f'{folder}/log.csv not found')
    n = int(folder.name[-2:])
    summ = json.loads((folder / 'summary.json').read_text()) if (folder / 'summary.json').exists() else {}
    demo = 'DEMO DATA (synthetic)' if (folder / 'DEMO').exists() else (
        'SIMULATION (not robot data)' if (folder / 'SIM').exists() else '')
    frames = frames_for(n, summ['t_start_unix']) if 't_start_unix' in summ else []
    d = replay_timed(folder, prm)
    phone = cv2.VideoCapture(a.phone) if a.phone else None

    def cam_at(t):
        if not frames:
            return None
        k = max(0, int(np.searchsorted([f[0] for f in frames], t, side='right')) - 1)
        return cv2.cvtColor(cv2.imread(str(frames[k][1])), cv2.COLOR_BGR2RGB)

    def phone_at(t):
        if phone is None:
            return None
        phone.set(cv2.CAP_PROP_POS_MSEC, 1000.0 * (t + a.phone_offset))
        ok, img = phone.read()
        return cv2.cvtColor(img, cv2.COLOR_BGR2RGB) if ok else None

    sc = None if a.no_3d else scene3d(prm)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    print(f'trial {n}: {len(d["t"])} filter steps, {len(d["cam_t"])} bearing fixes, {len(frames)} camera frames'
          + (' (DEMO)' if demo else ''))
    if a.stills is not None:
        for t in a.stills:
            p = out / f'still_trial{n:02d}_t{t:05.1f}.png'
            plt.imsave(p, render(d, t, prm, n, cam_at(t), phone_at(t), demo, sc))
            print(p)
        plt.imsave(out / 'still_table.png', render_table(prm))
        return
    path = out / f'phase4_trial_{n:02d}.mp4'
    vw = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*'mp4v'), a.fps, (W, H))
    T = float(d['t'][-1])
    times = np.arange(0.0, T + 1.0 / a.fps, 1.0 / a.fps)
    for k, t in enumerate(times):
        vw.write(cv2.cvtColor(render(d, t, prm, n, cam_at(t), phone_at(t), demo, sc), cv2.COLOR_RGB2BGR))
        if k % 50 == 0:
            print(f'  {k}/{len(times)} frames', flush=True)
    table = cv2.cvtColor(render_table(prm), cv2.COLOR_RGB2BGR)
    for _ in range(int(a.table_seconds * a.fps)):
        vw.write(table)
    vw.release()
    print(f'-> {path}  ({T:.1f} s of trial + {a.table_seconds:.0f} s table). Upload it, then put the link in '
          f'README.md and report/main.tex (\\videolink).')


if __name__ == '__main__':
    main()
