#!/usr/bin/env python3
"""The Phase 4 demo video in chapters, in the style of the Phase 3 video (dark cards + live dashboards).

    env -u PYTHONPATH ~/phase3_video_venv/bin/python video_tools/build_video.py \
        --real results/video/phase4_trial_99.mp4 --sim sim/output/results/video/phase4_trial_01.mp4

Chapters: 1 title · 2 the task · 3 the method · 4 the setup · 5 LIVE real run (dashboard with the phone footage)
· 6 the same run in simulation (real EP model) · 7 results of the 8 trials · 8 what the robot taught us · 9 end.
Every number is read from results/summary.json, results/analysis_extra.json and sim/output/results/summary.json.
Output: results/video/phase4_demo.mp4 (1280x720, H.264, 30 fps).
"""
import argparse
import json
import subprocess
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt                       # noqa: E402
import numpy as np                                    # noqa: E402
from matplotlib.patches import FancyBboxPatch         # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'results' / 'video'
FPS = 30
W, H, DPI = 1280, 720, 100
BG, PANEL, EDGE, TEXT, MUTED = '#070b12', '#0e1520', '#1c2735', '#eef3f8', '#8c99aa'
BLUE, GREEN, ORANGE, RED, PURPLE = '#4da3ff', '#3ddc97', '#ffb547', '#ff5d6c', '#b48cff'
REPO = 'github.com/Ziad-Behairy/SCE672-Phase4-EKF-Bearing'


def ease(x):
    x = min(max(x, 0.0), 1.0)
    return x * x * (3 - 2 * x)


def fig_new():
    fig = plt.figure(figsize=(W / DPI, H / DPI), dpi=DPI)
    fig.patch.set_facecolor(BG)
    return fig


def fig_img(fig):
    fig.canvas.draw()
    img = np.asarray(fig.canvas.buffer_rgba())[:, :, :3].copy()
    plt.close(fig)
    return img


def chapter(fig, idx, title, a=1.0):
    fig.text(0.04, 0.92, f'{idx:02d}', color=BLUE, fontsize=15, fontweight='bold', alpha=a, family='monospace')
    fig.text(0.085, 0.92, title, color=TEXT, fontsize=24, fontweight='bold', alpha=a)
    fig.add_artist(plt.Line2D([0.04, 0.96], [0.895, 0.895], color=EDGE, lw=1.5, alpha=a))
    fig.text(0.96, 0.03, 'SCE-672 Phase 4 · RoboMaster EP · EKF with a camera bearing', color=MUTED, fontsize=9,
             ha='right', alpha=a)


def card(fig, x, y, w, h, color, a=1.0):
    fig.add_artist(FancyBboxPatch((x, y), w, h, boxstyle='round,pad=0.006,rounding_size=0.012',
                                  transform=fig.transFigure, fc=PANEL, ec=color, lw=1.8, alpha=a))


def load():
    s = json.loads((ROOT / 'results' / 'summary.json').read_text())
    x = json.loads((ROOT / 'results' / 'analysis_extra.json').read_text())
    simp = ROOT / 'sim' / 'output' / 'results' / 'summary.json'
    sim = json.loads(simp.read_text()) if simp.exists() else None
    return s, x, sim


# ---------------------------------------------------------------- chapters (each: f(t, T) -> image)
def s_title(t, T, D):
    fig = fig_new()
    a = ease(t / 0.8)
    fig.text(0.5, 0.66, 'Kalman Filter for Robot Localization', color=TEXT, fontsize=34, fontweight='bold',
             ha='center', alpha=a)
    fig.text(0.5, 0.57, 'odometry predicts · a camera bearing to one tag corrects', color=BLUE, fontsize=19,
             ha='center', alpha=a)
    fig.text(0.5, 0.43, 'DJI RoboMaster EP Core · ROS 2 Jazzy · 3-state EKF (x, y, θ)', color=MUTED, fontsize=14,
             ha='center', alpha=ease((t - 0.5) / 0.8))
    fig.text(0.5, 0.25, 'Ziad Aboelkhir  ·  SCE-672 Advanced Robotics  ·  KFUPM', color=TEXT, fontsize=15,
             ha='center', alpha=ease((t - 0.9) / 0.8))
    fig.text(0.5, 0.20, 'Project Phase 4', color=MUTED, fontsize=12, ha='center', alpha=ease((t - 0.9) / 0.8))
    return fig_img(fig)


def s_task(t, T, D):
    fig = fig_new()
    chapter(fig, 1, 'The task')
    items = [('Drive 1.20 m straight past a fixed tag beside the path', TEXT),
             ('Estimate the pose with an EKF: predict with odometry, correct with the bearing to the tag', TEXT),
             ('Own Kalman gain (13A.4), covariance correction (I − KH)P (13A.5), propagation FPFᵀ + GQGᵀ (13B.3)', TEXT),
             ('Repeat 8–10 times; compare odometry alone and EKF with an independent tape measurement', TEXT),
             ('Report errors, 1σ from P, consistency; optional: no covariance propagation', MUTED)]
    for i, (txt, c) in enumerate(items):
        a = ease((t - 0.3 - 0.55 * i) / 0.5)
        fig.text(0.08, 0.76 - 0.12 * i, '▸', color=BLUE, fontsize=20, alpha=a)
        fig.text(0.11, 0.76 - 0.12 * i, txt, color=c, fontsize=16, alpha=a, va='baseline')
    return fig_img(fig)


def s_method(t, T, D):
    fig = fig_new()
    chapter(fig, 2, 'The method')
    boxes = [(0.05, 0.50, '/odom pose', 'increments Δs, Δθ', GREEN),
             (0.29, 0.50, 'PREDICT', 'x̂⁻ = f(x̂, u)\nP⁻ = FPFᵀ + GQGᵀ', GREEN),
             (0.53, 0.50, 'CORRECT', 'K = P⁻Hᵀ / (HP⁻Hᵀ + R)\nx̂ = x̂⁻ + K(β − h(x̂⁻))\nP = (I − KH)P⁻', ORANGE),
             (0.77, 0.50, 'ESTIMATE', 'pose (x, y, θ)\nand its covariance P', BLUE)]
    for i, (x, y, head, body, c) in enumerate(boxes):
        a = ease((t - 0.3 - 0.6 * i) / 0.5)
        card(fig, x, y - 0.16, 0.2, 0.3, c, a)
        fig.text(x + 0.1, y + 0.1, head, color=c, fontsize=16, fontweight='bold', ha='center', alpha=a)
        fig.text(x + 0.1, y - 0.03, body, color=TEXT, fontsize=12, ha='center', va='center', alpha=a,
                 family='DejaVu Sans')
        if i < 3:
            fig.text(x + 0.215, y, '→', color=MUTED, fontsize=26, alpha=a, va='center')
    a = ease((t - 2.8) / 0.6)
    card(fig, 0.27, 0.10, 0.50, 0.17, ORANGE, a)
    fig.text(0.52, 0.215, 'camera 1280×720 · tag column u', color=ORANGE, fontsize=13, ha='center', alpha=a)
    fig.text(0.52, 0.145, 'β = atan((u₀ − u) / α)     α = 633.6 px,  u₀ = 632.5 px (measured)', color=TEXT,
             fontsize=13, ha='center', alpha=a)
    fig.text(0.05, 0.17, 'The tag never steers:\nthe heading is held on\nthe odometry yaw, so the\ncamera stays an '
             'independent sensor.', color=MUTED, fontsize=11, alpha=ease((t - 3.4) / 0.6), va='center')
    return fig_img(fig)


def s_setup(t, T, D):
    fig = fig_new()
    chapter(fig, 3, 'The setup')
    ax = fig.add_axes([0.05, 0.14, 0.58, 0.68])
    ax.set_facecolor(BG)
    for s in ax.spines.values():
        s.set_visible(False)
    ax.set_xticks([]), ax.set_yticks([])
    ax.set_xlim(-0.35, 2.3), ax.set_ylim(-0.4, 0.75), ax.set_aspect('equal')
    a = ease(t / 0.6)
    ax.plot([-0.2, 2.2], [0, 0], color='#e0a000', lw=6, alpha=0.8 * a, solid_capstyle='butt')
    k = ease((t - 0.6) / 2.0)
    x = 1.2 * k
    ax.add_patch(plt.Rectangle((x - 0.16, -0.12), 0.32, 0.24, fc='#2a3646', ec=TEXT, lw=1.5, alpha=a))
    ax.plot([x - 0.007, 2.01], [0, 0.44], color=ORANGE, lw=2, alpha=a)
    ax.plot(2.01, 0.44, 's', ms=14, color=TEXT, alpha=a)
    ax.text(2.01, 0.55, 'tag ID 3\n(2.01, 0.44) m', color=TEXT, fontsize=11, ha='center', alpha=a)
    ax.text(0.0, -0.3, 'start S', color=MUTED, fontsize=11, ha='center', alpha=a)
    ax.text(1.2, -0.3, 'stop 1.20 m', color=MUTED, fontsize=11, ha='center', alpha=a)
    facts = [('path', '1.20 m straight, ≤ 0.15 m/s'), ('tag', '1.85 m from S, 0.44 m left (tape)'),
             ('camera', 'α = 633.6 px (course 905 rejected)'), ('', 'u₀ = 632.5 px, lens above the centre'),
             ('R', 'σβ = 0.09° from 300 parked frames'), ('Q', 'from the Phase 3 odometry error'),
             ('truth', 'tape after every trial, 8 trials')]
    for i, (h, v) in enumerate(facts):
        aa = ease((t - 0.8 - 0.3 * i) / 0.4)
        fig.text(0.66, 0.76 - 0.085 * i, h, color=BLUE, fontsize=13, fontweight='bold', alpha=aa)
        fig.text(0.74, 0.76 - 0.085 * i, v, color=TEXT, fontsize=13, alpha=aa)
    return fig_img(fig)


def s_intro(idx, title, lines, color):
    def f(t, T, D):
        fig = fig_new()
        chapter(fig, idx, title)
        for i, ln in enumerate(lines):
            fig.text(0.5, 0.58 - 0.09 * i, ln, color=TEXT if i else color, fontsize=20 if i == 0 else 16,
                     fontweight='bold' if i == 0 else 'normal', ha='center', alpha=ease((t - 0.2 - 0.4 * i) / 0.5))
        return fig_img(fig)
    return f


def s_results(t, T, D):
    s, x, sim = D
    fig = fig_new()
    chapter(fig, 6, 'Results: 8 trials on the real robot')
    img = plt.imread(str(ROOT / 'results' / 'fig_errors.png'))
    ax = fig.add_axes([0.03, 0.12, 0.6, 0.72])
    ax.imshow(img), ax.axis('off')
    ax.set_alpha(ease(t / 0.6))
    stats = [(f'{100 * s["mean_err_odo"]:.2f} cm', 'mean error, odometry only', ORANGE),
             (f'{100 * s["mean_err_ekf"]:.2f} cm', 'mean error, EKF', BLUE),
             (f'{s["within_1sig_x"]} / {s["within_1sig_y"]} of 8', '|e| ≤ 1σ in x / y', PURPLE),
             (f'+{x["mean_ex_ekf_cm"]:.2f} cm', 'EKF along-track bias (all 8 > 0)', RED)]
    for i, (v, lab, c) in enumerate(stats):
        a = ease((t - 0.6 - 0.5 * i) / 0.5)
        card(fig, 0.66, 0.70 - 0.17 * i, 0.3, 0.14, c, a)
        fig.text(0.81, 0.78 - 0.17 * i, v, color=c, fontsize=22, fontweight='bold', ha='center', alpha=a)
        fig.text(0.81, 0.725 - 0.17 * i, lab, color=MUTED, fontsize=11, ha='center', alpha=a)
    if sim:
        fig.text(0.33, 0.07, f'simulation, same code and robot model: odometry {100 * sim["mean_err_odo"]:.2f} cm, '
                 f'EKF {100 * sim["mean_err_ekf"]:.2f} cm: the same pattern', color=MUTED, fontsize=11,
                 ha='center', alpha=ease((t - 2.8) / 0.6))
    return fig_img(fig)


def s_lessons(t, T, D):
    fig = fig_new()
    chapter(fig, 7, 'What the robot taught us')
    items = [(GREEN, 'Driver froze on every cmd_vel', 'commands capped at 3.3 Hz (stop at once)'),
             (GREEN, 'Robot drove blind during a freeze', 'watchdog: hold still while /odom is stale'),
             (GREEN, 'Burst after a freeze dropped as glitches', 'guard tests jumps, not speed: no lost distance'),
             (GREEN, 'Chassis gyro heading hold turned the robot', 'wheel-speed mode, heading held on odometry'),
             (ORANGE, 'Odometry was already ~1 cm good', 'little drift left for the camera to remove'),
             (RED, 'Bearing bias while driving', 'latency + blur (simulation), R calibrated at rest')]
    for i, (c, a1, a2) in enumerate(items):
        a = ease((t - 0.3 - 0.5 * i) / 0.5)
        fig.text(0.06, 0.78 - 0.11 * i, '●', color=c, fontsize=16, alpha=a)
        fig.text(0.09, 0.78 - 0.11 * i, a1, color=TEXT, fontsize=15, fontweight='bold', alpha=a)
        fig.text(0.55, 0.78 - 0.11 * i, a2, color=MUTED, fontsize=14, alpha=a)
    return fig_img(fig)


def s_end(t, T, D):
    fig = fig_new()
    a = ease(t / 0.8)
    fig.text(0.5, 0.62, 'Code, data, report', color=TEXT, fontsize=28, fontweight='bold', ha='center', alpha=a)
    fig.text(0.5, 0.52, REPO, color=BLUE, fontsize=18, ha='center', alpha=a, family='monospace')
    fig.text(0.5, 0.36, 'Ziad Aboelkhir · SCE-672 Advanced Robotics · Prof. Aamer Iqbal Bhatti · KFUPM', color=MUTED,
             fontsize=13, ha='center', alpha=ease((t - 0.5) / 0.8))
    return fig_img(fig)


# ---------------------------------------------------------------- assembly
def render(fn, seconds, D, path):
    import imageio_ffmpeg
    n = int(seconds * FPS)
    w = imageio_ffmpeg.write_frames(str(path), (W, H), fps=FPS, codec='libx264', quality=8,
                                    output_params=['-pix_fmt', 'yuv420p'])
    w.send(None)
    for k in range(n):
        t = k / FPS
        img = fn(t, seconds, D)
        fade = min(1.0, t / 0.25, (seconds - t) / 0.25)
        w.send(np.ascontiguousarray((img * max(fade, 0.0)).astype(np.uint8)))
    w.close()
    print(f'  {path.name}: {seconds:.1f} s')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--real', required=True, help='dashboard video of the filmed real run (make_video.py)')
    ap.add_argument('--sim', help='dashboard video of a simulated run (make_video.py in the sim copy)')
    a = ap.parse_args()
    import imageio_ffmpeg
    ff = imageio_ffmpeg.get_ffmpeg_exe()
    D = load()
    parts = OUT / 'parts'
    parts.mkdir(parents=True, exist_ok=True)
    plan = [('01_title', s_title, 4.5), ('02_task', s_task, 6.0), ('03_method', s_method, 7.0),
            ('04_setup', s_setup, 6.0),
            ('05_live_intro', s_intro(4, 'Live run on the real robot',
                                      ['Phone · robot camera · 3D replay · filter', 'everything below is drawn from '
                                       'what the robot logged during this run', 'the 3D robot is the real EP model, '
                                       'placed at the EKF pose'], BLUE), 3.5),
            ('07_sim_intro', s_intro(5, 'The same run in simulation',
                                     ['Same code, the measured camera and layout', 'rendered camera images, '
                                      'odometry errors, latency and blur', 'the simulator knows the true pose'],
                                     PURPLE), 3.5),
            ('08_results', s_results, 8.0), ('09_lessons', s_lessons, 8.0), ('10_end', s_end, 4.5)]
    files = {}
    for name, fn, sec in plan:
        files[name] = parts / f'{name}.mp4'
        render(fn, sec, D, files[name])
    order = ['01_title', '02_task', '03_method', '04_setup', '05_live_intro']
    clips = [files[k] for k in order] + [Path(a.real)]
    if a.sim:
        clips += [files['07_sim_intro'], Path(a.sim)]
    clips += [files['08_results'], files['09_lessons'], files['10_end']]
    inputs, filt = [], ''
    for i, c in enumerate(clips):
        inputs += ['-i', str(c)]
        filt += (f'[{i}:v]scale={W}:{H}:force_original_aspect_ratio=decrease,pad={W}:{H}:(ow-iw)/2:(oh-ih)/2:color=0x070b12,'
                 f'fps={FPS},setsar=1,format=yuv420p[v{i}];')
    filt += ''.join(f'[v{i}]' for i in range(len(clips))) + f'concat=n={len(clips)}:v=1:a=0[out]'
    out = OUT / 'phase4_demo.mp4'
    subprocess.run([ff, '-y', '-loglevel', 'error', *inputs, '-filter_complex', filt, '-map', '[out]', '-c:v', 'libx264',
                    '-crf', '20', '-preset', 'medium', '-pix_fmt', 'yuv420p', str(out)], check=True)
    print(f'-> {out}')


if __name__ == '__main__':
    sys.exit(main())
