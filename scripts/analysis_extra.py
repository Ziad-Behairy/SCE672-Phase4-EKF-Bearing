#!/usr/bin/env python3
"""Extra analysis of the real trials for the report (run after replay.py; no ROS, no robot):

    python3 scripts/analysis_extra.py

Uses only data/trials/*/{log.csv, measured.json} and config/params.yaml, the same filter as replay.py.
Writes
  results/fig_errors.png          per-trial position error, odometry only vs EKF, with the means
  results/fig_endzoom.png         end of the drive, zoomed: tape, odometry and EKF finals with the EKF 1-sigma ellipses
  results/fig_innovations.png     bearing innovation of every reading against the bearing, accepted / gated
  results/fig_r_sensitivity.png   post-hoc: mean EKF error and consistency for a range of sigma_bearing (NOT used to
                                  choose R; R stays the calibrated value, this only shows how much the result depends on it)
  results/analysis_extra.json     the numbers quoted in the report
  report/generated/extra.tex      LaTeX macros with those numbers
"""
import csv
import json
import math
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt                       # noqa: E402
import numpy as np                                    # noqa: E402
import yaml                                           # noqa: E402
from matplotlib.patches import Ellipse                # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from ekf_bearing.ekf import BearingEKF, dead_reckon   # noqa: E402

BLUE, ORANGE, INK, MUTED, GRID = '#2A78D6', '#EB6834', '#212529', '#69707A', '#E3E6EA'
plt.rcParams.update({'font.size': 10, 'axes.edgecolor': MUTED, 'axes.labelcolor': INK, 'xtick.color': MUTED,
                     'ytick.color': MUTED, 'axes.spines.top': False, 'axes.spines.right': False,
                     'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.8, 'legend.frameon': False})


def load_trials():
    out = []
    for td in sorted((ROOT / 'data' / 'trials').glob('trial_*')):
        if not (td / 'measured.json').exists():
            continue
        rows = list(csv.DictReader(open(td / 'log.csv', newline='')))
        m = json.loads((td / 'measured.json').read_text())
        out.append((int(td.name.split('_')[1]), rows, m))
    return out


def run(rows, prm, sigma_bearing=None, gate='cfg'):
    n = prm['noise']
    P0 = np.diag([prm['start']['sigma_xy'] ** 2] * 2 + [prm['start']['sigma_theta'] ** 2])
    ekf = BearingEKF([0, 0, 0], P0, prm['tag'], n['sigma_ds_per_m'], n['sigma_dth_per_m'],
                     n['sigma_bearing'] if sigma_bearing is None else sigma_bearing,
                     cam_offset=prm['robot']['cam_offset'], gate=n.get('gate') if gate == 'cfg' else gate)
    incs, inn = [], []
    for r in rows:
        if r['type'] == 'odom':
            ds, dth = float(r['ds']), float(r['dtheta'])
            incs.append((ds, dth))
            ekf.predict(ds, dth)
        elif r['type'] == 'cam':
            beta = float(r['beta'])
            rep = ekf.correct(beta)
            inn.append((beta, rep['e'], rep['accepted']))
    return ekf, dead_reckon([0, 0, 0], incs)[-1], np.array(inn, dtype=float)


def truth(m):
    for k in ('x', 'y'):
        if k not in m:
            raise KeyError(f'measured.json without {k}: {m}')
    return np.array([m['x'], m['y']])


def main():
    prm = yaml.safe_load((ROOT / 'config' / 'params.yaml').read_text())
    trials = load_trials()
    if not trials:
        raise SystemExit('no measured trials')
    res, inns = [], []
    for n, rows, m in trials:
        ekf, odo, inn = run(rows, prm)
        t = truth(m)
        res.append(dict(n=n, tape=t, odo=np.array(odo[:2]), ekf=ekf.x[:2].copy(), P=ekf.P[:2, :2].copy(),
                        n_cam=len(inn), n_acc=int(inn[:, 2].sum()) if len(inn) else 0))
        inns.append(inn)
    N = len(res)
    e_odo = np.array([r['odo'] - r['tape'] for r in res])
    e_ekf = np.array([r['ekf'] - r['tape'] for r in res])
    sig = np.array([np.sqrt(np.diag(r['P'])) for r in res])
    allinn = np.vstack([i for i in inns if len(i)])
    acc = allinn[:, 2] > 0.5

    # ---------------------------------------------------------------- fig: per-trial errors
    fig, ax = plt.subplots(figsize=(7.2, 3.2), dpi=200)
    xs = np.arange(N)
    w = 0.38
    eo, ee = np.linalg.norm(e_odo, axis=1) * 100, np.linalg.norm(e_ekf, axis=1) * 100
    ax.bar(xs - w / 2 - 0.01, eo, w, color=ORANGE, label='odometry only', zorder=3)
    ax.bar(xs + w / 2 + 0.01, ee, w, color=BLUE, label='EKF', zorder=3)
    ax.axhline(eo.mean(), color=ORANGE, lw=1.4, ls='--', zorder=2)
    ax.axhline(ee.mean(), color=BLUE, lw=1.4, ls='--', zorder=2)
    for v, txt in ((eo.mean(), 'odometry mean'), (ee.mean(), 'EKF mean')):
        ax.text(N - 0.5 + 0.08, v, f'{txt} {v:.2f}', color=INK, va='center', ha='left', fontsize=8.5)
    ax.set_xlim(-0.6, N + 1.3)
    ax.set_xticks(xs, [f'{r["n"]:02d}' for r in res])
    ax.set_xlabel('trial'), ax.set_ylabel('final position error (cm)')
    ax.legend(loc='upper left', ncol=2)
    ax.grid(axis='x', visible=False)
    fig.tight_layout(), fig.savefig(ROOT / 'results' / 'fig_errors.png'), plt.close(fig)

    # ---------------------------------------------------------------- fig: end zoom with ellipses
    fig, ax = plt.subplots(figsize=(7.2, 3.6), dpi=200)
    for i, r in enumerate(res):
        vals, vecs = np.linalg.eigh(r['P'])
        ang = math.degrees(math.atan2(vecs[1, 1], vecs[0, 1]))
        ax.add_patch(Ellipse(r['ekf'] * 100, 2 * math.sqrt(vals[1]) * 100, 2 * math.sqrt(vals[0]) * 100, angle=ang,
                             fill=False, ec=BLUE, lw=0.9, alpha=0.55, zorder=2))
        ax.plot(*zip(r['tape'] * 100, r['ekf'] * 100), color=BLUE, lw=0.8, alpha=0.5, zorder=2)
        ax.plot(*zip(r['tape'] * 100, r['odo'] * 100), color=ORANGE, lw=0.8, alpha=0.5, zorder=2)
        ax.annotate(f'{r["n"]}', r['tape'] * 100, xytext=(-9, 5), textcoords='offset points', fontsize=7.5,
                    color=MUTED)
    T, O, E = (np.array([r[k] for r in res]) * 100 for k in ('tape', 'odo', 'ekf'))
    ax.scatter(T[:, 0], T[:, 1], marker='+', s=70, color=INK, lw=1.4, label='tape (truth)', zorder=4)
    ax.scatter(O[:, 0], O[:, 1], s=26, color=ORANGE, ec='white', lw=0.8, label='odometry only', zorder=4)
    ax.scatter(E[:, 0], E[:, 1], s=26, color=BLUE, ec='white', lw=0.8, label=r'EKF (with $1\sigma$ ellipse)', zorder=4)
    ax.set_xlabel('x (cm)'), ax.set_ylabel('y (cm, + left)')
    ax.set_aspect('equal', adjustable='datalim')
    ax.legend(loc='upper center', bbox_to_anchor=(0.5, 1.16), ncol=3, fontsize=8.5)
    fig.tight_layout(), fig.savefig(ROOT / 'results' / 'fig_endzoom.png'), plt.close(fig)

    # ---------------------------------------------------------------- fig: innovations vs bearing
    fig, ax = plt.subplots(figsize=(7.2, 3.0), dpi=200)
    b, e = np.degrees(allinn[:, 0]), np.degrees(allinn[:, 1])
    ax.scatter(b[~acc], e[~acc], s=8, facecolor='none', ec=MUTED, lw=0.6, label='gated (rejected)', zorder=2)
    ax.scatter(b[acc], e[acc], s=9, color=BLUE, lw=0, label='accepted', zorder=3)
    ax.axhline(0, color=INK, lw=0.8)
    sb = math.degrees(prm['noise']['sigma_bearing'])
    ax.axhspan(-sb, sb, color=BLUE, alpha=0.08, lw=0, label=r'$\pm\sigma_\beta$ (R)')
    ax.set_xlabel(r'measured bearing $\beta$ (deg)'), ax.set_ylabel('innovation (deg)')
    ax.legend(loc='upper left', ncol=3, fontsize=8.5)
    fig.tight_layout(), fig.savefig(ROOT / 'results' / 'fig_innovations.png'), plt.close(fig)

    # ---------------------------------------------------------------- post-hoc R sensitivity
    sigmas_deg = [0.09, 0.2, 0.3, 0.5, 0.75, 1.0, 1.5, 2.0]
    sens = []
    for sd in sigmas_deg:
        errs, inx, iny = [], 0, 0
        for (n, rows, m), r in zip(trials, res):
            ekf, _, _ = run(rows, prm, sigma_bearing=math.radians(sd))
            ex, ey = ekf.x[:2] - r['tape']
            sx, sy = np.sqrt(np.diag(ekf.P[:2, :2]))
            errs.append(math.hypot(ex, ey))
            inx += abs(ex) <= sx
            iny += abs(ey) <= sy
        sens.append(dict(sigma_deg=sd, mean_err_cm=100 * float(np.mean(errs)), within_x=int(inx), within_y=int(iny)))
    fig, ax = plt.subplots(figsize=(7.2, 3.0), dpi=200)
    sx_ = [s['sigma_deg'] for s in sens]
    ax.plot(sx_, [s['mean_err_cm'] for s in sens], color=BLUE, lw=2, marker='o', ms=5, label='EKF, mean error',
            zorder=3)
    ax.axhline(eo.mean(), color=ORANGE, lw=1.6, ls='--', label='odometry only, mean error', zorder=2)
    ax.axvline(math.degrees(prm['noise']['sigma_bearing']), color=MUTED, lw=1, ls=':')
    ax.text(math.degrees(prm['noise']['sigma_bearing']), ax.get_ylim()[1], ' R used (calibrated)', color=MUTED,
            fontsize=8, va='top')
    ax.set_xscale('log')
    ax.set_xticks(sx_, [f'{v:g}' for v in sx_])
    ax.minorticks_off()
    ax.set_xlabel(r'$\sigma_\beta$ assumed in the replay (deg)'), ax.set_ylabel('mean position error (cm)')
    ax.legend(loc='upper right', fontsize=8.5)
    fig.tight_layout(), fig.savefig(ROOT / 'results' / 'fig_r_sensitivity.png'), plt.close(fig)

    # ---------------------------------------------------------------- numbers
    out = dict(
        n_trials=N,
        mean_ex_odo_cm=100 * float(e_odo[:, 0].mean()), mean_ey_odo_cm=100 * float(e_odo[:, 1].mean()),
        mean_ex_ekf_cm=100 * float(e_ekf[:, 0].mean()), mean_ey_ekf_cm=100 * float(e_ekf[:, 1].mean()),
        std_ex_odo_cm=100 * float(e_odo[:, 0].std(ddof=1)), std_ex_ekf_cm=100 * float(e_ekf[:, 0].std(ddof=1)),
        rms_ey_ekf_cm=100 * float(np.sqrt((e_ekf[:, 1] ** 2).mean())),
        rms_ey_odo_cm=100 * float(np.sqrt((e_odo[:, 1] ** 2).mean())),
        n_ex_ekf_pos=int((e_ekf[:, 0] > 0).sum()), n_ex_odo_pos=int((e_odo[:, 0] > 0).sum()),
        rms_err_odo_cm=100 * float(np.sqrt((np.linalg.norm(e_odo, axis=1) ** 2).mean())),
        n_cam=int(len(allinn)), n_acc=int(acc.sum()), frac_gated=float(1 - acc.mean()),
        mean_innov_acc_deg=float(np.degrees(allinn[acc, 1]).mean()),
        std_innov_acc_deg=float(np.degrees(allinn[acc, 1]).std()),
        std_innov_all_deg=float(np.degrees(allinn[:, 1]).std()),
        mean_innov_all_deg=float(np.degrees(allinn[:, 1]).mean()),
        sigma_bearing_deg=math.degrees(prm['noise']['sigma_bearing']),
        mean_sig_x_cm=100 * float(sig[:, 0].mean()),
        sensitivity=sens,
    )
    (ROOT / 'results' / 'analysis_extra.json').write_text(json.dumps(out, indent=1))
    best = min(sens, key=lambda s: s['mean_err_cm'])
    mac = {
        'ExMeanOdo': f"{out['mean_ex_odo_cm']:+.2f}", 'ExMeanEKF': f"{out['mean_ex_ekf_cm']:+.2f}",
        'EyMeanEKF': f"{out['mean_ey_ekf_cm']:+.2f}", 'EyRmsEKF': f"{out['rms_ey_ekf_cm']:.2f}",
        'EyRmsOdo': f"{out['rms_ey_odo_cm']:.2f}",
        'ExStdOdo': f"{out['std_ex_odo_cm']:.2f}", 'ExStdEKF': f"{out['std_ex_ekf_cm']:.2f}",
        'NExPosEKF': str(out['n_ex_ekf_pos']), 'NExPosOdo': str(out['n_ex_odo_pos']),
        'RmsErrOdo': f"{out['rms_err_odo_cm']:.2f}", 'NCam': str(out['n_cam']), 'NAcc': str(out['n_acc']),
        'PctGated': f"{100 * out['frac_gated']:.0f}", 'InnovStdAcc': f"{out['std_innov_acc_deg']:.2f}",
        'InnovStdAll': f"{out['std_innov_all_deg']:.2f}", 'InnovMeanAll': f"{out['mean_innov_all_deg']:+.2f}",
        'InnovMeanAcc': f"{out['mean_innov_acc_deg']:+.3f}",
        'InnovRatio': f"{out['std_innov_all_deg'] / out['sigma_bearing_deg']:.0f}",
        'SensBestSigma': f"{best['sigma_deg']:g}", 'SensBestErr': f"{best['mean_err_cm']:.2f}",
        'SensBestWX': str(best['within_x']), 'SensBestWY': str(best['within_y']),
        'SensUsedErr': f"{sens[0]['mean_err_cm']:.2f}",
        'SensOneDegErr': f"{[s for s in sens if s['sigma_deg'] == 1.0][0]['mean_err_cm']:.2f}",
        'SensOneDegWX': str([s for s in sens if s['sigma_deg'] == 1.0][0]['within_x']),
        'SensOneDegWY': str([s for s in sens if s['sigma_deg'] == 1.0][0]['within_y']),
    }
    tex = '% generated by scripts/analysis_extra.py: do not edit, rerun the script\n' + ''.join(
        f'\\newcommand{{\\{k}}}{{{v}}}\n' for k, v in mac.items())
    (ROOT / 'report' / 'generated' / 'extra.tex').write_text(tex)
    for k, v in mac.items():
        print(f'{k:16s} {v}')
    print('written: results/fig_errors.png, fig_endzoom.png, fig_innovations.png, fig_r_sensitivity.png, '
          'analysis_extra.json, report/generated/extra.tex')


if __name__ == '__main__':
    main()
