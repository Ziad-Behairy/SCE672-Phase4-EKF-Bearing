#!/usr/bin/env python3
"""Offline: run the EKF and odometry-only on every logged trial, build the results table, the trajectory plot
and the optional investigation (full EKF vs no covariance propagation, Kalman gain vs reading number).

Input per trial: data/trials/trial_NN/log.csv with columns
    t, type, ds, dtheta, u_px, beta
  type = 'odom' (ds, dtheta = odometry increments since the last message) or 'cam' (u_px = tag centre column,
  beta = bearing in rad, computed from u_px with alpha = 905 if empty)
and data/trials/trial_NN/measured.json: {"x": .., "y": ..}  (tape, same frame as the filter)
Parameters: config/params.yaml (tag position, start pose, Q and R numbers).

    python scripts/replay.py            # writes results/table.md, results/table.csv, results/fig_*.png
    python scripts/replay.py --demo     # makes 8 synthetic trials first, to test the pipeline without the robot

Demo trials carry a DEMO marker file. --demo refuses to run if real trials exist, and a normal run refuses to mix
demo and real trials, so synthetic numbers can never end up in the report by accident. Trials without
measured.json yet are skipped with a warning. Also writes results/summary.json (read by scripts/fill_report.py)
and results/fig_consistency.png (each coordinate error divided by its EKF 1-sigma).
"""
import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from ekf_bearing.ekf import BearingEKF, bearing_from_column, dead_reckon, expected_bearing, motion  # noqa: E402

GAIN_COMPONENT = 0     # optional investigation: plot K_x (gain from the bearing to x) against reading number


def load_params():
    return yaml.safe_load((ROOT / 'config' / 'params.yaml').read_text())


def load_log(path):
    with open(path, newline='') as fh:
        return list(csv.DictReader(fh))


def run(rows, prm, propagate_cov=True):
    n = prm['noise']
    P0 = np.diag([prm['start']['sigma_xy'] ** 2, prm['start']['sigma_xy'] ** 2, prm['start']['sigma_theta'] ** 2])
    ekf = BearingEKF([0, 0, 0], P0, prm['tag'], n['sigma_ds_per_m'], n['sigma_dth_per_m'], n['sigma_bearing'],
                     cam_offset=prm['robot']['cam_offset'], propagate_cov=propagate_cov, gate=n.get('gate'))
    path, gains, incs, nis = [ekf.x.copy()], [], [], []
    for r in rows:
        if r['type'] == 'odom':
            ds, dth = float(r['ds']), float(r['dtheta'])
            incs.append((ds, dth))
            ekf.predict(ds, dth)
            path.append(ekf.x.copy())
        elif r['type'] == 'cam':
            beta = float(r['beta']) if r.get('beta') not in (None, '') else bearing_from_column(
                float(r['u_px']), prm['camera']['alpha'], prm['camera']['u0'])
            rep = ekf.correct(beta)
            gains.append(rep['K'][GAIN_COMPONENT] if rep['accepted'] else np.nan)
            nis.append(rep['d2'])
            path.append(ekf.x.copy())
    return ekf, np.array(path), np.array(gains), dead_reckon([0, 0, 0], incs), np.array(nis)


def make_demo(prm, n_trials=8):
    real = [d for d in (ROOT / 'data' / 'trials').glob('trial_*') if not (d / 'DEMO').exists()]
    if real:
        sys.exit(f'--demo refused: real trials exist in data/trials ({", ".join(d.name for d in real)}).')
    rng = np.random.default_rng(7)
    L = prm['path_length']
    for k in range(1, n_trials + 1):
        d = ROOT / 'data' / 'trials' / f'trial_{k:02d}'
        d.mkdir(parents=True, exist_ok=True)
        (d / 'DEMO').write_text('synthetic trial from scripts/replay.py --demo: delete before real trials\n')
        true, scale, bias = np.zeros(3), 1 + rng.normal(0.03, 0.01), rng.normal(0, 0.01)
        steps = 150
        with open(d / 'log.csv', 'w', newline='') as fh:
            w = csv.writer(fh); w.writerow(['t', 'type', 'ds', 'dtheta', 'u_px', 'beta'])
            for i in range(steps):
                ds_t, dth_t = L / steps, bias / steps
                true = motion(true, ds_t, dth_t)
                w.writerow([i * 0.05, 'odom', ds_t * scale, 0.0, '', ''])
                if i % 3 == 0:
                    beta = expected_bearing(true, prm['tag'], prm['robot']['cam_offset']) + rng.normal(0, 0.004)
                    w.writerow([i * 0.05, 'cam', '', '', '', beta])
        (d / 'measured.json').write_text(json.dumps({'x': float(true[0]), 'y': float(true[1])}))


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--demo', action='store_true')
    args = ap.parse_args()
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    prm = load_params()
    if args.demo:
        make_demo(prm)
    out = ROOT / 'results'; out.mkdir(exist_ok=True)
    rows, fig, ax = [], *plt.subplots(figsize=(7, 4.5))
    trials = sorted((ROOT / 'data' / 'trials').glob('trial_*'))
    missing = [td.name for td in trials if not (td / 'measured.json').exists()]
    if missing:
        print(f'WARNING: no measured.json (tape) yet, skipped: {", ".join(missing)}')
    trials = [td for td in trials if (td / 'measured.json').exists() and (td / 'log.csv').exists()]
    if not trials:
        sys.exit('No trials with log.csv and measured.json in data/trials: nothing to replay.')
    kind_of = lambda td: 'demo' if (td / 'DEMO').exists() else ('sim' if (td / 'SIM').exists() else 'real')
    kinds = {kind_of(td) for td in trials}
    if len(kinds) > 1:
        sys.exit(f'data/trials mixes {" and ".join(sorted(kinds))} trials: keep only one kind.')
    kind = kinds.pop()
    is_demo = kind == 'demo'
    if is_demo:
        print('*** DEMO DATA (synthetic): not for the report ***')
    if kind == 'sim':
        print('*** SIMULATED TRIALS (sim/robomaster_sim.py): not robot data ***')
    for td in trials:
        meas = json.loads((td / 'measured.json').read_text())
        ekf, path, gains, odo, nis = run(load_log(td / 'log.csv'), prm)
        mx, my = meas['x'], meas['y']
        e_odo = float(np.hypot(odo[-1, 0] - mx, odo[-1, 1] - my))
        e_ekf = float(np.hypot(ekf.x[0] - mx, ekf.x[1] - my))
        sx, sy, _ = ekf.sigmas()
        rows.append(dict(trial=td.name[-2:], odo_x=odo[-1, 0], odo_y=odo[-1, 1], ekf_x=ekf.x[0], ekf_y=ekf.x[1],
                         meas_x=mx, meas_y=my, err_odo=e_odo, err_ekf=e_ekf,
                         ex=ekf.x[0] - mx, ey=ekf.x[1] - my, sig_x=sx, sig_y=sy,
                         within_1sig_x=abs(ekf.x[0] - mx) <= sx, within_1sig_y=abs(ekf.x[1] - my) <= sy,
                         mean_nis=float(np.nanmean(nis)) if len(nis) else float('nan')))
        ax.plot(odo[:, 0], odo[:, 1], color='tab:orange', alpha=.5, lw=1)
        ax.plot(path[:, 0], path[:, 1], color='tab:blue', alpha=.7, lw=1)
        ax.plot(mx, my, 'k+', ms=8)
    ax.plot(*prm['tag'], 'rs', ms=9, label='tag'); ax.plot([], [], color='tab:orange', label='odometry only')
    ax.plot([], [], color='tab:blue', label='EKF'); ax.plot([], [], 'k+', label='tape (final)')
    ax.set_xlabel('x (m)'); ax.set_ylabel('y (m)'); ax.axis('equal'); ax.grid(alpha=.3); ax.legend()
    fig.tight_layout(); fig.savefig(out / 'fig_trajectories.png', dpi=200)

    keys = list(rows[0].keys())
    with open(out / 'table.csv', 'w', newline='') as fh:
        w = csv.DictWriter(fh, keys); w.writeheader(); w.writerows(rows)
    fmt = lambda v: f'{v:.3f}' if isinstance(v, float) else str(v)
    md = ['| ' + ' | '.join(keys) + ' |', '|' + '---|' * len(keys)] + \
         ['| ' + ' | '.join(fmt(r[k]) for k in keys) + ' |' for r in rows]
    md += ['', f"Mean position error, odometry only: {np.mean([r['err_odo'] for r in rows]):.3f} m",
           f"Mean position error, EKF: {np.mean([r['err_ekf'] for r in rows]):.3f} m",
           f"Trials with |ex| <= sigma_x: {sum(r['within_1sig_x'] for r in rows)}/{len(rows)}; "
           f"|ey| <= sigma_y: {sum(r['within_1sig_y'] for r in rows)}/{len(rows)} (about 68 % expected)"]
    (out / 'table.md').write_text('\n'.join(md) + '\n')

    # optional investigation on trial 1
    first = load_log(trials[0] / 'log.csv')
    _, _, g_full, _, _ = run(first, prm, True)
    _, _, g_nop, _, _ = run(first, prm, False)
    fig, ax = plt.subplots(figsize=(7, 3.5))
    ax.plot(g_full, label='full EKF (13B.3 kept)'); ax.plot(g_nop, label='no covariance propagation')
    ax.set_xlabel('camera reading number'); ax.set_ylabel('K_x (m/rad)'); ax.grid(alpha=.3); ax.legend()
    fig.tight_layout(); fig.savefig(out / 'fig_gain_optional.png', dpi=200)

    # consistency: each coordinate error against its own 1-sigma (|e| <= sigma in about 68 % of trials if consistent)
    fig, ax = plt.subplots(figsize=(7, 3.5))
    k = np.arange(1, len(rows) + 1)
    ax.axhspan(-1, 1, color='tab:green', alpha=.12, label='within 1 sigma')
    ax.axhline(0, color='k', lw=.6)
    ax.plot(k - .08, [r['ex'] / r['sig_x'] for r in rows], 'o', color='tab:blue', label='e_x / sigma_x')
    ax.plot(k + .08, [r['ey'] / r['sig_y'] for r in rows], 's', color='tab:red', label='e_y / sigma_y')
    ax.set_xticks(k, [r['trial'] for r in rows]); ax.set_xlabel('trial'); ax.set_ylabel('error / EKF 1-sigma')
    ax.grid(alpha=.3); ax.legend(fontsize=8)
    fig.tight_layout(); fig.savefig(out / 'fig_consistency.png', dpi=200)

    def finite(g, i):
        g = g[np.isfinite(g)]
        return float(g[i]) if len(g) else None

    as_plain = lambda v: v if isinstance(v, str) else (bool(v) if isinstance(v, (bool, np.bool_)) else float(v))
    summary = dict(
        demo=is_demo, kind=kind, n_trials=len(rows), trials=[r['trial'] for r in rows],
        mean_err_odo=float(np.mean([r['err_odo'] for r in rows])),
        mean_err_ekf=float(np.mean([r['err_ekf'] for r in rows])),
        max_err_odo=float(np.max([r['err_odo'] for r in rows])),
        max_err_ekf=float(np.max([r['err_ekf'] for r in rows])),
        n_ekf_better=int(sum(r['err_ekf'] < r['err_odo'] for r in rows)),
        within_1sig_x=int(sum(r['within_1sig_x'] for r in rows)),
        within_1sig_y=int(sum(r['within_1sig_y'] for r in rows)),
        rms_ex=float(np.sqrt(np.mean([r['ex'] ** 2 for r in rows]))),
        rms_ey=float(np.sqrt(np.mean([r['ey'] ** 2 for r in rows]))),
        mean_sig_x=float(np.mean([r['sig_x'] for r in rows])), mean_sig_y=float(np.mean([r['sig_y'] for r in rows])),
        mean_nis=float(np.nanmean([r['mean_nis'] for r in rows])),
        gain_trial=trials[0].name[-2:], gain_component='K_x (m/rad)', gain_n_readings=int(len(g_full)),
        gain_full_first=finite(g_full, 0), gain_full_last=finite(g_full, -1),
        gain_nop_first=finite(g_nop, 0), gain_nop_last=finite(g_nop, -1),
        gain_full_gated=int(np.isnan(g_full).sum()), gain_nop_gated=int(np.isnan(g_nop).sum()),
        params=dict(noise=prm['noise'], start=prm['start'], tag=prm['tag'], robot=prm['robot'],
                    camera=prm['camera'], path_length=prm['path_length']),
        rows=[{key: as_plain(v) for key, v in r.items()} for r in rows])
    (out / 'summary.json').write_text(json.dumps(summary, indent=2))
    print('\n'.join(md))
    print('\nwritten: results/table.md, table.csv, summary.json, fig_trajectories.png, fig_gain_optional.png, '
          'fig_consistency.png')
    print('NEXT:\n  python3 scripts/fill_report.py      (or ./run_all.sh for report PDF + Overleaf zip + video)')


if __name__ == '__main__':
    main()
