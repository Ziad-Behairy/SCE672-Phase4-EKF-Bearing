#!/usr/bin/env python3
"""Odometry noise Q from three straight drives with a tape (no tag needed). Driver running in terminal 1:

    python3 scripts/calib_odom.py                   # drives 1..3: launches each drive, then asks for the tape
    python3 scripts/calib_odom.py --drive 2         # redo only drive 2
    python3 scripts/calib_odom.py --drive 2 --no-launch --tape 1.213 --lateral 0.012   # type in a drive done by hand
    python3 scripts/calib_odom.py --fit             # only recompute from data/calibration/odom_drives.csv

Each drive is the same straight drive as a trial (path_length on odometry, heading held on odometry yaw):
    ros2 launch rm_bearing_ekf bearing_ekf.launch.py trial:=K calib:=true   -> data/calibration/drive_0K/
After each drive you type
    tape distance  start mark -> end, along the taped line, at the chassis front centre (m)
    lateral offset of the robot CENTRE from the line, + = left (m)  = average of the front-centre and rear-centre offsets

Raw numbers: data/calibration/odom_drives.csv (Phase 5 reuses them as step N7). Result: calibration.json "odom".

How Q is obtained (it must match the filter's per-step model, ekf_bearing/ekf.py):
    Q per odometry step = diag((k_s ds)^2, (k_th ds)^2 + floor^2)
    Over a drive this integrates to  var(along) = k_s^2 sum(ds_i^2)
                                     var(lateral) = sum((k_th^2 ds_i^2 + floor^2) R_i^2),  R_i = distance still to go
    so  k_s  = RMS(tape - odometry along)   / sqrt(sum ds_i^2)
        k_th = RMS(tape - odometry lateral) / sqrt(sum ds_i^2 R_i^2)       (floor term removed first)
    with the sums taken from the logged increments. The literal "RMS / distance" per metre would make the filter
    ~sqrt(L / ds) = 12x too confident, because per-step noise adds as a random walk. Both are saved.
By default the whole lateral RMS is put on odometry (conservative; the start-heading placement error is in it too).
--subtract-start removes the placement part (start.sigma_xy, start.sigma_theta * L) in quadrature first.
"""
import argparse
import csv
import json
import math
import subprocess
import sys

from p4common import CALIB_DIR, load_params, next_step, now_str, update_calibration

DRIVES_CSV = CALIB_DIR / 'odom_drives.csv'
COLUMNS = ['drive', 'time', 'path_length', 'odom_x', 'odom_y', 'odom_theta', 'odom_travelled', 'n_increments',
           'sum_ds2', 'sum_ds2_R2', 'sum_R2', 'tape_distance', 'tape_lateral', 'err_along', 'err_lateral',
           'stop_reason', 'valid']


def log_sums(log_csv):
    """sum ds^2, sum ds^2 R^2 and sum R^2 over the logged odometry increments (R = distance still to go)."""
    with open(log_csv, newline='') as fh:
        ds = [float(r['ds']) for r in csv.DictReader(fh) if r['type'] == 'odom']
    total = sum(ds)
    s2 = s2r2 = r2 = 0.0
    done = 0.0
    for d in ds:
        done += d
        R = max(total - done, 0.0)
        s2 += d * d
        s2r2 += d * d * R * R
        r2 += R * R
    return len(ds), s2, s2r2, r2


FLOOR = 1e-4                    # BearingEKF sigma_dth_floor (rad per odometry step)


def per_step_gains(rms_along, rms_lateral, sum_ds2, sum_ds2_R2, sum_R2, floor=FLOOR):
    """k_s, k_th such that the filter's per-step Q, integrated over the logged increments, gives the measured RMS
    at the end of the drive (along-track and lateral)."""
    k_s = rms_along / math.sqrt(sum_ds2)
    k_th = math.sqrt(max(rms_lateral ** 2 - floor ** 2 * sum_R2, 0.0) / sum_ds2_R2)
    return k_s, k_th


def read_rows():
    if not DRIVES_CSV.exists():
        return []
    with open(DRIVES_CSV, newline='') as fh:
        return list(csv.DictReader(fh))


def write_rows(rows):
    CALIB_DIR.mkdir(parents=True, exist_ok=True)
    rows = sorted(rows, key=lambda r: int(r['drive']))
    with open(DRIVES_CSV, 'w', newline='') as fh:
        w = csv.DictWriter(fh, COLUMNS)
        w.writeheader()
        w.writerows(rows)


def ask_float(prompt):
    while True:
        text = input(prompt).strip()
        try:
            return float(text)
        except ValueError:
            print('  a number in metres, e.g. 1.213 or -0.008')


def record_drive(k, prm, a):
    folder = CALIB_DIR / f'drive_{k:02d}'
    if not a.no_launch:
        input(f'\nDrive {k}: put the robot on the start marks (front centre on the mark, square to the line), '
              f'path clear. Press Enter to drive {prm["path_length"]:.2f} m (Ctrl+C to quit) ')
        cmd = ['ros2', 'launch', 'rm_bearing_ekf', 'bearing_ekf.launch.py', f'trial:={k}', 'calib:=true']
        print('  ' + ' '.join(cmd))
        try:
            subprocess.run(cmd, check=False)
        except FileNotFoundError:
            raise SystemExit('ros2 not found: source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash')
    summ_path = folder / 'summary.json'
    if not summ_path.exists():
        raise SystemExit(f'{summ_path} missing: the drive did not finish. Run it again: '
                         f'python3 scripts/calib_odom.py --drive {k}')
    s = json.loads(summ_path.read_text())
    if not s.get('valid'):
        print(f'  WARNING: drive {k} stopped early ({s.get("stop_reason")}). Redo it: '
              f'python3 scripts/calib_odom.py --drive {k}')
    ox, oy, oth = s['odom_only_final']
    print(f'  odometry says: x = {ox:.4f} m, y = {oy:+.4f} m, heading {math.degrees(oth):+.2f} deg')
    tape = a.tape if a.tape is not None else ask_float('  tape distance along the line, start mark -> end (m): ')
    lat = a.lateral if a.lateral is not None else ask_float('  lateral offset of the robot centre, + = left (m): ')
    n, s2, s2r2, r2 = log_sums(folder / 'log.csv')
    row = dict(drive=k, time=now_str(), path_length=prm['path_length'], odom_x=f'{ox:.5f}', odom_y=f'{oy:.5f}',
               odom_theta=f'{oth:.6f}', odom_travelled=f'{s["odom_travelled"]:.5f}', n_increments=n,
               sum_ds2=f'{s2:.8e}', sum_ds2_R2=f'{s2r2:.8e}', sum_R2=f'{r2:.6e}', tape_distance=tape,
               tape_lateral=lat, err_along=f'{tape - ox:.5f}', err_lateral=f'{lat - oy:.5f}',
               stop_reason=s.get('stop_reason', ''), valid=int(bool(s.get('valid'))))
    rows = [r for r in read_rows() if int(r['drive']) != k] + [row]
    write_rows(rows)
    print(f'  drive {k}: along error {100 * (tape - ox):+.2f} cm, lateral error {100 * (lat - oy):+.2f} cm '
          f'-> {DRIVES_CSV.relative_to(CALIB_DIR.parents[1])}')


def fit(prm, subtract_start=False):
    rows = [r for r in read_rows() if int(r['valid'])]
    if len(rows) < 2:
        raise SystemExit(f'Need at least 2 valid drives in {DRIVES_CSV} (have {len(rows)}).')
    f = lambda k: [float(r[k]) for r in rows]                     # noqa: E731
    ea, el = f('err_along'), f('err_lateral')
    L = sum(f('tape_distance')) / len(rows)
    rms_a = math.sqrt(sum(e * e for e in ea) / len(ea))
    rms_l = math.sqrt(sum(e * e for e in el) / len(el))
    s2 = sum(f('sum_ds2')) / len(rows)
    s2r2 = sum(f('sum_ds2_R2')) / len(rows)
    r2 = sum(f('sum_R2')) / len(rows)
    var_l = rms_l ** 2
    if subtract_start:
        st = prm['start']
        var_l -= st['sigma_xy'] ** 2 + (st['sigma_theta'] * L) ** 2
    k_s, k_th = per_step_gains(rms_a, math.sqrt(max(var_l, 0.0)), s2, s2r2, r2)
    res = dict(time=now_str(), n_drives=len(rows), mean_distance=L,
               bias_along=sum(ea) / len(ea), rms_along=rms_a, bias_lateral=sum(el) / len(el), rms_lateral=rms_l,
               mean_sum_ds2=s2, mean_sum_ds2_R2=s2r2, subtract_start=subtract_start,
               sigma_ds_per_m=k_s, sigma_dth_per_m=k_th,
               literal_along_per_m=rms_a / L, literal_lateral_per_m=rms_l / L,
               check_end_sigma_along=k_s * math.sqrt(s2),
               check_end_sigma_lateral=math.sqrt(k_th ** 2 * s2r2 + FLOOR ** 2 * r2))
    update_calibration('odom', res)
    print(f'\n{len(rows)} drives of {L:.3f} m (tape):')
    print(f'  along-track error  tape - odometry: mean {100 * res["bias_along"]:+.2f} cm, RMS {100 * rms_a:.2f} cm')
    print(f'  lateral error      tape - odometry: mean {100 * res["bias_lateral"]:+.2f} cm, RMS {100 * rms_l:.2f} cm')
    print(f'  sigma_ds_per_m  = {k_s:.4f}   (literal RMS/L = {rms_a / L:.4f}; the filter adds per-step noise, see --help)')
    print(f'  sigma_dth_per_m = {k_th:.4f}')
    print(f'  check: with these, the filter predicts 1-sigma {100 * res["check_end_sigma_along"]:.2f} cm along and '
          f'{100 * res["check_end_sigma_lateral"]:.2f} cm lateral at the end of a drive (= the measured RMS)')
    return res


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--drives', type=int, default=3, help='number of drives (default 3)')
    ap.add_argument('--drive', type=int, help='do (or redo) only this drive number')
    ap.add_argument('--no-launch', action='store_true', help='the drive was launched by hand; only ask the tape')
    ap.add_argument('--tape', type=float, help='tape distance (skips the question; with --drive)')
    ap.add_argument('--lateral', type=float, help='lateral offset of the robot centre, + = left (with --drive)')
    ap.add_argument('--fit', action='store_true', help='only recompute from odom_drives.csv')
    ap.add_argument('--subtract-start', action='store_true', help='remove the start placement error first')
    a = ap.parse_args()
    if (a.tape is not None or a.lateral is not None) and a.drive is None:
        ap.error('--tape/--lateral need --drive K')
    prm = load_params()
    if not a.fit:
        for k in ([a.drive] if a.drive else range(1, a.drives + 1)):
            record_drive(k, prm, a)
    valid = [r for r in read_rows() if int(r['valid'])]
    if len(valid) < 2:
        print(f'\n{len(valid)} valid drive(s) so far.')
        next_step(f'python3 scripts/calib_odom.py --drive {len(valid) + 1}')
        return
    fit(prm, a.subtract_start)
    next_step('python3 scripts/apply_calibration.py          # writes sigma_bearing and Q into config/params.yaml')


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        sys.exit('\nstopped')
