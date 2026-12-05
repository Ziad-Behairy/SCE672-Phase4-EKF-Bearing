#!/usr/bin/env python3
"""Write measured values into config/params.yaml (the single source) and print the diff. Comments are kept.

    python3 scripts/apply_calibration.py                         # sigma_bearing + Q from data/calibration/calibration.json
    python3 scripts/apply_calibration.py --tag 2.003 0.448 --cam-offset 0.118 --front-offset 0.158 --rear-offset 0.162
    python3 scripts/apply_calibration.py --alpha 640.2          # only if scripts/check_alpha.py says the course value is off
    python3 scripts/apply_calibration.py --dry-run               # show the diff, change nothing
    python3 scripts/apply_calibration.py --no-calibration --dry-run --tag 2.10 0.40   # try a tag layout

Without options it applies what the calibration scripts measured:
    noise.sigma_bearing   <- calib_bearing.py      noise.sigma_ds_per_m, noise.sigma_dth_per_m <- calib_odom.py
Tape values (tag, offsets) and alpha are applied only when given. Every applied value is also recorded in
calibration.json ("applied"), so the report can tell measured values from planned ones.
Afterwards it checks the layout: the tag must stay inside the camera's field of view for the whole drive.
"""
import argparse
import difflib
import math
import re
import time

import yaml

from p4common import PARAMS_FILE, load_params, next_step, now_str, read_calibration, update_calibration

TAG_HALF_WIDTH = 0.0775          # m, half of the 155 mm black square (only for the field-of-view check)


def set_value(lines, section, key, value):
    """Replace `key: value` (top level if section is None, else inside `section:`), keeping the comment."""
    in_sec = section is None
    pat = re.compile(rf'^(\s*{re.escape(key)}:\s*)([^#\n]*?)(\s*)(#.*)?$')
    for i, line in enumerate(lines):
        if section is not None:
            if re.match(rf'^{re.escape(section)}:\s*(#.*)?$', line):
                in_sec = True
                continue
            if in_sec and line and not line[0].isspace() and not line.startswith('#'):
                in_sec = False
        if not in_sec or (section is None and line[:1].isspace()):
            continue
        m = pat.match(line)
        if m:
            old_val, gap, comment = m.group(2), m.group(3), m.group(4) or ''
            new_val = value.ljust(len(old_val))
            if comment:
                comment = comment.replace('MEASURE', f'measured {time.strftime("%Y-%m-%d")}', 1)
            lines[i] = (m.group(1) + new_val + (gap or ' ') + comment).rstrip()
            return True
    raise KeyError(f'{section + "." if section else ""}{key} not found in params.yaml')


def fmt(v):
    return f'{v:.6g}'


def layout_check(prm):
    """Bearing to the tag at the start and the end of the drive, against the camera half field of view."""
    tx, ty = prm['tag']
    c, L = prm['robot']['cam_offset'], prm['path_length']
    alpha, width = prm['camera']['alpha'], prm['camera'].get('width', 1280)
    half_fov = math.degrees(math.atan((width / 2) / alpha))
    ok = True
    print(f'\nLayout check (alpha {alpha:.0f} px -> half field of view {half_fov:.1f} deg):')
    for name, x in (('start', 0.0), ('end', L)):
        dx, dy = tx - (x + c), ty
        b = math.degrees(math.atan2(dy, dx))
        edge = b + math.degrees(math.atan2(TAG_HALF_WIDTH, math.hypot(dx, dy)))
        flag = 'OK' if abs(edge) < half_fov - 1.0 else 'TOO CLOSE TO THE IMAGE EDGE'
        ok &= flag == 'OK'
        print(f'  {name:5s}: camera {math.hypot(dx, dy):.2f} m from the tag, bearing {b:+.1f} deg, '
              f'outer tag edge {edge:+.1f} deg  {flag}')
    if not ok:
        print('  -> move the tag further ahead (larger x) or closer to the path (smaller y), tape it, and apply '
              'it with --tag X Y. The filter keeps predicting without fixes, but the end of the drive is where the '
              'bearing changes fastest.')
    return ok


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--tag', type=float, nargs=2, metavar=('X', 'Y'), help='taped tag centre in the trial frame (m)')
    ap.add_argument('--cam-offset', type=float, help='robot centre -> camera lens along x (m)')
    ap.add_argument('--front-offset', type=float, help='robot centre -> chassis front edge (m)')
    ap.add_argument('--rear-offset', type=float, help='robot centre -> chassis rear edge (m)')
    ap.add_argument('--alpha', type=float, help='camera alpha (px), only if check_alpha.py rejects the course value')
    ap.add_argument('--no-calibration', action='store_true', help='do not apply the sigmas from calibration.json')
    ap.add_argument('--dry-run', action='store_true')
    a = ap.parse_args()

    text = PARAMS_FILE.read_text()
    lines = text.splitlines()
    cal = read_calibration()
    applied = {}

    def put(section, key, value, label):
        set_value(lines, section, key, value)
        applied[label] = value

    if not a.no_calibration:
        if 'bearing' in cal:
            put('noise', 'sigma_bearing', fmt(cal['bearing']['sigma_bearing']), 'noise.sigma_bearing')
        else:
            print('calibration.json has no "bearing" entry yet (scripts/calib_bearing.py): sigma_bearing unchanged')
        if 'odom' in cal:
            put('noise', 'sigma_ds_per_m', fmt(cal['odom']['sigma_ds_per_m']), 'noise.sigma_ds_per_m')
            put('noise', 'sigma_dth_per_m', fmt(cal['odom']['sigma_dth_per_m']), 'noise.sigma_dth_per_m')
        else:
            print('calibration.json has no "odom" entry yet (scripts/calib_odom.py): Q unchanged')
    if a.tag:
        put(None, 'tag', f'[{a.tag[0]:.3f}, {a.tag[1]:.3f}]', 'tag')
    if a.cam_offset is not None:
        put('robot', 'cam_offset', f'{a.cam_offset:.3f}', 'robot.cam_offset')
    if a.front_offset is not None:
        put('robot', 'front_offset', f'{a.front_offset:.3f}', 'robot.front_offset')
    if a.rear_offset is not None:
        put('robot', 'rear_offset', f'{a.rear_offset:.3f}', 'robot.rear_offset')
    if a.alpha is not None:
        put('camera', 'alpha', f'{a.alpha:.1f}', 'camera.alpha')

    new = '\n'.join(lines) + '\n'
    diff = list(difflib.unified_diff(text.splitlines(), new.splitlines(), 'params.yaml (before)',
                                     'params.yaml (after)', lineterm='', n=0))
    print('\n'.join(diff) if diff else 'params.yaml: no change')
    if a.dry_run:
        layout_check(yaml.safe_load(new))
        print('\n(dry run: nothing written)')
        return
    if diff:
        PARAMS_FILE.write_text(new)
        prev = cal.get('applied', {})
        prev.update({k: dict(value=v, time=now_str()) for k, v in applied.items()})
        update_calibration('applied', prev)
        print(f'\nWritten: {PARAMS_FILE}')
    layout_check(load_params())
    nxt = []
    if 'tag' not in cal.get('applied', {}) and not a.tag:
        nxt.append('python3 scripts/apply_calibration.py --no-calibration --tag X Y --cam-offset C '
                   '--front-offset F --rear-offset R      # the tape values (RUN_ON_ROBOT step 7)')
    nxt.append('git add config/params.yaml data/calibration && git commit -m "Phase 4 calibration" && git push')
    nxt.append('ros2 launch rm_bearing_ekf bearing_ekf.launch.py trial:=1')
    next_step(*nxt)


if __name__ == '__main__':
    main()
