#!/usr/bin/env python3
"""A whole simulated run day, following docs/RUN_ON_ROBOT.md with the simulated robot (sim/robomaster_sim.py)
in place of the real one. Every other piece is the real one: tag_detector, drive_node, the launch file and all scripts.

    sim/run_sim.sh                     # wrapper: copies the repo to a scratch folder, runs this, collects the output

Steps (in the scratch copy, so config/params.yaml and data/ of the repo are never touched):
  4  tape the layout (true layout + tape error)  -> apply_calibration.py --tag --cam-offset --front/rear-offset
  3  alpha check: tag 1.00 m ahead, 0.40 m left of the lens -> check_alpha.py
  5  bearing noise, robot parked on the marks              -> calib_bearing.py --frames 300
  6  three odometry drives, tape after each               -> launch calib:=true, calib_odom.py --tape --lateral
  7  apply the calibration                                -> apply_calibration.py
  9  trials 1..N: launch trial:=N, tape X_front/Y_front/Y_rear -> add_measurement.py --front-rear
 10  run_all.sh: table, figures, report, Overleaf zip, video
Each trial folder gets a SIM marker, so these results can never be mixed with real ones.
"""
import argparse
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent


def log(msg):
    print(f'\n=== {msg}', flush=True)


class Day:
    def __init__(self, work, n_trials, seed):
        self.work = work
        self.n = n_trials
        self.world = yaml.safe_load((HERE / 'world.yaml').read_text())
        self.rng = np.random.default_rng(seed)
        self.env = dict(os.environ, PHASE4_ROOT=str(work), PYTHONUNBUFFERED='1')
        self.truth = dict(world=self.world, drives={}, trials={})

    def run(self, cmd, timeout=180, check=True):
        print('$ ' + ' '.join(cmd), flush=True)
        r = subprocess.run(cmd, cwd=self.work, env=self.env, timeout=timeout)
        if check and r.returncode != 0:
            raise SystemExit(f'failed ({r.returncode}): {" ".join(cmd)}')
        return r.returncode

    def start(self, cmd):
        print('$ ' + ' '.join(cmd) + ' &', flush=True)
        return subprocess.Popen(cmd, cwd=self.work, env=self.env)

    @staticmethod
    def stop(p, timeout=15):
        if p.poll() is None:
            p.send_signal(signal.SIGINT)
            try:
                p.wait(timeout)
            except subprocess.TimeoutExpired:
                p.kill()

    def sim(self, seed, truth_file, extra=()):
        p = self.start([sys.executable, str(HERE / 'robomaster_sim.py'), '--seed', str(seed), '--truth-out',
                        str(truth_file), *extra])
        time.sleep(3)
        return p

    def detector(self):
        return self.start(['ros2', 'run', 'rm_bearing_ekf', 'tag_detector', '--ros-args', '-p',
                           f'repo_root:={self.work}'])

    def tape(self, v):
        return float(v + self.rng.normal(0, self.world['tape']['reading_sigma']))

    # -------------------------------------------------------------- the day
    def layout(self):
        log('step 4: tape the layout (true values + tape error)')
        s = self.world['tape']['layout_sigma']
        lay, rob = self.world['layout'], self.world['robot']
        taped = dict(tag=[lay['tag'][0] + self.rng.normal(0, s), lay['tag'][1] + self.rng.normal(0, s)],
                     cam_offset=rob['cam_offset'] + self.rng.normal(0, s / 2),
                     front_offset=rob['front_offset'] + self.rng.normal(0, s / 2),
                     rear_offset=rob['rear_offset'] + self.rng.normal(0, s / 2))
        self.truth['layout_taped'] = taped
        self.run([sys.executable, 'scripts/apply_calibration.py', '--no-calibration', '--tag', f'{taped["tag"][0]:.3f}',
                  f'{taped["tag"][1]:.3f}', '--cam-offset', f'{taped["cam_offset"]:.3f}', '--front-offset',
                  f'{taped["front_offset"]:.3f}', '--rear-offset', f'{taped["rear_offset"]:.3f}'])
        self.taped = taped

    def alpha_check(self):
        log('step 3: alpha check, tag 1.00 m ahead and 0.40 m left of the lens')
        sim = self.sim(1, self.work / 'sim_alpha_truth.json', ['--tag-rel-lens', '1.00', '0.40'])
        det = self.detector()
        try:
            time.sleep(3)
            self.run([sys.executable, 'scripts/check_alpha.py', '--forward', '1.00', '--left', '0.40', '--frames', '100'])
        finally:
            self.stop(det)
            self.stop(sim)

    def bearing_noise(self):
        log('step 5: bearing noise, robot parked on the marks')
        sim = self.sim(2, self.work / 'sim_parked_truth.json')
        det = self.detector()
        try:
            time.sleep(3)
            self.run([sys.executable, 'scripts/calib_bearing.py', '--frames', '300'])
        finally:
            self.stop(det)
            self.stop(sim)

    def odometry_drives(self):
        log('step 6: three odometry calibration drives')
        f = self.taped['front_offset']
        for k in (1, 2, 3):
            tf = self.work / f'sim_drive_{k}_truth.json'
            sim = self.sim(200 + k, tf)
            try:
                self.run(['ros2', 'launch', 'rm_bearing_ekf', 'bearing_ekf.launch.py', f'trial:={k}', 'calib:=true',
                          f'repo_root:={self.work}'], timeout=120)
            finally:
                self.stop(sim)
            t = json.loads(tf.read_text())
            self.truth['drives'][k] = t
            x, y, th = t['final']['x'], t['final']['y'], t['final']['theta']
            dist = self.tape(x + f * math.cos(th) - f)                  # start mark S -> front centre, along the line
            lat = self.tape(y)
            self.run([sys.executable, 'scripts/calib_odom.py', '--drive', str(k), '--no-launch', '--tape',
                      f'{dist:.4f}', '--lateral', f'{lat:.4f}'])

    def apply(self):
        log('step 7: apply the calibration')
        self.run([sys.executable, 'scripts/apply_calibration.py'])

    def trials(self):
        f, r = self.taped['front_offset'], self.taped['rear_offset']
        for n in range(1, self.n + 1):
            for attempt in range(3):
                log(f'step 9: trial {n} (attempt {attempt + 1})')
                tf = self.work / f'sim_trial_{n:02d}_truth.json'
                sim = self.sim(100 + 10 * n + attempt, tf)
                frames = ['save_frames:=true'] if n <= 2 else []
                try:
                    self.run(['ros2', 'launch', 'rm_bearing_ekf', 'bearing_ekf.launch.py', f'trial:={n}',
                              f'repo_root:={self.work}', *frames], timeout=120, check=False)
                finally:
                    self.stop(sim)
                folder = self.work / 'data' / 'trials' / f'trial_{n:02d}'
                summ = folder / 'summary.json'
                if summ.exists() and json.loads(summ.read_text()).get('valid'):
                    break
                print(f'trial {n} not valid: running it again with the same N (as on the run day)')
            else:
                raise SystemExit(f'trial {n} failed three times')
            t = json.loads(tf.read_text())
            self.truth['trials'][n] = t
            x, y, th = t['final']['x'], t['final']['y'], t['final']['theta']
            # what the tape reads: front centre along the line from S, side offsets of front and rear centres
            fx = self.tape(x + f * math.cos(th) - f)
            fy = self.tape(y + f * math.sin(th))
            ry = self.tape(y - r * math.sin(th))
            self.run([sys.executable, 'scripts/add_measurement.py', str(n), '--front-rear', f'{fx:.4f}', f'{fy:.4f}',
                      f'{ry:.4f}', '--note', 'SIMULATION: tape readings = simulated truth + 2 mm noise'])
            (folder / 'SIM').write_text('simulated trial (sim/robomaster_sim.py), not robot data\n')

    def finish(self):
        log('step 10: run_all.sh')
        self.run(['bash', 'run_all.sh'], timeout=900)
        (self.work / 'sim_truth.json').write_text(json.dumps(self.truth, indent=2))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--work', required=True, help='scratch copy of the repo (made by sim/run_sim.sh)')
    ap.add_argument('--trials', type=int, default=10)
    ap.add_argument('--seed', type=int, default=4)
    a = ap.parse_args()
    d = Day(Path(a.work).resolve(), a.trials, a.seed)
    d.layout()
    d.alpha_check()
    d.bearing_noise()
    d.odometry_drives()
    d.apply()
    d.trials()
    d.finish()
    shutil.copy2(HERE / 'world.yaml', d.work / 'sim_world.yaml')
    print('\nsimulated run day complete', flush=True)


if __name__ == '__main__':
    main()
