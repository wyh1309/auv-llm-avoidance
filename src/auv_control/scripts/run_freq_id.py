#!/usr/bin/env python3
"""Run one reproducible, isolated roll frequency-response experiment."""
import argparse
import csv
import math
import os
import re
import signal
import subprocess
import sys
import time
from pathlib import Path

import yaml
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

ROOT = Path(__file__).resolve().parents[3]
if not (ROOT / 'src/auv_control').is_dir():
    ROOT = Path(os.environ.get('AUV_WS_ROOT', '/home/yihan/auv_ws'))
sys.path.insert(0, str(ROOT / 'src/auv_control/scripts'))
BASELINE = ROOT / 'src/auv_control/config/controller.yaml'
COLUMNS = ['k', 't', 'desired_roll', 'roll', 'roll_rate', 'tau_x_cmd',
           'tau_x_applied', 'sat_torque', 'sat_rate', 'dt_actual']


def make_multisine(seed, period=20.0, odd_odd=False):
    from freq_id import multisine_bins, schroeder_phases
    frequencies = multisine_bins(period, count=25, odd_odd=odd_odd)
    phases = schroeder_phases(frequencies, seed, period)
    samples = np.arange(int(period * 50)) / 50.0
    wave = np.sum(np.cos(2*np.pi*frequencies[:, None]*samples + phases[:, None]), axis=0)
    crest = float(np.max(np.abs(wave)) / np.sqrt(np.mean(wave**2)))
    return frequencies.tolist(), phases.tolist(), crest


class Recorder(Node):
    def __init__(self, duration):
        super().__init__('roll_frequency_id_recorder')
        self.duration = duration
        self.rows = []
        self.flags = []
        self.start_stamp = None
        self.done = False
        self.create_subscription(Float64MultiArray, '/roll_frequency_id_state', self.on_data, 100)

    def on_data(self, msg):
        if len(msg.data) != 11:
            return
        sim_stamp, desired, roll, p, tau_cmd, tau_applied, sat_torque, sat_rate, aw_frozen, dt, t = msg.data
        if t < 0.0:
            return
        if self.start_stamp is None:
            self.start_stamp = sim_stamp - t
        frame_index = int(round(t / 0.02))
        self.rows.append([frame_index, t, desired, roll, p, tau_cmd,
                          tau_applied, sat_torque, sat_rate, dt])
        self.flags.append([frame_index, t, aw_frozen])
        if t >= self.duration:
            self.done = True


def stop_group(proc, timeout=12):
    if proc and proc.poll() is None:
        os.killpg(proc.pid, signal.SIGINT)
        try:
            proc.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGTERM)
            proc.wait(timeout=5)


def atomic_csv(path, header, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + '.tmp')
    with tmp.open('w', newline='') as stream:
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow(header)
        writer.writerows(rows)
    tmp.replace(path)


def run_one(args):
    out = args.out.resolve()
    if (out / 'response.csv').exists():
        raise FileExistsError(f'refusing to overwrite existing run: {out}')
    out.mkdir(parents=True, exist_ok=True)
    config = yaml.safe_load(BASELINE.read_text())
    params = config['depth_attitude_controller']['ros__parameters']
    params.update({
        'desired_z': -8.0,
        'desired_roll': 0.0,
        'roll_excitation_enabled': True,
        'roll_excitation_mode': args.kind,
        'roll_excitation_amplitude': math.radians(args.peak_deg),
        'roll_excitation_duration': args.signal_duration,
        'roll_excitation_fade': 2.0,
        'roll_excitation_period': args.period,
        'roll_excitation_start_delay': 5.0,
        'roll_excitation_frequencies': args.frequencies,
        'roll_excitation_phases': args.phases,
    })
    if args.roll_kp is not None:
        params['roll']['kp'] = args.roll_kp
    if args.kind == 'chirp':
        params.pop('roll_excitation_frequencies', None)
        params.pop('roll_excitation_phases', None)
    config_path = out / 'controller_freq_id.yaml'
    config_path.write_text(yaml.safe_dump(config, sort_keys=False))
    launch_log_path = out / 'launch.log'
    env = os.environ.copy()
    env['ROS_LOG_DIR'] = '/tmp/ros-log'
    Path(env['ROS_LOG_DIR']).mkdir(parents=True, exist_ok=True)
    launch_log = launch_log_path.open('w')
    proc = subprocess.Popen([
        'ros2', 'launch', 'auv_description', 'gazebo_auv_fortress.launch.py',
        'world_name:=auv_underwater', 'spawn_z:=-8.0', 'enable_controller:=true',
        'headless:=true', f'controller_config:={config_path}',
        f'actuator_delay_frames:={args.delay_frames}'], cwd=ROOT,
        stdout=launch_log, stderr=subprocess.STDOUT, start_new_session=True, env=env)
    rclpy.init()
    node = Recorder(args.total_duration)
    try:
        deadline = time.monotonic() + args.timeout
        next_log_check = time.monotonic()
        while rclpy.ok() and not node.done and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if proc.poll() is not None:
                raise RuntimeError(f'Gazebo launch exited with code {proc.returncode}; see {launch_log_path}')
            if time.monotonic() >= next_log_check:
                next_log_check = time.monotonic() + 1.0
                recent_log = launch_log_path.read_text(errors='replace')[-8192:]
                if '[depth_attitude_controller-' in recent_log and 'process has died' in recent_log:
                    raise RuntimeError(f'controller exited during run; see {launch_log_path}')
        if not node.done:
            raise RuntimeError(f'timed out after {args.timeout}s wall time with {len(node.rows)} samples')
    finally:
        stop_group(proc)
        launch_log.flush()
        launch_log.close()
        if not node.done and node.rows:
            atomic_csv(out / 'response.partial.csv', COLUMNS, node.rows)
            atomic_csv(out / 'flags.partial.csv', ['k', 't', 'integrator_aw_frozen'], node.flags)
        node.destroy_node()
        rclpy.shutdown()

    launch_text = launch_log_path.read_text(errors='replace')
    match = re.search(r'ign gazebo-1\]: process started with pid \[(\d+)\]', launch_text)
    if not match:
        raise RuntimeError(f'{out}: launch log has no Gazebo process-start PID')
    if len(node.rows) < 100:
        raise RuntimeError(f'{out}: too few samples: {len(node.rows)}')
    atomic_csv(out / 'response.csv', COLUMNS, node.rows)
    atomic_csv(out / 'flags.csv', ['k', 't', 'integrator_aw_frozen'], node.flags)
    meta = {
        'kind': args.kind, 'peak_deg': args.peak_deg, 'seed': args.seed,
        'actuator_delay_frames': args.delay_frames, 'spawn_z_m': -8.0,
        'roll_kp_override': args.roll_kp,
        'period_s': args.period, 'signal_duration_s': args.signal_duration,
        'transient_cycles': 1 if args.kind == 'multisine' else 0,
        'steady_cycles': 4 if args.kind == 'multisine' else 0,
        'tones_hz': args.frequencies, 'phases_rad': args.phases,
        'crest_factor': args.crest_factor,
        'odd_odd': args.odd_odd,
        'first_t_s': node.rows[0][1], 'last_t_s': node.rows[-1][1],
        'rows': len(node.rows), 'gazebo_pid': match.group(1),
    }
    (out / 'run.yaml').write_text(yaml.safe_dump(meta, sort_keys=False))
    dts = [row[9] for row in node.rows]
    frame_ids = np.asarray([row[0] for row in node.rows], dtype=int)
    sample_dts = np.diff([row[1] for row in node.rows])
    frame_steps = np.diff(frame_ids)
    missing_frames = int(np.sum(frame_steps > 1))
    frame_continuous = bool(len(frame_steps) > 0 and np.all(frame_steps == 1))
    sample_dt_median = float(np.median(sample_dts))
    dt_jitter = max(abs(float(x) - float(np.median(dts))) for x in dts)
    timestamp_jitter = max(abs(float(x) - sample_dt_median) for x in sample_dts)
    sat_count = sum(int(row[7] != 0.0 or row[8] != 0.0) for row in node.rows)
    aw_count = sum(int(row[2] != 0.0) for row in node.flags)
    quality = {
        'saturation_frames': sat_count, 'integrator_aw_frozen_frames': aw_count,
        'rate_saturation_frames': sum(int(row[8] != 0.0) for row in node.rows),
        'controller_dt_min_s': min(dts), 'controller_dt_max_s': max(dts),
        'controller_dt_jitter_max_s': dt_jitter,
        'sample_interval_min_s': float(np.min(sample_dts)),
        'sample_interval_max_s': float(np.max(sample_dts)),
        'sample_timestamp_jitter_max_s': timestamp_jitter,
        'sample_dt_median_s': sample_dt_median, 'missing_sample_intervals': missing_frames,
        'frame_continuous': frame_continuous,
        'valid_for_identification': not (sat_count or aw_count or not frame_continuous),
    }
    meta['quality'] = quality
    (out / 'run.yaml').write_text(yaml.safe_dump(meta, sort_keys=False))
    print(f'{out}: rows={len(node.rows)} controller_dt=[{min(dts):.6f},{max(dts):.6f}] '
          f'sample_dt={sample_dt_median:.6f}s gaps={missing_frames} saturation={sat_count} '
          f'aw_frozen={aw_count} valid={quality["valid_for_identification"]} pid={match.group(1)}')
    if not quality['valid_for_identification']:
        print('WARNING: INVALID RUN: saturation, anti-windup, or non-contiguous frame indices detected')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--kind', choices=['multisine', 'chirp'], default='chirp')
    parser.add_argument('--peak-deg', type=float, default=2.5)
    parser.add_argument('--delay-frames', type=int, choices=[0, 1, 2], default=1)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--period', type=float, default=20.0)
    parser.add_argument('--signal-duration', type=float, default=64.0)
    parser.add_argument('--total-duration', type=float, default=64.0)
    parser.add_argument('--timeout', type=float, default=900.0)
    parser.add_argument('--seed', type=int, default=20261203)
    parser.add_argument('--roll-kp', type=float, default=None,
                        help='runtime-only override for roll.kp; does not edit controller.yaml')
    parser.add_argument('--odd-odd', action='store_true',
                        help='use every fourth bin (odd-odd excitation)')
    parser.add_argument('--matrix', action='store_true',
                        help='run both methods, amplitudes and delay settings serially')
    parser.add_argument('--frequencies', type=float, nargs='*', default=[])
    parser.add_argument('--phases', type=float, nargs='*', default=[])
    args = parser.parse_args()
    args.crest_factor = None
    if args.kind == 'multisine' and not args.frequencies:
        args.frequencies, args.phases, args.crest_factor = make_multisine(args.seed, args.period, args.odd_odd)
    elif args.kind == 'multisine':
        wave_t = np.arange(int(args.period * 50)) / 50.0
        wave = np.sum(np.cos(2*np.pi*np.array(args.frequencies)[:, None]*wave_t +
                             np.array(args.phases)[:, None]), axis=0)
        args.crest_factor = float(np.max(np.abs(wave))/np.sqrt(np.mean(wave**2)))
    if args.matrix:
        base = args.out
        for kind, duration, total in [('multisine', 100.0, 100.0), ('chirp', 64.0, 64.0)]:
            for peak in (3.5, 7.0):
                for delay in (1, 0):
                    child = argparse.Namespace(**vars(args))
                    child.kind, child.signal_duration, child.total_duration = kind, duration, total
                    child.peak_deg, child.delay_frames = peak, delay
                    child.out = base / f'{kind}_{peak:g}deg_delay{delay}'
                    if kind == 'chirp':
                        child.frequencies, child.phases, child.crest_factor = [], [], None
                    else:
                        child.frequencies, child.phases, child.crest_factor = make_multisine(
                            child.seed, child.period, child.odd_odd)
                    if (child.out / 'response.csv').is_file() and (child.out / 'run.yaml').is_file():
                        print(f'SKIP completed run: {child.out}', flush=True)
                        continue
                    run_one(child)
        return
    if len(args.frequencies) != len(args.phases):
        parser.error('--frequencies and --phases must have equal lengths')
    run_one(args)


if __name__ == '__main__':
    main()
