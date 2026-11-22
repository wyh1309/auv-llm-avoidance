#!/usr/bin/env python3
"""Serially capture baseline depth, roll, pitch, and yaw step responses."""
import csv
import os
import signal
import statistics
import subprocess
import time
from pathlib import Path

import yaml
import sys

SOURCE_SCRIPTS = Path(os.environ.get('AUV_WS_ROOT', '/home/yihan/auv_ws')) / 'src' / 'auv_control' / 'scripts'
sys.path.insert(0, str(SOURCE_SCRIPTS))
from t10_criteria import calculate_metrics


ROOT = Path(__file__).resolve().parents[3]
if not (ROOT / 'src' / 'auv_control').is_dir():
    ROOT = Path(os.environ.get('AUV_WS_ROOT', '/home/yihan/auv_ws'))
OUT = ROOT / os.environ.get('T10_OUTPUT_DIR', 'logs/t10_responses_round2')
STEP_AFTER = 12.0
DURATION = 32.0
DEEP_CONFIG = OUT / 'controller_deep_baseline.yaml'
CASES = [
    ('depth', 0.2, -40.0, 'z'),
    ('roll', 0.1, 0.0, 'roll'),
    ('pitch', 0.1, 0.0, 'pitch'),
    ('yaw', 0.1, 0.0, 'yaw'),
]


def stop_group(process, timeout=10):
    if process and process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            process.wait(timeout=5)


def run_case(axis, amplitude, baseline, field):
    case_dir = OUT / axis
    case_dir.mkdir(parents=True, exist_ok=True)
    env = os.environ.copy()
    env['ROS_LOG_DIR'] = '/tmp/ros-log'
    Path(env['ROS_LOG_DIR']).mkdir(parents=True, exist_ok=True)
    launch_log = (case_dir / 'launch.log').open('w')
    launch = subprocess.Popen([
        'ros2', 'launch', 'auv_description', 'gazebo_auv_fortress.launch.py',
        'world_name:=auv_underwater', 'spawn_z:=-40.0',
        'enable_controller:=true', 'headless:=true',
        f'controller_config:={DEEP_CONFIG}'], cwd=ROOT,
        stdout=launch_log, stderr=subprocess.STDOUT, start_new_session=True, env=env)
    logger_log = None
    logger = None
    output = case_dir / f'{axis}_step.csv'
    try:
        time.sleep(5.0)
        logger_log = (case_dir / 'step_logger.log').open('w')
        logger = subprocess.Popen([
            'ros2', 'run', 'auv_control', 'step_logger', '--axis', axis,
            '--amp', str(amplitude), '--baseline', str(baseline),
            '--step-after', str(STEP_AFTER), '--duration', str(DURATION), '--out', str(output)],
            cwd=ROOT, stdout=logger_log, stderr=subprocess.STDOUT,
            start_new_session=True, env=env)
        code = logger.wait(timeout=150)
        if code:
            raise RuntimeError(f'{axis} step_logger exited with {code}')
        logger_log.flush()
        parameter_name = {
            'depth': 'desired_z', 'roll': 'desired_roll',
            'pitch': 'desired_pitch', 'yaw': 'desired_yaw',
        }[axis]
        accepted = f'accepted {parameter_name}={baseline + amplitude:.6f}'
        if accepted not in (case_dir / 'step_logger.log').read_text():
            raise RuntimeError(f'{axis}: controller did not acknowledge target {baseline + amplitude}')
    finally:
        stop_group(logger)
        if logger_log:
            logger_log.close()
        stop_group(launch)
        launch_log.close()

    odom_path = case_dir / f'{axis}_step.odom.csv'
    with odom_path.open(newline='') as stream:
        rows = list(csv.DictReader(stream))
    if not rows:
        raise RuntimeError(f'{axis}: empty odometry CSV')
    t = [float(row['t']) for row in rows]
    values = [float(row[field]) for row in rows]
    pre = [value for stamp, value in zip(t, values) if 0.5 <= stamp < STEP_AFTER - 0.2]
    steady = [value for stamp, value in zip(t, values) if stamp >= DURATION - 2.0]
    if not pre or not steady:
        raise RuntimeError(f'{axis}: insufficient pre/post samples')
    initial = statistics.mean(pre)
    final = statistics.mean(steady)
    target = baseline + amplitude
    signed_response = (values[-1] - initial) * (1.0 if amplitude > 0.0 else -1.0)
    with output.open(newline='') as stream:
        state_rows = list(csv.DictReader(stream))
    saturation_values = [float(row['saturation_scale']) for row in state_rows]
    metric_rows = []
    for row in rows:
        metric_row = {'t': row['t'], axis: row[field]}
        metric_rows.append(metric_row)
    metrics = calculate_metrics(metric_rows, axis, amplitude, baseline,
                                step_time=STEP_AFTER, duration=DURATION,
                                saturation_values=saturation_values)
    result = {
        'axis': axis, 'amplitude': amplitude, 'baseline_target': baseline,
        'target_after_step': target, 'rows': len(rows), 't_end': t[-1],
        'measurement_initial_mean': initial, 'measurement_final_mean': final,
        'z_min': min(float(row['z']) for row in rows),
        'z_max': max(float(row['z']) for row in rows),
        'final_error_to_target': final - target,
        'step_direction_peak_response': (metrics['peak_value'] - initial) *
                                        (1.0 if amplitude > 0.0 else -1.0),
        'peak_overshoot_beyond_command': max(0.0, metrics['overshoot_fraction']) * abs(amplitude),
        'measurement_field': field,
        'odom_csv': str(odom_path),
        **metrics,
    }
    return result


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    config_path = ROOT / 'src' / 'auv_control' / 'config' / 'controller.yaml'
    config = yaml.safe_load(config_path.read_text())
    config['depth_attitude_controller']['ros__parameters']['desired_z'] = -40.0
    DEEP_CONFIG.write_text(yaml.safe_dump(config, sort_keys=False))
    results = [run_case(*case) for case in CASES]
    with (OUT / 'summary.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(results[0]),
                                lineterminator='\n')
        writer.writeheader()
        writer.writerows(results)
    for row in results:
        print(' '.join(f'{key}={value}' for key, value in row.items()))


if __name__ == '__main__':
    main()
