#!/usr/bin/env python3
"""Run one reproducible T9v2 yaw step and validate its diagnostic CSV."""
import csv
import math
import os
import signal
import statistics
import subprocess
import time
from pathlib import Path


ROOT = Path(__file__).resolve().parents[3]
if not (ROOT / 'src' / 'auv_control').is_dir():
    ROOT = Path(os.environ.get('AUV_WS_ROOT', '/home/yihan/auv_ws'))
OUT = ROOT / 'logs' / 't9v2_yaw'
CSV = OUT / 'yaw_step.csv'


def stop_process(process, stream):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            process.wait(timeout=5)
    stream.close()


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    env = os.environ.copy()
    env['ROS_LOG_DIR'] = '/tmp/ros-log'
    Path(env['ROS_LOG_DIR']).mkdir(parents=True, exist_ok=True)
    launch_log = (OUT / 'launch.log').open('w')
    launch = subprocess.Popen([
        'ros2', 'launch', 'auv_description', 'gazebo_auv_fortress.launch.py',
        'world_name:=auv_underwater', 'spawn_z:=-8.0',
        'enable_controller:=true', 'headless:=true'], cwd=ROOT,
        stdout=launch_log, stderr=subprocess.STDOUT, start_new_session=True, env=env)
    logger = None
    logger_log = None
    try:
        time.sleep(5.0)
        logger_log = (OUT / 'step_logger.log').open('w')
        logger = subprocess.Popen([
            'ros2', 'run', 'auv_control', 'step_logger', '--axis', 'yaw',
            '--amp', '0.3', '--duration', '8', '--out', str(CSV)], cwd=ROOT,
            stdout=logger_log, stderr=subprocess.STDOUT, env=env,
            start_new_session=True)
        return_code = logger.wait(timeout=45)
        if return_code != 0:
            raise RuntimeError(f'step_logger exited with {return_code}')
    finally:
        if logger is not None and logger.poll() is None:
            os.killpg(logger.pid, signal.SIGINT)
            try:
                logger.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(logger.pid, signal.SIGTERM)
                logger.wait(timeout=5)
        if logger_log is not None:
            logger_log.close()
        stop_process(launch, launch_log)

    with CSV.open(newline='') as stream:
        rows = list(csv.DictReader(stream))
    expected = [
        't', 'yaw_target', 'yaw_est', 'r_raw', 'r_filtered', 'tau_z_cmd',
        'tau_z_applied', 'force_z_cmd', 'force_z_applied', 'z_est',
        'saturation_scale', 'mode', 'actual_dt']
    if not rows or list(rows[0]) != expected:
        raise RuntimeError(f'bad T9v2 header: {list(rows[0]) if rows else None}')
    numeric = [[float(row[field]) for field in expected] for row in rows]
    pre = [row[1] for row in numeric if row[0] < 1.8]
    post = [row[1] for row in numeric if row[0] > 2.2]
    dts = [row[12] for row in numeric]
    applied = [row[6] for row in numeric]
    result = {
        'rows': len(rows), 't_end': numeric[-1][0],
        'target_pre_mean': statistics.mean(pre),
        'target_post_mean': statistics.mean(post),
        'target_step': statistics.mean(post) - statistics.mean(pre),
        'actual_dt_min': min(dts), 'actual_dt_max': max(dts),
        'tau_applied_range': [min(applied), max(applied)], 'csv': str(CSV),
    }
    finite = all(math.isfinite(value) for row in numeric for value in row)
    checks = {
        'row_count_ok': len(rows) >= 380,
        'target_step_ok': abs(result['target_step'] - 0.3) <= 0.01,
        'actual_dt_ok': min(dts) >= 0.018 and max(dts) <= 0.022,
        'finite_ok': finite,
    }
    result.update(checks)
    (OUT / 'summary.txt').write_text('\n'.join(f'{key}={value}'
                                                for key, value in result.items()) + '\n')
    print(' '.join(f'{key}={value}' for key, value in result.items()))
    if not all(checks.values()):
        raise RuntimeError('T9v2 validation failed')


if __name__ == '__main__':
    main()
