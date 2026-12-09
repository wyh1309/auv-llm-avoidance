#!/usr/bin/env python3
"""Measure headless 360-degree scan output in empty and obstacle scenes.

The default output is logs/t11_scan_convention/default, not the tracked T8
evidence directory. Re-running defaults no longer reproduces T8's 1.0127 m
acceptance value: that value was the final frame, while this tool reports a
20-frame median.
"""
import csv
import argparse
import json
import math
import os
import signal
import statistics
import subprocess
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


ROOT = Path(__file__).resolve().parents[3]
if not (ROOT / 'src' / 'auv_control').is_dir():
    ROOT = Path(os.environ.get('AUV_WS_ROOT', '/home/yihan/auv_ws'))
DEFAULT_OUT = ROOT / 'logs' / 't11_scan_convention' / 'default'
SPAWN_Z = -3.0


class ScanCapture(Node):
    def __init__(self):
        super().__init__('horizontal_lidar_measurement')
        self.scans = []
        self.create_subscription(LaserScan, '/scan', self.on_scan, 20)

    def on_scan(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.scans.append((stamp, msg.header.frame_id, msg.angle_min,
                           msg.angle_increment, msg.range_min, msg.range_max,
                           list(msg.ranges)))


def stop_process(process, stream):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            process.wait(timeout=5)
    stream.close()


def write_scans(path, scans, phase):
    with path.open('w', newline='') as stream:
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow(['phase', 'sim_stamp', 'frame_id', 'angle_min',
                         'angle_increment', 'range_min', 'range_max',
                         'ranges_json'])
        for scan in scans:
            writer.writerow([phase, *scan[:6], json.dumps(scan[6], allow_nan=True)])


def check_launch(process):
    if process.poll() is not None:
        raise RuntimeError(f'Gazebo launch exited early with code {process.returncode}')


def wait_for_count(node, count, timeout, start_index=0, process=None):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline and len(node.scans) - start_index < count:
        if process is not None:
            check_launch(process)
        rclpy.spin_once(node, timeout_sec=0.05)
    if len(node.scans) - start_index < count:
        raise TimeoutError(
            f'only {len(node.scans) - start_index} scans received; expected {count}')
    return node.scans[start_index:]


def wait_for_span(node, span, timeout=30.0, start_index=0, process=None):
    deadline = time.monotonic() + timeout
    first_stamp = None
    while time.monotonic() < deadline:
        if process is not None:
            check_launch(process)
        rclpy.spin_once(node, timeout_sec=0.05)
        if len(node.scans) > start_index:
            first_stamp = (node.scans[start_index][0] if first_stamp is None
                           else first_stamp)
            if node.scans[-1][0] - first_stamp >= span:
                return node.scans[-20:]
    raise TimeoutError(f'scan stream did not span {span} simulation seconds')


def summarize(scans, bearing_deg=0.0):
    lengths = [len(scan[6]) for scan in scans]
    ranges = scans[-1][6]
    finite = [value for value in ranges if math.isfinite(value)]
    all_ranges = [value if math.isfinite(value) else float('inf') for value in ranges]
    target_angle = math.radians(bearing_deg)
    angle_min, angle_increment = scans[-1][2:4]
    target_index = min(range(len(ranges)), key=lambda i: abs(math.atan2(
        math.sin(angle_min + i * angle_increment - target_angle),
        math.cos(angle_min + i * angle_increment - target_angle))))
    beam_values = [scan[6][target_index] for scan in scans]
    finite_beam_values = [value for value in beam_values if math.isfinite(value)]
    beam_median = statistics.median(beam_values)
    dt = [b[0] - a[0] for a, b in zip(scans, scans[1:])
          if 0.05 <= b[0] - a[0] <= 0.2]
    return {
        'samples': len(scans), 'scan_lengths': sorted(set(lengths)),
        'sim_start': scans[0][0], 'sim_end': scans[-1][0],
        'rate_hz': 1.0 / statistics.mean(dt) if dt else float('nan'),
        'finite_count': len(finite),
        'median_all_ranges': statistics.median(all_ranges),
        'frame_id': scans[-1][1], 'bearing_deg': bearing_deg,
        'beam_index': target_index, 'beam_angle':
            angle_min + target_index * angle_increment,
        'beam_finite_count': len(finite_beam_values),
        'beam_median_m': beam_median,
        'beam_values_m': beam_values,
        'front_index': target_index if bearing_deg == 0.0 else None,
        'front_angle': (angle_min + target_index * angle_increment
                        if bearing_deg == 0.0 else None),
        'front_range': beam_median if bearing_deg == 0.0 else float('nan'),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--x', type=float, default=1.422)
    parser.add_argument('--y', type=float, default=0.0)
    parser.add_argument('--bearing-deg', type=float, default=0.0)
    parser.add_argument('--frames', type=int, default=20)
    parser.add_argument('--out', type=Path, default=DEFAULT_OUT)
    parser.add_argument('--force', action='store_true',
                        help='allow overwriting an output directory with summary.json')
    args = parser.parse_args()
    if args.frames < 1:
        parser.error('--frames must be positive')
    out = args.out if args.out.is_absolute() else ROOT / args.out
    if (out / 'summary.json').exists() and not args.force:
        parser.error(
            f'{out / "summary.json"} already exists; use --force to overwrite '
            'or choose another --out directory')
    out.mkdir(parents=True, exist_ok=True)
    launch_log = (out / 'launch.log').open('w')
    launch = subprocess.Popen([
        'ros2', 'launch', 'auv_description', 'gazebo_auv_fortress.launch.py',
        'world_name:=auv_underwater', f'spawn_z:={SPAWN_Z}',
        'enable_controller:=false', 'headless:=true'], cwd=ROOT,
        stdout=launch_log, stderr=subprocess.STDOUT, start_new_session=True)
    rclpy.init()
    node = ScanCapture()
    try:
        baseline = wait_for_span(node, 2.0, 60.0, process=launch)
        write_scans(out / 'empty_scans.csv', baseline, 'empty')
        obstacle_file = (ROOT / 'install' / 'auv_description' / 'share' /
                         'auv_description' / 'worlds' / 'lidar_test_obstacle.sdf')
        subprocess.run([
            'ros2', 'run', 'ros_gz_sim', 'create', '-file', str(obstacle_file),
            '-name', 'lidar_test_obstacle', '-x', str(args.x), '-y', str(args.y),
            '-z', '-1.0'], cwd=ROOT, check=True, timeout=20,
            stdout=(out / 'obstacle_spawn.log').open('w'),
            stderr=subprocess.STDOUT)
        obstacle_start = len(node.scans)
        time.sleep(1.0)
        obstacle_scans = wait_for_count(
            node, args.frames, 30.0, obstacle_start, process=launch)
        write_scans(out / 'obstacle_scans.csv', obstacle_scans, 'obstacle')
    finally:
        node.destroy_node()
        rclpy.shutdown()
        stop_process(launch, launch_log)

    launch_text = (out / 'launch.log').read_text(errors='replace')
    if 'process started with pid' not in launch_text:
        raise RuntimeError('launch log lacks its Gazebo process-start record')

    empty = summarize(baseline, args.bearing_deg)
    obstacle = summarize(obstacle_scans, args.bearing_deg)
    with (out / 'summary.json').open('w') as stream:
        json.dump({'obstacle_position': {'x': args.x, 'y': args.y},
                   'empty': empty, 'obstacle': obstacle}, stream, indent=2,
                  allow_nan=True)
        stream.write('\n')
    print(f'empty={empty}')
    print(f'obstacle={obstacle}')
    print(f'raw_scans={out / "empty_scans.csv"},{out / "obstacle_scans.csv"}')


if __name__ == '__main__':
    main()
