#!/usr/bin/env python3
"""Verify headless 360-degree scan output in empty and obstacle scenes."""
import csv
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
OUT = ROOT / 'logs' / 't8_horizontal_lidar'
SPAWN_Z = -3.0


class ScanCapture(Node):
    def __init__(self):
        super().__init__('horizontal_lidar_measurement')
        self.scans = []
        self.create_subscription(LaserScan, '/scan', self.on_scan, 20)

    def on_scan(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.scans.append((stamp, msg.angle_min, msg.angle_increment,
                           msg.range_min, msg.range_max, list(msg.ranges)))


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
        writer.writerow(['phase', 'sim_stamp', 'angle_min', 'angle_increment',
                         'range_min', 'range_max', 'ranges_json'])
        for scan in scans:
            writer.writerow([phase, *scan[:5], json.dumps(scan[5], allow_nan=True)])


def wait_for_count(node, count, timeout, start_index=0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline and len(node.scans) - start_index < count:
        rclpy.spin_once(node, timeout_sec=0.05)
    if len(node.scans) - start_index < count:
        raise TimeoutError(
            f'only {len(node.scans) - start_index} scans received; expected {count}')
    return node.scans[start_index:]


def wait_for_span(node, span, timeout=30.0, start_index=0):
    deadline = time.monotonic() + timeout
    first_stamp = None
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        if len(node.scans) > start_index:
            first_stamp = (node.scans[start_index][0] if first_stamp is None
                           else first_stamp)
            if node.scans[-1][0] - first_stamp >= span:
                return node.scans[-20:]
    raise TimeoutError(f'scan stream did not span {span} simulation seconds')


def summarize(scans):
    lengths = [len(scan[5]) for scan in scans]
    ranges = scans[-1][5]
    finite = [value for value in ranges if math.isfinite(value)]
    all_ranges = [value if math.isfinite(value) else float('inf') for value in ranges]
    front_index = min(range(len(ranges)),
                      key=lambda i: abs(math.atan2(
                          math.sin(scans[-1][1] + i * scans[-1][2]),
                          math.cos(scans[-1][1] + i * scans[-1][2]))))
    front = ranges[front_index]
    dt = [b[0] - a[0] for a, b in zip(scans, scans[1:])
          if 0.05 <= b[0] - a[0] <= 0.2]
    return {
        'samples': len(scans), 'scan_lengths': sorted(set(lengths)),
        'sim_start': scans[0][0], 'sim_end': scans[-1][0],
        'rate_hz': 1.0 / statistics.mean(dt) if dt else float('nan'),
        'finite_count': len(finite),
        'median_all_ranges': statistics.median(all_ranges),
        'front_index': front_index, 'front_angle':
            scans[-1][1] + front_index * scans[-1][2],
        'front_range': front,
    }


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    launch_log = (OUT / 'launch.log').open('w')
    launch = subprocess.Popen([
        'ros2', 'launch', 'auv_description', 'gazebo_auv_fortress.launch.py',
        'world_name:=auv_underwater', f'spawn_z:={SPAWN_Z}',
        'enable_controller:=false', 'headless:=true'], cwd=ROOT,
        stdout=launch_log, stderr=subprocess.STDOUT, start_new_session=True)
    rclpy.init()
    node = ScanCapture()
    try:
        baseline = wait_for_span(node, 2.0, 60.0)
        write_scans(OUT / 'empty_scans.csv', baseline, 'empty')
        obstacle_file = (ROOT / 'install' / 'auv_description' / 'share' /
                         'auv_description' / 'worlds' / 'lidar_test_obstacle.sdf')
        subprocess.run([
            'ros2', 'run', 'ros_gz_sim', 'create', '-file', str(obstacle_file),
            '-name', 'lidar_test_obstacle', '-x', '1.422', '-y', '0',
            '-z', '-1.0'], cwd=ROOT, check=True, timeout=20,
            stdout=(OUT / 'obstacle_spawn.log').open('w'),
            stderr=subprocess.STDOUT)
        obstacle_start = len(node.scans)
        time.sleep(1.0)
        obstacle_scans = wait_for_span(node, 2.0, 30.0, obstacle_start)
        write_scans(OUT / 'obstacle_scans.csv', obstacle_scans, 'obstacle')
    finally:
        node.destroy_node()
        rclpy.shutdown()
        stop_process(launch, launch_log)

    empty = summarize(baseline)
    obstacle = summarize(obstacle_scans)
    with (OUT / 'summary.json').open('w') as stream:
        json.dump({'empty': empty, 'obstacle': obstacle}, stream, indent=2,
                  allow_nan=True)
        stream.write('\n')
    print(f'empty={empty}')
    print(f'obstacle={obstacle}')
    print(f'raw_scans={OUT / "empty_scans.csv"},{OUT / "obstacle_scans.csv"}')


if __name__ == '__main__':
    main()
