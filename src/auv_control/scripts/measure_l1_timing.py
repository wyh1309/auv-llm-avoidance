#!/usr/bin/env python3
"""Run one headless timing sample and save topic, clock, and odom-stamp logs."""
import csv
import os
import re
import signal
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node


ROOT = Path(__file__).resolve().parents[3]
if not (ROOT / 'src' / 'auv_control').is_dir():
    ROOT = Path(os.environ.get('AUV_WS_ROOT', '/home/yihan/auv_ws'))
OUT = ROOT / 'logs' / 'l1_measure'


class OdomCapture(Node):
    def __init__(self, path):
        super().__init__('l1_odom_capture')
        self.out = open(path, 'w', newline='')
        self.writer = csv.writer(self.out, lineterminator='\n')
        self.writer.writerow(['stamp_sec', 'stamp_nanosec'])
        self.create_subscription(Odometry, '/odom', self.on_odom, 100)

    def on_odom(self, msg):
        self.writer.writerow([msg.header.stamp.sec, msg.header.stamp.nanosec])

def launch_child(command, path):
    stream = open(path, 'w')
    process = subprocess.Popen(command, cwd=ROOT, stdout=stream,
                               stderr=subprocess.STDOUT, start_new_session=True)
    return process, stream


def stop_child(process, stream):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=8)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            process.wait(timeout=3)
    stream.close()


def capture_odom(path):
    rclpy.init()
    node = OdomCapture(path)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.out.close()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    launch, launch_log = launch_child([
        'ros2', 'launch', 'auv_description', 'gazebo_auv_fortress.launch.py',
        'world_name:=auv_underwater', 'spawn_z:=-8.0',
        'enable_controller:=true', 'headless:=true'], OUT / 'launch.log')
    samplers = []
    capture = None
    try:
        time.sleep(8)
        for topic in ('/odom', '/clock'):
            samplers.append(launch_child(
                ['timeout', '15s', 'ros2', 'topic', 'hz', topic],
                OUT / f'{topic.strip("/")}_hz.log'))
        samplers.append(launch_child(
            ['timeout', '15s', 'ign', 'topic', '-e', '-t',
             '/world/auv_underwater/stats'], OUT / 'gazebo_stats.log'))
        capture = subprocess.Popen(
            [sys.executable, __file__, '--capture', str(OUT / 'odom_stamps.csv')],
            cwd=ROOT, start_new_session=True)
        time.sleep(14)
    finally:
        if capture is not None and capture.poll() is None:
            os.killpg(capture.pid, signal.SIGINT)
            capture.wait(timeout=5)
        for process, stream in samplers:
            stop_child(process, stream)
        stop_child(launch, launch_log)

    with (OUT / 'odom_stamps.csv').open() as source:
        stamps = [int(row['stamp_sec']) + int(row['stamp_nanosec']) * 1e-9
                  for row in csv.DictReader(source)]
    intervals = [b - a for a, b in zip(stamps, stamps[1:])]
    actual_dt = [min(0.06, max(0.01, dt)) for dt in intervals]
    if not intervals:
        raise RuntimeError('no odometry intervals captured')
    print(f'odom_samples={len(stamps)} intervals={len(intervals)} '
          f'raw_dt_mean={sum(intervals)/len(intervals):.9f} '
          f'raw_dt_min={min(intervals):.9f} raw_dt_max={max(intervals):.9f} '
          f'controller_actual_dt_mean={sum(actual_dt)/len(actual_dt):.9f} '
          f'controller_actual_dt_min={min(actual_dt):.9f} '
          f'controller_actual_dt_max={max(actual_dt):.9f} '
          f'clamped={sum(a != b for a, b in zip(intervals, actual_dt))}')
    for topic in ('odom', 'clock'):
        text = (OUT / f'{topic}_hz.log').read_text(errors='replace')
        rates = [float(value) for value in re.findall(r'average rate:\s*([0-9.]+)', text)]
        if rates:
            print(f'/{topic} wall_hz_mean={sum(rates)/len(rates):.3f} '
                  f'min={min(rates):.3f} max={max(rates):.3f}')
    stats = (OUT / 'gazebo_stats.log').read_text(errors='replace')
    sim = re.findall(r'sim_time\s*\{\s*sec:\s*(-?\d+)\s*nsec:\s*(\d+)', stats)
    real = re.findall(r'real_time\s*\{\s*sec:\s*(-?\d+)\s*nsec:\s*(\d+)', stats)
    if len(sim) >= 2 and len(real) >= 2:
        to_seconds = lambda stamp: int(stamp[0]) + int(stamp[1]) * 1e-9
        rtf = ((to_seconds(sim[-1]) - to_seconds(sim[0])) /
               (to_seconds(real[-1]) - to_seconds(real[0])))
        print(f'RTF={rtf:.6f}')
    print(f'raw logs: {OUT}')


if __name__ == '__main__':
    if len(sys.argv) > 1 and sys.argv[1] == '--capture':
        capture_odom(Path(sys.argv[2]))
    else:
        main()
