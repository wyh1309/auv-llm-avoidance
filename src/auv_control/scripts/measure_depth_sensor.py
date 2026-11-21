#!/usr/bin/env python3
"""Run repeatable headless depth-sensor station and noise checks."""
import csv
import os
import signal
import statistics
import subprocess
import time
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import FluidPressure


ROOT = Path(__file__).resolve().parents[3]
if not (ROOT / 'src' / 'auv_control').is_dir():
    ROOT = Path(os.environ.get('AUV_WS_ROOT', '/home/yihan/auv_ws'))
OUT = ROOT / 'logs' / 't7_depth_sensor'
SURFACE_Z = 1.2
DENSITY = 1000.0
GRAVITY = 9.81
ATMOSPHERIC_PRESSURE = 101325.0


class Capture(Node):
    def __init__(self):
        super().__init__('depth_sensor_measurement')
        self.odom = {}
        self.pressure = {}
        self.rows = []
        self.create_subscription(Odometry, '/odom', self.on_odom, 100)
        self.create_subscription(FluidPressure, '/depth_sensor', self.on_pressure, 100)

    @staticmethod
    def stamp(msg):
        return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec

    def on_odom(self, msg):
        stamp = self.stamp(msg)
        pos = msg.pose.pose.position
        self.odom[stamp] = (pos.z, msg.twist.twist.linear.z)
        self.match(stamp)

    def on_pressure(self, msg):
        stamp = self.stamp(msg)
        self.pressure[stamp] = msg.fluid_pressure
        self.match(stamp)

    def match(self, stamp):
        if stamp not in self.odom or stamp not in self.pressure:
            return
        z_truth, w = self.odom.pop(stamp)
        pressure = self.pressure.pop(stamp)
        z_est = SURFACE_Z - (pressure - ATMOSPHERIC_PRESSURE) / (DENSITY * GRAVITY)
        self.rows.append((stamp * 1e-9, z_truth, pressure, z_est, w))
        cutoff = stamp - 2_000_000_000
        self.odom = {k: v for k, v in self.odom.items() if k >= cutoff}
        self.pressure = {k: v for k, v in self.pressure.items() if k >= cutoff}


def stop_process(process, stream):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            process.wait(timeout=5)
    stream.close()


def run_case(name, spawn_z, noise, controller, sim_window=0.4, warmup_sim=0.0):
    launch_log = (OUT / f'{name}_launch.log').open('w')
    process = subprocess.Popen([
        'ros2', 'launch', 'auv_description', 'gazebo_auv_fortress.launch.py',
        'world_name:=auv_underwater', f'spawn_z:={spawn_z:.1f}',
        f'depth_sensor_noise_stddev:={noise}',
        f'enable_controller:={"true" if controller else "false"}',
        'headless:=true'], cwd=ROOT, stdout=launch_log, stderr=subprocess.STDOUT,
        start_new_session=True)
    rclpy.init()
    node = Capture()
    deadline = time.monotonic() + 60.0
    start_stamp = None
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            if node.rows:
                if start_stamp is None:
                    start_stamp = node.rows[0][0] + warmup_sim
                if node.rows[-1][0] - start_stamp >= sim_window:
                    break
        else:
            raise TimeoutError(f'{name}: insufficient matched odom/pressure samples')
    finally:
        rows = list(node.rows)
        node.destroy_node()
        rclpy.shutdown()
        stop_process(process, launch_log)

    selected = [row for row in rows if start_stamp is not None and
                start_stamp <= row[0] <= start_stamp + sim_window]
    if not selected:
        raise RuntimeError(f'{name}: no samples in requested simulation-time window')
    with (OUT / f'{name}.csv').open('w', newline='') as stream:
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow(['sim_stamp', 'odom_z', 'pressure_pa', 'sensor_z', 'odom_w'])
        writer.writerows(selected)
    errors = [row[3] - row[1] for row in selected]
    z_values = [row[3] for row in selected]
    return {
        'name': name, 'n': len(selected), 'sim_start': selected[0][0],
        'sim_end': selected[-1][0], 'truth_z_mean': statistics.mean(row[1] for row in selected),
        'sensor_z_mean': statistics.mean(z_values), 'error_max_abs': max(map(abs, errors)),
        'sensor_z_std': statistics.pstdev(z_values) if len(z_values) > 1 else 0.0,
        'error_std': statistics.pstdev(errors) if len(errors) > 1 else 0.0,
        'w_mean': statistics.mean(row[4] for row in selected),
        'csv': str(OUT / f'{name}.csv'),
    }


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    results = []
    for name, spawn_z in [('station_m2', -2.0), ('station_m3', -3.0),
                          ('station_m4', -4.0)]:
        results.append(run_case(name, spawn_z, 0.01, False))
    results.append(run_case('zero_noise_m3', -3.0, 0.0, False))
    results.append(run_case('noise_window_m3', -3.0, 0.01, True,
                            sim_window=8.0, warmup_sim=2.0))
    with (OUT / 'summary.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(results[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(results)
    for result in results:
        print(' '.join(f'{key}={value}' for key, value in result.items()))


if __name__ == '__main__':
    main()
