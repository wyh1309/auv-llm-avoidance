#!/usr/bin/env python3
"""Launch the AUV, capture a settled angular-rate window, and assess D filtering."""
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


ROOT = Path(__file__).resolve().parents[3]
if not (ROOT / 'src' / 'auv_control').is_dir():
    ROOT = Path(os.environ.get('AUV_WS_ROOT', '/home/yihan/auv_ws'))
OUT = ROOT / 'logs' / 't4_d_filter'
TAU = 0.03


def rotate_world_to_body(q, v):
    x, y, z, w = q
    qv = (-x, -y, -z)
    cross1 = (qv[1] * v[2] - qv[2] * v[1],
              qv[2] * v[0] - qv[0] * v[2],
              qv[0] * v[1] - qv[1] * v[0])
    cross2 = (qv[1] * cross1[2] - qv[2] * cross1[1],
              qv[2] * cross1[0] - qv[0] * cross1[2],
              qv[0] * cross1[1] - qv[1] * cross1[0])
    return tuple(v[i] + 2.0 * (w * cross1[i] + cross2[i]) for i in range(3))


class OdomCapture(Node):
    def __init__(self):
        super().__init__('d_filter_measurement')
        self.rows = []
        self.create_subscription(Odometry, '/odom', self.on_odom, 100)

    def on_odom(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        qmsg = msg.pose.pose.orientation
        q = (qmsg.x, qmsg.y, qmsg.z, qmsg.w)
        rate = msg.twist.twist.angular
        raw = rotate_world_to_body(q, (rate.x, rate.y, rate.z))
        self.rows.append((stamp, *q, rate.x, rate.y, rate.z, *raw))


def stop_process(process, stream):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=8)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            process.wait(timeout=3)
    stream.close()


def std(values):
    return statistics.pstdev(values) if len(values) > 1 else float('nan')


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    launch_log = (OUT / 'launch.log').open('w')
    launch = subprocess.Popen([
        'ros2', 'launch', 'auv_description', 'gazebo_auv_fortress.launch.py',
        'world_name:=auv_underwater', 'spawn_z:=-8.0',
        'enable_controller:=true', 'headless:=true'], cwd=ROOT,
        stdout=launch_log, stderr=subprocess.STDOUT, start_new_session=True)
    rclpy.init()
    node = OdomCapture()
    try:
        time.sleep(22.0)
        start = time.monotonic()
        while time.monotonic() - start < 10.0:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        node.destroy_node()
        rclpy.shutdown()
        stop_process(launch, launch_log)

    rows = node.rows
    if len(rows) < 100:
        raise RuntimeError(f'insufficient odometry samples: {len(rows)}')
    filtered = []
    previous_stamp = None
    for row in rows:
        stamp = row[0]
        raw_body = row[8:11]
        if not filtered:
            filtered.append(tuple(raw_body))
        else:
            dt = min(0.06, max(0.01, stamp - previous_stamp))
            alpha = dt / (TAU + dt)
            filtered.append(tuple(alpha * raw_body[i] +
                                  (1.0 - alpha) * filtered[-1][i]
                                  for i in range(3)))
        previous_stamp = stamp

    with (OUT / 'rates.csv').open('w', newline='') as stream:
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow(['sim_stamp', 'qx', 'qy', 'qz', 'qw', 'wx_world',
                         'wy_world', 'wz_world', 'wx_body_raw', 'wy_body_raw',
                         'wz_body_raw', 'wx_body_filtered', 'wy_body_filtered',
                         'wz_body_filtered'])
        for row, filt in zip(rows, filtered):
            writer.writerow([*row, *filt])

    raw_stds = [std([r[8 + i] for r in rows]) for i in range(3)]
    filtered_stds = [std([f[i] for f in filtered]) for i in range(3)]
    ratios = [filtered_stds[i] / raw_stds[i] if raw_stds[i] > 0.0 else float('nan')
              for i in range(3)]
    dt = statistics.mean(b[0] - a[0] for a, b in zip(rows, rows[1:]))
    alpha = dt / (TAU + dt)
    sample = 1
    response = 0.0
    while response < 0.9 and sample < 1000:
        response = 1.0 - (1.0 - alpha) ** sample
        sample += 1
    lag90 = (sample - 1) * dt
    print(f'samples={len(rows)} sim_window={rows[0][0]:.3f}..{rows[-1][0]:.3f} '
          f'dt_mean={dt:.6f} tau={TAU:.3f} '
          f'std_raw_xyz={raw_stds[0]:.3e},{raw_stds[1]:.3e},{raw_stds[2]:.3e} '
          f'std_filtered_xyz={filtered_stds[0]:.3e},{filtered_stds[1]:.3e},{filtered_stds[2]:.3e} '
          f'std_ratio_xyz={ratios[0]:.4f},{ratios[1]:.4f},{ratios[2]:.4f} '
          f'discrete_90pct_step_lag={lag90:.3f}s csv={OUT / "rates.csv"}')


if __name__ == '__main__':
    main()
