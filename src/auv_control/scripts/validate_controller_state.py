#!/usr/bin/env python3
"""Capture and validate the fixed /controller_state array layout."""
import csv
import math
import sys
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


FIELDS = [
    'desired_yaw', 'yaw_est', 'yaw_error', 'r_raw', 'r_filtered', 'tau_z_cmd',
    'tau_z_applied', 'force_z_cmd', 'force_z_applied', 'saturation_scale',
    'mode', 'z_est', 'cloud_admit', 'actual_dt']
FIELDS += ['vx_cmd', 'vx_meas', 'vy_cmd', 'vy_meas', 'wz_cmd', 'wz_meas']
FIELDS += ['cmd_clamped']
FIELDS += ['roll', 'pitch', 'tau_x_cmd', 'tau_y_cmd', 'tau_x_applied', 'tau_y_applied']
FIELDS += ['p_body_filtered', 'q_body_filtered']


class StateCapture(Node):
    def __init__(self):
        super().__init__('controller_state_validator')
        self.rows = []
        self.create_subscription(
            Float64MultiArray, '/controller_state', self.on_state, 20)

    def on_state(self, msg):
        self.rows.append(list(msg.data))


def main():
    output = sys.argv[1] if len(sys.argv) > 1 else '/tmp/t5_controller_state.csv'
    duration = float(sys.argv[2]) if len(sys.argv) > 2 else 3.0
    rclpy.init()
    node = StateCapture()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    start = time.monotonic()
    while time.monotonic() - start < duration:
        executor.spin_once(timeout_sec=0.05)
    executor.remove_node(node)
    with open(output, 'w', newline='') as stream:
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow(['sample', *FIELDS])
        for index, row in enumerate(node.rows):
            writer.writerow([index, *row])
    lengths_ok = all(len(row) == len(FIELDS) for row in node.rows)
    error_ok = all(
        abs(math.remainder(row[0] - row[1], 2.0 * math.pi) - row[2]) < 1e-8
        for row in node.rows if len(row) == len(FIELDS))
    dts = [row[13] for row in node.rows if len(row) == len(FIELDS)]
    rate = len(node.rows) / duration
    print(f'samples={len(node.rows)} rate={rate:.3f}Hz lengths_ok={lengths_ok} '
          f'yaw_error_ok={error_ok} actual_dt_min={min(dts) if dts else float("nan"):.6f} '
          f'actual_dt_max={max(dts) if dts else float("nan"):.6f} csv={output}')
    node.destroy_node()
    rclpy.shutdown()
    return 0 if node.rows and lengths_ok and error_ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
