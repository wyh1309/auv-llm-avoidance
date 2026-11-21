#!/usr/bin/env python3
"""Verify horizontal saturation does not scale the vertical thrust group."""
import csv
import sys
import time

import rclpy
from geometry_msgs.msg import Wrench
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Float64


class AllocatorProbe(Node):
    def __init__(self):
        super().__init__('allocator_group_probe')
        self.command_pub = self.create_publisher(Wrench, '/cmd_wrench', 10)
        self.latest = {}
        self.create_subscription(
            Float64, '/thrust_saturation',
            lambda msg: self.latest.update(global_scale=msg.data), 10)
        self.create_subscription(
            Float64, '/thrust_saturation_horizontal',
            lambda msg: self.latest.update(horizontal_scale=msg.data), 10)
        self.create_subscription(
            Float64, '/thrust_saturation_vertical',
            lambda msg: self.latest.update(vertical_scale=msg.data), 10)
        self.create_subscription(
            Wrench, '/cmd_wrench_applied', self.on_applied, 10)

    def on_applied(self, msg):
        self.latest.update(
            applied_fx=msg.force.x, applied_fy=msg.force.y, applied_fz=msg.force.z,
            applied_tx=msg.torque.x, applied_ty=msg.torque.y, applied_tz=msg.torque.z)

    def publish_test_command(self):
        msg = Wrench()
        msg.force.z = -2.3544
        msg.torque.z = 20.0
        self.command_pub.publish(msg)

    def publish_zero(self):
        self.command_pub.publish(Wrench())


def main():
    output = sys.argv[1] if len(sys.argv) > 1 else '/tmp/t3_allocator_groups.csv'
    rclpy.init()
    node = AllocatorProbe()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline:
        node.publish_test_command()
        executor.spin_once(timeout_sec=0.01)
    node.publish_zero()
    executor.spin_once(timeout_sec=0.1)
    with open(output, 'w', newline='') as stream:
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow(['global_scale', 'horizontal_scale', 'vertical_scale',
                         'applied_fz', 'applied_tz'])
        writer.writerow([node.latest.get('global_scale'),
                         node.latest.get('horizontal_scale'),
                         node.latest.get('vertical_scale'),
                         node.latest.get('applied_fz'),
                         node.latest.get('applied_tz')])
    print(node.latest, flush=True)
    executor.remove_node(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
