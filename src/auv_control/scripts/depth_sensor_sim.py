#!/usr/bin/env python3
"""Simulate a pressure depth sensor from odometry truth with noise and bandwidth."""
import math
import random

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import FluidPressure


class DepthSensorSim(Node):
    def __init__(self):
        super().__init__('depth_sensor_sim')
        self.noise_stddev = self.declare_parameter('noise_stddev_m', 0.01).value
        self.bias = self.declare_parameter('bias_m', 0.0).value
        self.bandwidth = self.declare_parameter('bandwidth_hz', 5.0).value
        self.density = self.declare_parameter('water_density', 1000.0).value
        self.gravity = self.declare_parameter('gravity', 9.81).value
        self.surface_z = self.declare_parameter('surface_z', 1.2).value
        self.atmospheric_pressure = self.declare_parameter(
            'atmospheric_pressure', 101325.0).value
        seed = self.declare_parameter('random_seed', 9).value
        self.random = random.Random(seed)
        self.last_stamp = None
        self.filtered_z = None
        self.publisher = self.create_publisher(FluidPressure, '/depth_sensor', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 20)

    def on_odom(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        measured_z = (msg.pose.pose.position.z + self.bias +
                      self.random.gauss(0.0, self.noise_stddev))
        if self.filtered_z is None or self.last_stamp is None:
            self.filtered_z = measured_z
        else:
            dt = max(0.0, stamp - self.last_stamp)
            alpha = 1.0 - math.exp(-2.0 * math.pi * self.bandwidth * dt)
            self.filtered_z += alpha * (measured_z - self.filtered_z)
        self.last_stamp = stamp

        pressure = self.atmospheric_pressure + self.density * self.gravity * (
            self.surface_z - self.filtered_z)
        out = FluidPressure()
        out.header = msg.header
        out.header.frame_id = 'base_link'
        out.fluid_pressure = pressure
        out.variance = (self.density * self.gravity * self.noise_stddev) ** 2
        self.publisher.publish(out)


def main():
    rclpy.init()
    node = DepthSensorSim()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
