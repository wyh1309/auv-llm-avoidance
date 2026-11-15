#!/usr/bin/env python3

import argparse
import csv
import time
from pathlib import Path
from typing import Optional

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu


class ImuOdomCompare(Node):
    def __init__(self, duration: float, output: Path) -> None:
        super().__init__("imu_odom_compare")
        self.duration = duration
        self.output = output
        self.start_stamp_ns: Optional[int] = None
        self.latest_imu: Optional[Imu] = None
        self.latest_odom: Optional[Odometry] = None
        self.pairs = 0
        self.done = False
        self.last_odom_stamp_ns: Optional[int] = None
        self.imu_count = 0
        self.odom_count = 0
        self.file = output.open("w", newline="")
        self.writer = csv.writer(self.file)
        self.writer.writerow([
            "t", "imu_wx", "imu_wy", "imu_wz", "odom_wx", "odom_wy", "odom_wz",
            "diff_x", "diff_y", "diff_z",
        ])
        self.imu_sub = self.create_subscription(Imu, "/imu/data", self.on_imu, 20)
        self.odom_sub = self.create_subscription(Odometry, "/odom", self.on_odom, 20)
        self.get_logger().info(f"Comparing IMU and odom for {duration:.1f} s")

    @staticmethod
    def stamp_ns(msg) -> int:
        return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec

    def on_imu(self, msg: Imu) -> None:
        self.latest_imu = msg
        self.imu_count += 1
        self.try_pair(msg)

    def on_odom(self, msg: Odometry) -> None:
        self.latest_odom = msg
        self.odom_count += 1
        self.try_pair(msg)

    def try_pair(self, msg) -> None:
        if self.latest_imu is None or self.latest_odom is None:
            return
        stamp_ns = self.stamp_ns(msg)
        if self.start_stamp_ns is None:
            self.start_stamp_ns = stamp_ns
        if stamp_ns - self.start_stamp_ns > self.duration * 1_000_000_000:
            return
        imu_stamp = self.stamp_ns(self.latest_imu)
        odom_stamp = self.stamp_ns(self.latest_odom)
        if abs(imu_stamp - odom_stamp) > 15_000_000:
            return
        if self.last_odom_stamp_ns == odom_stamp:
            return
        imu_rate = self.latest_imu.angular_velocity
        odom_rate = self.latest_odom.twist.twist.angular
        t = (max(imu_stamp, odom_stamp) - self.start_stamp_ns) / 1e9
        self.writer.writerow([
            t, imu_rate.x, imu_rate.y, imu_rate.z,
            odom_rate.x, odom_rate.y, odom_rate.z,
            imu_rate.x - odom_rate.x, imu_rate.y - odom_rate.y,
            imu_rate.z - odom_rate.z,
        ])
        self.file.flush()
        self.pairs += 1
        self.last_odom_stamp_ns = odom_stamp
        if t >= self.duration:
            self.done = True

    def close(self) -> None:
        self.file.close()


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, default=5.0)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    args.out.parent.mkdir(parents=True, exist_ok=True)

    rclpy.init()
    node = ImuOdomCompare(args.duration, args.out)
    wall_deadline = time.monotonic() + max(12.0, args.duration * 3.0)
    try:
        while rclpy.ok() and not node.done and time.monotonic() < wall_deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.get_logger().info(
            f"imu_samples={node.imu_count} odom_samples={node.odom_count} pairs={node.pairs}"
        )
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
