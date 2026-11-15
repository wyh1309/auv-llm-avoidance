#!/usr/bin/env python3

import argparse
import csv
import math
from pathlib import Path
from typing import Optional

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node


CSV_COLUMNS = ["t", "yaw", "pitch", "roll", "r_x", "r_y", "r_z", "z", "v_z"]
RAW_COLUMNS = [
    "t", "stamp_sec", "stamp_nanosec", "x", "y", "z",
    "qx", "qy", "qz", "qw", "vx", "vy", "vz", "wx", "wy", "wz",
]


def rpy_from_quaternion(x: float, y: float, z: float, w: float):
    sin_roll = 2.0 * (w * x + y * z)
    cos_roll = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sin_roll, cos_roll)

    sin_pitch = 2.0 * (w * y - z * x)
    pitch = math.asin(max(-1.0, min(1.0, sin_pitch)))

    sin_yaw = 2.0 * (w * z + x * y)
    cos_yaw = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(sin_yaw, cos_yaw)
    return yaw, pitch, roll


class StepLogger(Node):
    def __init__(self, output: Path, duration: float) -> None:
        super().__init__("step_logger")
        self.output = output
        self.duration = duration
        self.first_stamp_ns: Optional[int] = None
        self.done = False
        self.rows = 0

        self.output.parent.mkdir(parents=True, exist_ok=True)
        self.file = self.output.open("w", newline="")
        self.raw_file = self.output.with_suffix(".raw.csv").open("w", newline="")
        self.writer = csv.writer(self.file)
        self.raw_writer = csv.writer(self.raw_file)
        self.writer.writerow(CSV_COLUMNS)
        self.raw_writer.writerow(RAW_COLUMNS)
        self.file.flush()
        self.raw_file.flush()

        self.odom_sub = self.create_subscription(
            Odometry, "/odom", self.on_odom, 10
        )
        self.get_logger().info(
            f"Logging /odom header.stamp for {duration:.3f} s to {self.output}"
        )

    def on_odom(self, msg: Odometry) -> None:
        stamp = msg.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if self.first_stamp_ns is None:
            self.first_stamp_ns = stamp_ns
        t = (stamp_ns - self.first_stamp_ns) / 1_000_000_000.0

        pose = msg.pose.pose
        twist = msg.twist.twist
        yaw, pitch, roll = rpy_from_quaternion(
            pose.orientation.x, pose.orientation.y,
            pose.orientation.z, pose.orientation.w,
        )
        row = [
            t, yaw, pitch, roll,
            twist.angular.x, twist.angular.y, twist.angular.z,
            pose.position.z, twist.linear.z,
        ]
        raw_row = [
            t, stamp.sec, stamp.nanosec,
            pose.position.x, pose.position.y, pose.position.z,
            pose.orientation.x, pose.orientation.y,
            pose.orientation.z, pose.orientation.w,
            twist.linear.x, twist.linear.y, twist.linear.z,
            twist.angular.x, twist.angular.y, twist.angular.z,
        ]
        self.writer.writerow(row)
        self.raw_writer.writerow(raw_row)
        self.file.flush()
        self.raw_file.flush()
        self.rows += 1
        if t >= self.duration:
            self.done = True

    def close(self) -> None:
        self.file.close()
        self.raw_file.close()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Record /odom at message header timestamps"
    )
    parser.add_argument("--axis", choices=["yaw", "pitch", "roll", "depth"])
    parser.add_argument("--amp", type=float)
    parser.add_argument("--duration", type=float, default=15.0)
    parser.add_argument("--out", type=Path, required=True)
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    rclpy.init()
    node = StepLogger(args.out, args.duration)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
