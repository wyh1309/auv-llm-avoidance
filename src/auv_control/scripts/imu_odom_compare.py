#!/usr/bin/env python3

import argparse
import csv
import math
import time
from pathlib import Path
from typing import Optional, Tuple

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu


Quaternion = Tuple[float, float, float, float]
Vector3 = Tuple[float, float, float]


def normalize(q: Quaternion) -> Quaternion:
    norm = math.sqrt(sum(value * value for value in q))
    if norm <= 1e-12:
        raise ValueError("received a zero-length odom quaternion")
    return tuple(value / norm for value in q)  # type: ignore[return-value]


def conjugate(q: Quaternion) -> Quaternion:
    w, x, y, z = q
    return w, -x, -y, -z


def multiply(lhs: Quaternion, rhs: Quaternion) -> Quaternion:
    lw, lx, ly, lz = lhs
    rw, rx, ry, rz = rhs
    return (
        lw * rw - lx * rx - ly * ry - lz * rz,
        lw * rx + lx * rw + ly * rz - lz * ry,
        lw * ry - lx * rz + ly * rw + lz * rx,
        lw * rz + lx * ry - ly * rx + lz * rw,
    )


def rpy_from_quaternion(q: Quaternion) -> Tuple[float, float, float]:
    w, x, y, z = q
    sin_roll = 2.0 * (w * x + y * z)
    cos_roll = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sin_roll, cos_roll)

    sin_pitch = 2.0 * (w * y - z * x)
    pitch = math.asin(max(-1.0, min(1.0, sin_pitch)))

    sin_yaw = 2.0 * (w * z + x * y)
    cos_yaw = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(sin_yaw, cos_yaw)
    return yaw, pitch, roll


def angular_rate_from_quaternions(
    previous: Quaternion, current: Quaternion, dt: float
) -> Tuple[Vector3, Vector3]:
    # geometry_msgs stores (x, y, z, w).  The formulas use q=(w,x,y,z),
    # where q represents body -> world; vec(.) is the last three components.
    # q*=(w,-x,-y,-z).  qdot is the finite-difference instantaneous rate.
    qdot = tuple((now - old) / dt for old, now in zip(previous, current))
    body_quat = multiply(conjugate(previous), qdot)  # 2*vec(q* ⊗ qdot)
    world_quat = multiply(qdot, conjugate(previous))  # 2*vec(qdot ⊗ q*)
    return (
        2.0 * body_quat[1],
        2.0 * body_quat[2],
        2.0 * body_quat[3],
    ), (
        2.0 * world_quat[1],
        2.0 * world_quat[2],
        2.0 * world_quat[3],
    )


class ImuOdomCompare(Node):
    def __init__(self, duration: float, output: Path) -> None:
        super().__init__("imu_odom_compare")
        self.duration = duration
        self.output = output
        self.start_stamp_ns: Optional[int] = None
        self.latest_imu: Optional[Imu] = None
        self.previous_odom: Optional[Tuple[int, Quaternion]] = None
        self.done = False
        self.imu_count = 0
        self.odom_count = 0
        self.rows = 0
        self.file = output.open("w", newline="")
        self.writer = csv.writer(self.file)
        self.writer.writerow([
            "t", "yaw", "pitch", "roll",
            "r_odom_x", "r_odom_y", "r_odom_z",
            "w_body_x", "w_body_y", "w_body_z",
            "w_world_x", "w_world_y", "w_world_z",
            "d_body_x", "d_body_y", "d_body_z",
            "d_world_x", "d_world_y", "d_world_z",
            "r_imu_x", "r_imu_y", "r_imu_z",
        ])
        self.imu_sub = self.create_subscription(Imu, "/imu/data", self.on_imu, 20)
        self.odom_sub = self.create_subscription(Odometry, "/odom", self.on_odom, 20)
        self.get_logger().info(f"Comparing odom twist with quaternion rates for {duration:.1f} s")

    @staticmethod
    def stamp_ns(msg) -> int:
        return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec

    def on_imu(self, msg: Imu) -> None:
        self.latest_imu = msg
        self.imu_count += 1

    def on_odom(self, msg: Odometry) -> None:
        stamp_ns = self.stamp_ns(msg)
        if self.start_stamp_ns is None:
            self.start_stamp_ns = stamp_ns
        t = (stamp_ns - self.start_stamp_ns) / 1e9
        self.odom_count += 1

        # Normalize every frame before using it.  Align q and -q before the
        # subtraction: both encode the same rotation, but an unaligned pair
        # would create the false rate 2/dt (about 100 rad/s at 50 Hz).
        raw_q = (
            msg.pose.pose.orientation.w,
            msg.pose.pose.orientation.x,
            msg.pose.pose.orientation.y,
            msg.pose.pose.orientation.z,
        )
        try:
            current_q = normalize(raw_q)
        except ValueError as exc:
            self.get_logger().warning(str(exc))
            return

        if self.previous_odom is None:
            self.previous_odom = (stamp_ns, current_q)
        else:
            previous_stamp_ns, previous_q = self.previous_odom
            if sum(old * now for old, now in zip(previous_q, current_q)) < 0.0:
                current_q = tuple(-value for value in current_q)  # type: ignore[assignment]
            dt = (stamp_ns - previous_stamp_ns) / 1e9
            if dt > 0.0:
                w_body, w_world = angular_rate_from_quaternions(previous_q, current_q, dt)
                rpy = rpy_from_quaternion(current_q)
                odom_rate = msg.twist.twist.angular
                r_odom = (odom_rate.x, odom_rate.y, odom_rate.z)

                r_imu = ("", "", "")
                if self.latest_imu is not None:
                    imu_stamp_ns = self.stamp_ns(self.latest_imu)
                    if abs(imu_stamp_ns - stamp_ns) <= 15_000_000:
                        imu_rate = self.latest_imu.angular_velocity
                        r_imu = (imu_rate.x, imu_rate.y, imu_rate.z)

                d_body = tuple(odom - estimate for odom, estimate in zip(r_odom, w_body))
                d_world = tuple(odom - estimate for odom, estimate in zip(r_odom, w_world))
                self.writer.writerow([
                    t, rpy[0], rpy[1], rpy[2],
                    *r_odom, *w_body, *w_world, *d_body, *d_world, *r_imu,
                ])
                self.file.flush()
                self.rows += 1
            self.previous_odom = (stamp_ns, current_q)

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
            f"imu_samples={node.imu_count} odom_samples={node.odom_count} rows={node.rows}"
        )
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
