#!/usr/bin/env python3

import argparse
import csv
import math
from pathlib import Path
from typing import Optional

import rclpy
from rcl_interfaces.msg import Parameter as ParameterMsg
from rcl_interfaces.msg import ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Float64MultiArray


CSV_COLUMNS = ["t", "yaw", "pitch", "roll", "r_x", "r_y", "r_z", "z", "v_z"]
RAW_COLUMNS = [
    "t", "stamp_sec", "stamp_nanosec", "x", "y", "z",
    "qx", "qy", "qz", "qw", "vx", "vy", "vz", "wx", "wy", "wz",
]
STATE_COLUMNS = [
    "t", "yaw_target", "yaw_est", "r_raw", "r_filtered", "tau_z_cmd",
    "tau_z_applied", "force_z_cmd", "force_z_applied", "z_est",
    "saturation_scale", "mode", "actual_dt",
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
    def __init__(self, output: Path, duration: float, axis: Optional[str] = None,
                 amplitude: Optional[float] = None, baseline: float = 0.0,
                 step_after: float = 2.0) -> None:
        super().__init__("step_logger")
        self.output = output
        self.duration = duration
        self.first_stamp_ns: Optional[int] = None
        self.done = False
        self.rows = 0
        self.axis = axis
        self.amplitude = amplitude
        self.baseline = baseline
        self.step_after = step_after
        self.sim_start: Optional[float] = None
        self.last_sim_time: Optional[float] = None
        self.step_sent = False
        self.step_requested = False
        self.state_rows = []
        self.state_mode = axis == "yaw"

        self.output.parent.mkdir(parents=True, exist_ok=True)
        odom_path = self.output.with_name(self.output.stem + ".odom.csv") if self.state_mode else self.output
        raw_path = odom_path.with_suffix(".raw.csv")
        self.file = odom_path.open("w", newline="")
        self.raw_file = raw_path.open("w", newline="")
        self.writer = csv.writer(self.file)
        self.raw_writer = csv.writer(self.raw_file)
        if self.state_mode:
            self.state_file = self.output.open("w", newline="")
            self.state_writer = csv.writer(self.state_file, lineterminator="\n")
            self.state_writer.writerow(STATE_COLUMNS)
        else:
            self.state_file = None
            self.state_writer = None
        self.writer.writerow(CSV_COLUMNS)
        self.raw_writer.writerow(RAW_COLUMNS)
        self.file.flush()
        self.raw_file.flush()

        self.odom_sub = self.create_subscription(
            Odometry, "/odom", self.on_odom, 10
        )
        self.clock_sub = self.create_subscription(Clock, "/clock", self.on_clock, 20)
        self.state_sub = self.create_subscription(
            Float64MultiArray, "/controller_state", self.on_state, 20)
        self.parameter_client = self.create_client(
            SetParameters, "/depth_attitude_controller/set_parameters")
        self.get_logger().info(
            f"Logging /odom header.stamp for {duration:.3f} s to {self.output}"
        )

    def on_clock(self, msg: Clock) -> None:
        current = msg.clock.sec + msg.clock.nanosec * 1e-9
        self.last_sim_time = current
        if self.sim_start is None:
            self.sim_start = current
            if self.axis and self.baseline != 0.0:
                self.send_target(self.baseline)
        if (self.axis and not self.step_requested and
                current - self.sim_start >= self.step_after):
            self.step_requested = True
            self.send_step()

    def send_step(self) -> None:
        if not self.parameter_client.wait_for_service(timeout_sec=0.1):
            self.get_logger().warning("controller parameter service not ready")
            return
        self.send_target(self.baseline + float(self.amplitude))

    def send_target(self, target: float) -> None:
        parameter_name = {
            "yaw": "desired_yaw", "pitch": "desired_pitch",
            "roll": "desired_roll", "depth": "desired_z",
        }[self.axis]
        value = ParameterValue(type=ParameterType.PARAMETER_DOUBLE,
                               double_value=float(target))
        request = SetParameters.Request()
        request.parameters = [ParameterMsg(name=parameter_name, value=value)]
        future = self.parameter_client.call_async(request)
        future.add_done_callback(
            lambda result, name=parameter_name, commanded=target:
            self.step_response(result, name, commanded))

    def step_response(self, future, name: str, target: float) -> None:
        try:
            response = future.result()
            self.step_sent = bool(response.results and response.results[0].successful)
            if self.step_sent:
                self.get_logger().info(f"accepted {name}={target:.6f}")
            else:
                self.get_logger().error("controller rejected requested step")
        except Exception as exc:
            self.get_logger().error(f"parameter step failed: {exc}")

    def on_state(self, msg: Float64MultiArray) -> None:
        if self.state_writer is None or len(msg.data) != 14 or self.sim_start is None:
            return
        t = self.last_sim_time - self.sim_start
        row = [t, msg.data[0], msg.data[1], msg.data[3], msg.data[4], msg.data[5],
               msg.data[6], msg.data[7], msg.data[8], msg.data[11], msg.data[9],
               msg.data[10], msg.data[13]]
        self.state_rows.append(row)
        self.state_writer.writerow(row)
        self.state_file.flush()
        if t >= self.duration:
            self.done = True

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
        if self.state_file is not None:
            self.state_file.close()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Record /odom at message header timestamps"
    )
    parser.add_argument("--axis", choices=["yaw", "pitch", "roll", "depth"])
    parser.add_argument("--amp", type=float)
    parser.add_argument("--baseline", type=float, default=0.0)
    parser.add_argument("--step-after", type=float, default=2.0)
    parser.add_argument("--duration", type=float, default=15.0)
    parser.add_argument("--out", type=Path, required=True)
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    if (args.axis is None) != (args.amp is None):
        raise SystemExit("--axis and --amp must be supplied together")
    rclpy.init()
    node = StepLogger(args.out, args.duration, args.axis, args.amp,
                      args.baseline, args.step_after)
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
