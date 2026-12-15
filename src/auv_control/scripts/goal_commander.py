#!/usr/bin/env python3
"""Publish a body-frame velocity command toward a fixed world-frame goal."""

import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Float64


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value, limit):
    return max(-limit, min(limit, value))


class GoalCommander(Node):
    def __init__(self):
        super().__init__(
            'goal_commander',
            parameter_overrides=[Parameter('use_sim_time', value=True)],
        )
        goal_x = self.declare_parameter('goal_x', Parameter.Type.DOUBLE).value
        goal_y = self.declare_parameter('goal_y', Parameter.Type.DOUBLE).value
        if goal_x is None or goal_y is None:
            raise ValueError('goal_x and goal_y must be provided')

        self.goal_x = float(goal_x)
        self.goal_y = float(goal_y)
        self.cruise_speed = float(self.declare_parameter('cruise_speed', 0.3).value)
        self.goal_tol = float(self.declare_parameter('goal_tol', 0.3).value)
        self.k_yaw = float(self.declare_parameter('k_yaw', 1.0).value)
        self.wz_max_task = float(self.declare_parameter('wz_max_task', 0.3).value)
        values = (self.goal_x, self.goal_y, self.cruise_speed, self.goal_tol,
                  self.k_yaw, self.wz_max_task)
        if not all(math.isfinite(value) for value in values):
            raise ValueError('goal commander parameters must be finite')
        if self.cruise_speed < 0.0 or self.goal_tol <= 0.0 or self.wz_max_task < 0.0:
            raise ValueError('cruise_speed and wz_max_task must be nonnegative; goal_tol must be positive')

        self.pose = None
        self.done = False
        self.done_logged = False
        self.first_tick_logged = False
        self.command_pub = self.create_publisher(Twist, '/goal_cmd_vel', 10)
        self.heading_error_pub = self.create_publisher(Float64, '/goal_heading_error', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.timer = self.create_timer(0.1, self.publish_command, clock=self.get_clock())

    def on_odom(self, msg):
        position = msg.pose.pose.position
        orientation = msg.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
            1.0 - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z),
        )
        self.pose = (position.x, position.y, yaw)

    def publish_command(self):
        if not self.first_tick_logged:
            self.get_logger().info(f'first tick at sim time {self.get_clock().now().nanoseconds * 1e-9:.3f} s')
            self.first_tick_logged = True
        command = Twist()
        heading_error = Float64()
        if self.pose is not None and not self.done:
            x, y, yaw = self.pose
            dx = self.goal_x - x
            dy = self.goal_y - y
            if math.hypot(dx, dy) < self.goal_tol:
                self.done = True
                if not self.done_logged:
                    self.get_logger().info('done: goal entered tolerance')
                    self.done_logged = True
            else:
                e_psi = wrap_angle(math.atan2(dy, dx) - yaw)
                command.linear.x = self.cruise_speed * max(math.cos(e_psi), 0.0)
                command.angular.z = clamp(self.k_yaw * e_psi, self.wz_max_task)
                heading_error.data = e_psi
        self.heading_error_pub.publish(heading_error)
        self.command_pub.publish(command)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = GoalCommander()
        rclpy.spin(node)
    except (ValueError, TypeError) as error:
        rclpy.logging.get_logger('goal_commander').fatal(str(error))
        return 2
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
