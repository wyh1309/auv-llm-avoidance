#!/usr/bin/env python3
"""Serially measure T10c surge, zero-command recovery, and yaw-rate control."""
import argparse
import csv
import math
import os
import re
import signal
import statistics
import subprocess
import tempfile
import time
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Parameter as ParameterMsg, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Float64MultiArray

ROOT = Path(__file__).resolve().parents[3]
if not (ROOT / 'src' / 'auv_control').is_dir():
    ROOT = Path(os.environ.get('AUV_WS_ROOT', '/home/yihan/auv_ws'))
STATE_FIELDS = ['desired_yaw','yaw_est','yaw_error','r_raw','r_filtered','tau_z_cmd',
                'tau_z_applied','force_z_cmd','force_z_applied','saturation_scale',
                'mode','z_est','cloud_admit','actual_dt','vx_cmd','vx_meas',
                'vy_cmd','vy_meas','wz_cmd','wz_meas','cmd_clamped',
                'roll','pitch','tau_x_cmd','tau_y_cmd','tau_x_applied','tau_y_applied',
                'p_body_filtered','q_body_filtered']

class T10cRecorder(Node):
    def __init__(self, yaw_settle_duration, a_duration, zero_duration, b_duration):
        super().__init__('t10c_recorder')
        self.yaw_settle_duration = yaw_settle_duration
        self.a_duration, self.zero_duration, self.b_duration = a_duration, zero_duration, b_duration
        self.sim = None; self.start = None; self.phase = 'A2_yaw_settle'; self.rows = []
        self.param_future = None
        self.latest_odom = None; self.latest_state = None; self.mode_ack = []
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.param_client = self.create_client(SetParameters, '/depth_attitude_controller/set_parameters')
        self.create_subscription(Clock, '/clock', self.on_clock, 20)
        self.create_subscription(Odometry, '/odom', self.on_odom, 50)
        self.create_subscription(Float64MultiArray, '/controller_state', self.on_state, 50)
        self.create_timer(0.02, self.tick)

    def on_clock(self, msg):
        self.sim = msg.clock.sec + msg.clock.nanosec * 1e-9
        if self.start is None: self.start = self.sim

    def on_odom(self, msg):
        p, q, t = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        self.latest_odom = (msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9,
                            p.x, p.y, p.z, yaw,
                            t.linear.x, t.linear.y, t.linear.z,
                            t.angular.x, t.angular.y, t.angular.z)

    def on_state(self, msg):
        if len(msg.data) == 29: self.latest_state = list(msg.data)

    def request_param(self, name, value):
        if not self.param_client.wait_for_service(timeout_sec=0.2):
            raise RuntimeError('controller parameter service unavailable')
        pv = ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=value)
        req = SetParameters.Request(parameters=[ParameterMsg(name=name, value=pv)])
        self.param_future = self.param_client.call_async(req)

    def finish_param_request(self):
        if self.param_future is None or not self.param_future.done():
            return False
        result = self.param_future.result().results[0]
        if not result.successful:
            raise RuntimeError(f'yaw_mode rejected: {result.reason}')
        self.mode_ack.append('accepted yaw_mode=rate')
        self.param_future = None
        return True

    def command(self, vx=0.0, wz=0.0):
        msg = Twist(); msg.linear.x = float(vx); msg.angular.z = float(wz); self.cmd_pub.publish(msg)

    def tick(self):
        if self.sim is None or self.start is None or self.latest_odom is None or self.latest_state is None: return
        t = self.sim - self.start
        if self.phase == 'A2_yaw_settle':
            self.command(0.0, 0.0)
            if t >= self.yaw_settle_duration: self.phase = 'A_surge'
        elif self.phase == 'A_surge':
            self.command(0.3, 0.0)
            if t >= self.yaw_settle_duration + self.a_duration: self.phase = 'C_zero_after_surge'
        elif self.phase == 'C_zero_after_surge':
            self.command(0.0, 0.0)
            if t >= self.yaw_settle_duration + self.a_duration + self.zero_duration:
                self.request_param('yaw_mode', 'rate'); self.phase = 'switching_yaw_mode'
        elif self.phase == 'switching_yaw_mode':
            self.command(0.0, 0.0)
            if self.finish_param_request():
                self.phase = 'B_yaw_rate'
        elif self.phase == 'B_yaw_rate':
            self.command(0.0, 0.3)
            if t >= self.yaw_settle_duration + self.a_duration + self.zero_duration + self.b_duration: self.phase = 'done'
        if self.phase == 'done': self.command(0.0, 0.0)
        o, s = self.latest_odom, self.latest_state
        self.rows.append([t, self.phase, *o, *s])


class WzSweepRecorder(Node):
    def __init__(self, wz_cmd, vel_mode='velocity', ramp_yaw=False,
                 settle_duration=5.0, run_duration=40.0):
        super().__init__('t10c_wz_sweep_recorder')
        self.wz_cmd = float(wz_cmd)
        self.vel_mode = vel_mode
        self.ramp_yaw = ramp_yaw
        self.settle_duration = settle_duration
        self.run_duration = run_duration
        self.sim = None
        self.start = None
        self.turn_start = None
        self.last_yaw_update = -1.0
        self.phase = 'settling'
        self.rows = []
        self.param_future = None
        self.mode_ack = []
        self.latest_odom = None
        self.latest_state = None
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.param_client = self.create_client(SetParameters, '/depth_attitude_controller/set_parameters')
        self.create_subscription(Clock, '/clock', self.on_clock, 20)
        self.create_subscription(Odometry, '/odom', self.on_odom, 50)
        self.create_subscription(Float64MultiArray, '/controller_state', self.on_state, 50)
        self.create_timer(0.02, self.tick)

    def on_clock(self, msg):
        self.sim = msg.clock.sec + msg.clock.nanosec * 1e-9
        if self.start is None:
            self.start = self.sim

    def on_odom(self, msg):
        p, q, twist = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        self.latest_odom = (msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9,
                            p.x, p.y, p.z, yaw, twist.linear.x, twist.linear.y,
                            twist.linear.z, twist.angular.x, twist.angular.y, twist.angular.z)

    def on_state(self, msg):
        if len(msg.data) == 29:
            self.latest_state = list(msg.data)

    def command(self, wz=0.0):
        msg = Twist()
        msg.angular.z = float(wz)
        self.cmd_pub.publish(msg)

    def request_rate_mode(self):
        if not self.param_client.wait_for_service(timeout_sec=0.2):
            raise RuntimeError('controller parameter service unavailable')
        value = ParameterValue(type=ParameterType.PARAMETER_STRING, string_value='rate')
        request = SetParameters.Request(parameters=[ParameterMsg(name='yaw_mode', value=value)])
        self.param_future = self.param_client.call_async(request)

    def update_angle_target(self, target):
        if self.param_future is not None or not self.param_client.service_is_ready():
            return
        value = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(target))
        request = SetParameters.Request(parameters=[ParameterMsg(name='desired_yaw', value=value)])
        self.param_future = self.param_client.call_async(request)

    def tick(self):
        if self.sim is None or self.start is None or self.latest_odom is None or self.latest_state is None:
            return
        elapsed = self.sim - self.start
        if self.phase == 'settling':
            self.command(0.0)
            if elapsed >= self.settle_duration:
                if self.ramp_yaw:
                    self.turn_start = self.sim
                    self.phase = 'yaw_rate'
                else:
                    self.request_rate_mode()
                    self.phase = 'switching'
        elif self.phase == 'switching':
            self.command(0.0)
            if self.param_future is not None and self.param_future.done():
                result = self.param_future.result().results[0]
                if not result.successful:
                    raise RuntimeError(f'yaw_mode rejected: {result.reason}')
                self.mode_ack.append('accepted yaw_mode=rate')
                self.turn_start = self.sim
                self.phase = 'yaw_rate'
        elif self.phase == 'yaw_rate':
            if self.ramp_yaw:
                turn_elapsed = self.sim - self.turn_start
                target = math.atan2(math.sin(self.wz_cmd * turn_elapsed),
                                    math.cos(self.wz_cmd * turn_elapsed))
                if self.param_future is not None and self.param_future.done():
                    response = self.param_future.result()
                    if response.results and response.results[0].successful:
                        self.mode_ack.append(f'accepted desired_yaw={target:.6f}')
                    self.param_future = None
                if turn_elapsed - self.last_yaw_update >= 0.1:
                    self.update_angle_target(target)
                    self.last_yaw_update = turn_elapsed
                self.command(0.0)
            else:
                self.command(self.wz_cmd)
            if self.sim - self.turn_start >= self.run_duration:
                self.phase = 'done'
        if self.phase == 'done':
            self.command(0.0)
        t_turn = float('nan') if self.turn_start is None else self.sim - self.turn_start
        self.rows.append([t_turn, self.phase, *self.latest_odom, *self.latest_state])


POST_ROLL_FIELDS = [
    'sim_t', 'elapsed_s', 'phase', 'segment_s', 'vx_cmd', 'wz_cmd',
    'x_m', 'y_m', 'z_m', 'yaw_rad', 'vx_odom', 'vy_odom', 'vz_odom',
    'world_wx', 'world_wy', 'world_wz',
] + [f'ctrl_{field}' for field in STATE_FIELDS]


class PostRollBaselineRecorder(Node):
    def __init__(self, case):
        super().__init__('t10c_post_roll_baseline_recorder')
        self.case = case
        self.sim = None
        self.start = None
        self.segment_start = None
        self.phase = 'settling'
        self.rows = []
        self.latest_odom = None
        self.latest_state = None
        self.vx_cmd = 0.0
        self.wz_cmd = 0.0
        self.param_future = None
        self.mode_ack = []
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.param_client = self.create_client(
            SetParameters, '/depth_attitude_controller/set_parameters')
        self.create_subscription(Clock, '/clock', self.on_clock, 20)
        self.create_subscription(Odometry, '/odom', self.on_odom, 50)
        self.create_subscription(Float64MultiArray, '/controller_state', self.on_state, 50)
        self.create_timer(0.02, self.tick)

    def on_clock(self, msg):
        self.sim = msg.clock.sec + msg.clock.nanosec * 1e-9
        if self.start is None:
            self.start = self.sim

    def on_odom(self, msg):
        position, orientation = msg.pose.pose.position, msg.pose.pose.orientation
        twist = msg.twist.twist
        yaw = math.atan2(2 * (orientation.w * orientation.z + orientation.x * orientation.y),
                         1 - 2 * (orientation.y ** 2 + orientation.z ** 2))
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.latest_odom = {
            'stamp': stamp, 'x_m': position.x, 'y_m': position.y,
            'z_m': position.z, 'yaw_rad': yaw,
            'vx_odom': twist.linear.x, 'vy_odom': twist.linear.y,
            'vz_odom': twist.linear.z, 'world_wx': twist.angular.x,
            'world_wy': twist.angular.y, 'world_wz': twist.angular.z,
        }

    def on_state(self, msg):
        if len(msg.data) == 29:
            self.latest_state = list(msg.data)

    def publish_command(self, vx=0.0, wz=0.0):
        self.vx_cmd, self.wz_cmd = float(vx), float(wz)
        msg = Twist()
        msg.linear.x, msg.angular.z = self.vx_cmd, self.wz_cmd
        self.cmd_pub.publish(msg)

    def begin_segment(self):
        self.segment_start = self.sim
        self.phase = 'vx_step' if self.case in ('V', 'Z') else 'switching_yaw_mode'

    def request_rate_mode(self):
        if not self.param_client.wait_for_service(timeout_sec=0.2):
            raise RuntimeError('controller parameter service unavailable')
        value = ParameterValue(type=ParameterType.PARAMETER_STRING, string_value='rate')
        request = SetParameters.Request(parameters=[ParameterMsg(name='yaw_mode', value=value)])
        self.param_future = self.param_client.call_async(request)

    def tick(self):
        if self.sim is None or self.start is None or self.latest_odom is None or \
                self.latest_state is None:
            return
        elapsed = self.sim - self.start
        if self.phase == 'settling':
            self.publish_command()
            if elapsed >= 5.0:
                if self.case == 'W':
                    self.request_rate_mode()
                    self.phase = 'switching_yaw_mode'
                else:
                    self.begin_segment()
        elif self.phase == 'switching_yaw_mode':
            self.publish_command()
            if self.param_future is not None and self.param_future.done():
                result = self.param_future.result().results[0]
                if not result.successful:
                    raise RuntimeError(f'yaw_mode=rate rejected: {result.reason}')
                self.mode_ack.append('accepted yaw_mode=rate')
                self.param_future = None
                self.segment_start = self.sim
                self.phase = 'wz_step'
        elif self.phase == 'vx_step':
            self.publish_command(vx=0.3)
            duration = 30.0 if self.case == 'V' else 15.0
            if self.sim - self.segment_start >= duration:
                if self.case == 'V':
                    self.phase = 'done'
                else:
                    self.segment_start = self.sim
                    self.phase = 'vx_zero'
        elif self.phase == 'vx_zero':
            self.publish_command()
            if self.sim - self.segment_start >= 20.0:
                self.phase = 'done'
        elif self.phase == 'wz_step':
            self.publish_command(wz=0.3)
            if self.sim - self.segment_start >= 40.0:
                self.phase = 'done'
        if self.phase == 'done':
            self.publish_command()

        segment_s = '' if self.segment_start is None else self.sim - self.segment_start
        state = dict(zip(STATE_FIELDS, self.latest_state))
        row = {
            'sim_t': self.latest_odom['stamp'], 'elapsed_s': elapsed,
            'phase': self.phase, 'segment_s': segment_s,
            'vx_cmd': self.vx_cmd, 'wz_cmd': self.wz_cmd,
            **{key: self.latest_odom[key] for key in (
                'x_m', 'y_m', 'z_m', 'yaw_rad', 'vx_odom', 'vy_odom', 'vz_odom',
                'world_wx', 'world_wy', 'world_wz')},
            **{f'ctrl_{key}': value for key, value in state.items()},
        }
        self.rows.append(row)


class ManeuverRecorder(Node):
    SPIRAL_LEVELS = (0.3, 0.0, -0.3, 0.0, 0.3)

    def __init__(self, maneuver, fixed_wz=None, duration_s=40.0):
        super().__init__('t10d_maneuver_recorder')
        self.maneuver = maneuver
        self.fixed_wz = fixed_wz
        self.duration_s = duration_s
        self.sim = None
        self.start = None
        self.phase = 'running'
        self.rows = []
        self.latest_odom = None
        self.latest_state = None
        self.latest_angles_deg = None
        self.latest_pitch_diag = None
        self.desired_z_commanded = -8.0
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.param_client = self.create_client(SetParameters, '/depth_attitude_controller/set_parameters')
        self.param_future = None
        self.mode_ack = []
        self.prev_yaw = None
        self.yaw_unwrapped = 0.0
        self.turn_start_yaw = None
        self.turn_start_time = None
        self.switch_count = 0
        self.switch_yaw = None
        self.switch_direction = 1
        self.extremum_yaw = None
        self.final_switch_time = None
        self.last_param_value = None
        self.last_param_time = -1.0
        self.create_subscription(Clock, '/clock', self.on_clock, 20)
        self.create_subscription(Odometry, '/odom', self.on_odom, 50)
        self.create_subscription(Float64MultiArray, '/controller_state', self.on_state, 50)
        self.create_subscription(Float64MultiArray, '/pitch_pid_diagnostics', self.on_pitch_diag, 50)
        self.create_timer(0.02, self.tick)

    def on_clock(self, msg):
        self.sim = msg.clock.sec + msg.clock.nanosec * 1e-9

    def on_odom(self, msg):
        p, q, twist = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if self.prev_yaw is not None:
            self.yaw_unwrapped += math.atan2(math.sin(yaw - self.prev_yaw), math.cos(yaw - self.prev_yaw))
        self.prev_yaw = yaw
        roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
        self.latest_angles_deg = (math.degrees(roll), math.degrees(pitch))
        self.latest_odom = (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
                            p.x, p.y, p.z, yaw, twist.linear.x, twist.linear.y,
                            twist.linear.z, twist.angular.x, twist.angular.y, twist.angular.z)

    def on_state(self, msg):
        if len(msg.data) == 29:
            self.latest_state = list(msg.data)

    def on_pitch_diag(self, msg):
        if len(msg.data) == 4:
            self.latest_pitch_diag = list(msg.data)

    def command(self, vx=0.0, wz=0.0):
        msg = Twist()
        msg.linear.x = float(vx)
        msg.angular.z = float(wz)
        self.cmd_pub.publish(msg)

    def set_parameter(self, name, value):
        if self.param_future is not None or not self.param_client.service_is_ready():
            return
        if name == 'desired_z':
            pv = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(value))
        else:
            pv = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(value))
        req = SetParameters.Request(parameters=[ParameterMsg(name=name, value=pv)])
        self.param_future = self.param_client.call_async(req)
        self.last_param_value = (name, float(value))

    def service_result(self):
        if self.param_future is None or not self.param_future.done():
            return
        result = self.param_future.result().results[0]
        if not result.successful:
            raise RuntimeError(f'parameter update rejected: {result.reason}')
        if self.last_param_value[0] == 'desired_z':
            self.desired_z_commanded = self.last_param_value[1]
        self.mode_ack.append(f'accepted {self.last_param_value[0]}={self.last_param_value[1]:.6f}')
        self.param_future = None

    def tick(self):
        if (self.sim is None or self.latest_odom is None or self.latest_state is None or
                (self.maneuver == 'M5' and self.latest_pitch_diag is None)):
            return
        if self.start is None:
            self.start = self.sim
        t = self.sim - self.start
        self.service_result()
        p_rate, q_rate, r_rate = (float(self.latest_state[i]) for i in (27, 28, 19))
        vx, z = float(self.latest_odom[5]), float(self.latest_odom[3])
        wz_cmd = 0.0
        vx_cmd = 0.3

        if self.fixed_wz is not None:
            wz_cmd = self.fixed_wz
            if t >= self.duration_s:
                self.phase = 'done'
        elif self.maneuver in ('M1', 'M4'):
            if self.turn_start_time is None:
                self.turn_start_time = t
                self.turn_start_yaw = self.yaw_unwrapped
            turned = abs(self.yaw_unwrapped - self.turn_start_yaw)
            if self.phase == 'running' and t >= 40.0 and turned >= math.radians(400):
                if self.maneuver == 'M1':
                    self.phase = 'done'
                else:
                    self.phase = 'pull_out'
                    self.turn_start_time = t
            if self.phase == 'running' and t >= 60.0:
                self.phase = 'done'
            if self.phase == 'running':
                wz_cmd = 0.3
            elif self.phase == 'pull_out':
                wz_cmd = 0.0
                if t - self.turn_start_time >= 10.0:
                    self.phase = 'done'
        elif self.maneuver == 'M2':
            if self.switch_yaw is None:
                self.switch_yaw = self.yaw_unwrapped
                self.switch_direction = 1
            target = self.switch_yaw + self.switch_direction * math.radians(20)
            if self.switch_count < 5 and self.switch_direction * (self.yaw_unwrapped - target) >= 0.0:
                self.switch_count += 1
                self.switch_yaw = target
                self.switch_direction *= -1
                if self.switch_count >= 5:
                    self.final_switch_time = t
                    self.phase = 'final_leg'
            if t >= 60.0:
                self.phase = 'done'
            if self.phase != 'done':
                wz_cmd = 0.3 * self.switch_direction
            if self.phase == 'final_leg' and self.final_switch_time is not None and t - self.final_switch_time >= 2.0:
                self.phase = 'done'
        elif self.maneuver == 'M3':
            index = min(int(t // 15.0), len(self.SPIRAL_LEVELS) - 1)
            wz_cmd = self.SPIRAL_LEVELS[index]
            if t >= 75.0:
                self.phase = 'done'
        elif self.maneuver == 'M5':
            wz_cmd = 0.2
            desired_z = -8.0 - 0.05 * min(t, 30.0)
            if t - self.last_param_time >= 0.2 and self.param_future is None:
                self.set_parameter('desired_z', desired_z)
                self.last_param_time = t
            if t >= 30.0:
                self.phase = 'done'
        if self.maneuver == 'M4' and self.phase == 'pull_out' and t - self.turn_start_time >= 10.0:
            self.phase = 'done'

        self.command(vx_cmd, wz_cmd)
        if self.phase == 'done':
            self.command(0.0, 0.0)
        row_phase = self.phase
        diag = self.latest_pitch_diag or [self.sim, float('nan'), float('nan'), float('nan')]
        state = self.latest_state
        self.rows.append([
            t, row_phase, *self.latest_odom, *state,
            self.desired_z_commanded,
            *self.latest_angles_deg,
            float(diag[1]), float(diag[2]), float(diag[3])])


def linear_slope(points):
    if len(points) < 2:
        return float('nan')
    mx = statistics.mean(x for x, _ in points)
    my = statistics.mean(y for _, y in points)
    denom = sum((x - mx) ** 2 for x, _ in points)
    return sum((x - mx) * (y - my) for x, y in points) / denom if denom else float('nan')


def maneuver_metrics(maneuver, rows):
    valid = [row for row in rows if len(row) >= 42]
    times = [float(row[0]) for row in valid]
    p = [float(row[40]) for row in valid]
    q = [float(row[41]) for row in valid]
    r = [float(row[32]) for row in valid]
    z = [float(row[5]) for row in valid]
    sat = [float(row[22]) for row in valid]
    rms_points = []
    for i, ti in enumerate(times):
        j = i
        while j > 0 and times[j - 1] >= ti - 0.5:
            j -= 1
        if ti - times[j] >= 0.45:
            rms_points.append((ti, rms(p[j:i + 1])))
    growth = linear_slope([(t, math.log(v)) for t, v in rms_points if v > 0.0 and t <= 40.0])
    duration = times[-1] - times[0] if times else float('nan')
    result = {'maneuver': maneuver, 'rows': len(valid), 'duration_s': duration,
              'peak_abs_p': max(map(abs, p), default=float('nan')),
              'peak_abs_q': max(map(abs, q), default=float('nan')),
              'peak_abs_r': max(map(abs, r), default=float('nan')),
              'p_log_rms_growth_per_s': growth, 'growth_fit_window_s': min(40.0, duration),
              'z_min': min(z, default=float('nan')),
              'z_max': max(z, default=float('nan')), 'saturation_min': min(sat, default=float('nan'))}
    if maneuver in ('M1', 'M4'):
        turning = [row for row in valid if row[1] == 'running']
        turn_rates = [float(row[32]) for row in turning]
        result['r_steady_mean'] = statistics.mean(turn_rates[-150:]) if len(turn_rates) >= 150 else float('nan')
        if maneuver == 'M1':
            steady_rows = turning[-150:]
            radii = [math.hypot(float(row[7]), float(row[8])) / abs(float(row[32]))
                     for row in steady_rows if abs(float(row[32])) > 1e-6]
            result['turn_radius_mean_m'] = statistics.mean(radii) if radii else float('nan')
            yaw_change = sum(math.atan2(math.sin(float(b[6]) - float(a[6])),
                                        math.cos(float(b[6]) - float(a[6])))
                             for a, b in zip(valid, valid[1:]))
            result['turn_degrees'] = abs(yaw_change) * 180 / math.pi
        else:
            pull = [row for row in valid if row[1] == 'pull_out']
            pr = [float(row[32]) for row in pull]
            pt = [float(row[0]) for row in pull]
            t_decay = next((t - pt[0] for t, value in zip(pt, pr) if abs(value) < 0.02), float('nan')) if pt else float('nan')
            result.update({'pullout_time_to_0.02_s': t_decay,
                           'pullout_monotonic': all(abs(b) <= abs(a) + 1e-3 for a, b in zip(pr, pr[1:])),
                           'r_decay_tau_s': -1.0 / linear_slope([(t, math.log(abs(v))) for t, v in zip(pt, pr)
                                                                  if v != 0 and abs(v) >= 0.02])
                           if len([v for v in pr if v != 0 and abs(v) >= 0.02]) > 2 else float('nan')})
    elif maneuver == 'M2':
        # Switches are marked by sign changes in the commanded wz column.
        commands = [float(row[31]) for row in valid]
        switches = [i for i in range(1, len(commands)) if commands[i] * commands[i - 1] < 0]
        overshoots = []
        yaw_unwrapped = [float(valid[0][6])]
        for previous, current in zip(valid, valid[1:]):
            dyaw = math.atan2(math.sin(float(current[6]) - float(previous[6])),
                              math.cos(float(current[6]) - float(previous[6])))
            yaw_unwrapped.append(yaw_unwrapped[-1] + dyaw)
        for idx in switches:
            stop = next((j for j in range(idx + 1, len(commands)) if j in switches), len(commands))
            old_direction = 1.0 if commands[idx - 1] > 0.0 else -1.0
            switch_heading = yaw_unwrapped[idx]
            extremum = next((j for j in range(idx + 1, stop)
                             if old_direction * float(valid[j - 1][32]) >= 0.0 and
                             old_direction * float(valid[j][32]) < 0.0), None)
            if extremum is not None:
                overshoots.append(abs(yaw_unwrapped[extremum] - switch_heading))
        result.update({'switch_count': len(switches), 'overshoot_1_deg': math.degrees(overshoots[0]) if overshoots else float('nan'),
                       'overshoot_2_deg': math.degrees(overshoots[1]) if len(overshoots) > 1 else float('nan')})
    elif maneuver == 'M3':
        levels = []
        for idx, command in enumerate(ManeuverRecorder.SPIRAL_LEVELS):
            lo, hi = idx * 15.0, (idx + 1) * 15.0
            samples = [float(row[32]) for row in valid if lo <= float(row[0]) < hi and float(row[0]) >= hi - 3.0]
            levels.append((command, statistics.mean(samples) if samples else float('nan')))
        r03_gap = abs(levels[0][1] - levels[4][1])
        r0_gap = abs(levels[1][1] - levels[3][1])
        result.update({'r_by_wz_cmd': ';'.join(f'{cmd:.1f}:{rate:.6f}' for cmd, rate in levels),
                       'hysteresis_0.3': r03_gap, 'hysteresis_0.0': r0_gap,
                       'hysteresis_max': max(r03_gap, r0_gap)})
    elif maneuver == 'M5':
        tail = [row for row in valid if float(row[0]) >= 28.0]
        depth_error = statistics.mean(abs(float(row[5]) - (-8.0 - 0.05 * float(row[0]))) for row in tail) if tail else float('nan')
        ramp = [row for row in valid if 0.1 <= float(row[0]) <= 30.0 and abs(float(row[9])) < 1.0]
        descent_rate = [-float(row[9]) for row in ramp]
        settled = [(float(row[0]), -float(row[9]) - 0.05) for row in ramp if float(row[0]) >= 5.0]
        result['depth_error_last_2s_m'] = depth_error
        result['depth_rate_mean_m_s'] = statistics.mean(descent_rate) if descent_rate else float('nan')
        result['depth_rate_error_m_s'] = result['depth_rate_mean_m_s'] - 0.05
        result['depth_rate_error_slope_m_s2'] = linear_slope(settled)
        result['depth_rate_mean_5_30_m_s'] = statistics.mean(-float(row[9]) for row in ramp
                                                                if 5.0 <= float(row[0]) <= 30.0)
        result['depth_rate_pass'] = abs(result['depth_rate_error_m_s']) < 0.02
    result['saturation_pass'] = result['saturation_min'] >= 0.9
    if maneuver == 'M1':
        # Use wrapped yaw only for buckets; the maneuver's turn count uses the
        # unwrapped yaw accumulated by the recorder.
        heading_bins = []
        for bin_start in range(0, 360, 30):
            values = [abs(float(row[40])) for row in turning
                      if bin_start <= math.degrees(float(row[6]) % (2 * math.pi)) < bin_start + 30]
            heading_bins.append((bin_start, rms(values) if values else float('nan')))
        result['heading_rms_bins'] = ';'.join(
            f'{start}-{start + 30}:{value:.6f}' for start, value in heading_bins)
        # Rebuild continuous yaw from the wrapped CSV column and compare
        # per-revolution RMS envelopes. This is the primary boundedness check.
        turn_yaw = [float(turning[0][6])] if turning else []
        for previous, current in zip(turning, turning[1:]):
            delta = math.atan2(math.sin(float(current[6]) - float(previous[6])),
                               math.cos(float(current[6]) - float(previous[6])))
            turn_yaw.append(turn_yaw[-1] + delta)
        burst_peaks = []
        first_heading = turn_yaw[0] if turn_yaw else 0.0
        revolutions_with_burst = max(1, int((result['turn_degrees'] - 150.0) // 360.0) + 1)
        for revolution in range(revolutions_with_burst):
            lo = first_heading + revolution * 2 * math.pi
            burst_hi = lo + math.radians(240)
            burst_lo = lo + math.radians(150)
            values = [abs(float(row[40])) for row, heading in zip(turning, turn_yaw)
                      if burst_lo <= heading < burst_hi]
            if values:
                burst_peaks.append(max(values))
        result['burst_peak_by_revolution'] = ';'.join(f'{value:.6f}' for value in burst_peaks)
        result['burst_amplitude_ratio'] = (burst_peaks[-1] / burst_peaks[-2]
                                           if len(burst_peaks) >= 2 and burst_peaks[-2] > 0
                                           else float('nan'))
        result['verdict'] = 'PASS' if result['turn_degrees'] >= 400 and abs(result['r_steady_mean'] - 0.3) < 0.05 and result['peak_abs_p'] < 0.35 and growth <= 0 and result['saturation_pass'] else 'FAIL'
    elif maneuver == 'M2':
        result['verdict'] = 'PASS' if result['switch_count'] == 5 and result['overshoot_1_deg'] < 25 and result['overshoot_2_deg'] <= result['overshoot_1_deg'] and result['saturation_pass'] else 'FAIL'
    elif maneuver == 'M3':
        result['verdict'] = 'PASS' if result['hysteresis_max'] < 0.03 and result['saturation_pass'] else 'FAIL'
    elif maneuver == 'M4':
        result['verdict'] = 'PASS' if result['pullout_time_to_0.02_s'] <= 10 and result['pullout_monotonic'] and result['saturation_pass'] else 'FAIL'
    else:
        result['verdict'] = 'PASS' if result['depth_rate_pass'] and result['peak_abs_p'] < 0.35 and result['peak_abs_q'] < 0.35 and result['saturation_pass'] else 'FAIL'
    return result


def run_maneuver(args):
    output = args.out
    output.mkdir(parents=True, exist_ok=True)
    config = yaml.safe_load((ROOT / 'src/auv_control/config/controller.yaml').read_text())
    params = config['depth_attitude_controller']['ros__parameters']
    params.update({'desired_z': -8.0, 'desired_yaw': 0.0, 'yaw_mode': 'rate', 'vel_mode': 'velocity'})
    if args.roll_kd is not None:
        params['roll']['kd'] = float(args.roll_kd)
    if any(output.iterdir()):
        raise FileExistsError(f'refusing to reuse non-empty output directory: {output}')
    config_path = output / 'controller_t10d.yaml'
    config_path.write_text(yaml.safe_dump(config, sort_keys=False))
    env = os.environ.copy()
    env['ROS_LOG_DIR'] = '/tmp/ros-log'
    Path(env['ROS_LOG_DIR']).mkdir(parents=True, exist_ok=True)
    launch_log = (output / 'launch.log').open('w')
    launch = subprocess.Popen(['ros2', 'launch', 'auv_description', 'gazebo_auv_fortress.launch.py',
        'world_name:=auv_underwater', 'spawn_z:=-8.0', 'enable_controller:=true', 'headless:=true',
        f'controller_config:={config_path}'], cwd=ROOT, stdout=launch_log, stderr=subprocess.STDOUT,
        start_new_session=True, env=env)
    rclpy.init()
    node = ManeuverRecorder(args.maneuver)
    try:
        import time
        deadline = time.monotonic() + 900
        while rclpy.ok() and node.phase != 'done':
            rclpy.spin_once(node, timeout_sec=0.05)
            if launch.poll() is not None:
                raise RuntimeError(f'{args.maneuver}: launch exited early with {launch.returncode}')
            if time.monotonic() > deadline:
                raise TimeoutError(f'{args.maneuver} phase={node.phase}')
    finally:
        if node.rows and node.phase != 'done':
            atomic_csv(output / f'{args.maneuver.lower()}.partial.csv', MANEUVER_CSV_HEADER, node.rows)
        node.command(0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        stop_group(launch)
        launch_log.close()
    launch_text = (output / 'launch.log').read_text(errors='replace')
    match = re.search(r'ign gazebo-1\]: process started with pid \[(\d+)\]', launch_text)
    if not match:
        raise RuntimeError(f'{args.maneuver}: launch log lacks Gazebo process-start PID')
    if not node.rows or float(node.rows[0][2]) >= 2.0:
        raise RuntimeError(f'{args.maneuver}: first CSV frame sim_t is not below 2.0 s')
    for row_number, row in enumerate(node.rows, 1):
        for value in row:
            if isinstance(value, str) and value in ('running', 'pull_out', 'final_leg', 'done'):
                continue
            try:
                if not math.isfinite(float(value)):
                    raise RuntimeError(f'{args.maneuver}: non-finite value at row {row_number}')
            except (TypeError, ValueError):
                raise RuntimeError(f'{args.maneuver}: invalid value at row {row_number}')
    path = output / f'{args.maneuver.lower()}.csv'
    atomic_csv(path, MANEUVER_CSV_HEADER, node.rows)
    summary = maneuver_metrics(args.maneuver, node.rows)
    summary['accepted'] = ';'.join(node.mode_ack)
    summary['csv'] = str(path)
    atomic_csv(output / 'summary.csv', list(summary), [[summary[key] for key in summary]])
    with path.open(newline='') as stream:
        if sum(1 for _ in stream) != summary['rows'] + 1:
            raise RuntimeError(f'{path}: CSV line count does not match summary rows')
    print(' '.join(f'{key}={value}' for key, value in summary.items()), flush=True)


def burst_diagnostic_metrics(rows):
    samples = [(float(row[0]), float(row[34]), float(row[40]), float(row[41]))
               for row in rows if len(row) >= 42]
    times = [sample[0] for sample in samples]
    roll_values = [sample[1] for sample in samples]
    p_values = [sample[2] for sample in samples]
    q_values = [sample[3] for sample in samples]
    windows = []
    for i, current_t in enumerate(times):
        j = i
        while j > 0 and times[j - 1] >= current_t - 0.5:
            j -= 1
        if current_t - times[j] >= 0.45:
            windows.append((current_t, rms(p_values[j:i + 1]), rms(q_values[j:i + 1])))
    # Define burst onset as the first 0.5 s RMS above 0.05 rad/s; report this
    # threshold with the result so onset comparisons remain reproducible.
    onset = next((t for t, value, _ in windows if value >= 0.05), float('nan'))
    growth_points = []
    if math.isfinite(onset):
        stop = onset + 2.0
        for t, value, _ in windows:
            if onset <= t <= stop and value > 0:
                growth_points.append((t, math.log(value)))
    growth = linear_slope(growth_points)
    hz = float('nan')
    if math.isfinite(onset):
        burst = [(t, p) for t, p in zip(times, p_values) if t >= onset]
        crossings = sum(1 for (_, a), (_, b) in zip(burst, burst[1:]) if a * b < 0)
        span = burst[-1][0] - burst[0][0] if len(burst) > 1 else 0.0
        if span > 0:
            hz = crossings / (2.0 * span)
    # Peak the sliding RMS in non-overlapping 2 s bins; adjacent ratios
    # capture whether successive burst envelopes grow or decay.
    envelope_peaks = []
    if windows:
        end = windows[-1][0]
        for left in [float(x) for x in range(0, int(end), 2)]:
            values = [v for t, v, _ in windows if left <= t < left + 2.0]
            if values:
                envelope_peaks.append(max(values))
    ratios = [b / a for a, b in zip(envelope_peaks, envelope_peaks[1:]) if a > 0]
    return {
        'mean_roll_rad': statistics.mean(roll_values) if roll_values else float('nan'),
        'min_roll_rad': min(roll_values, default=float('nan')),
        'max_roll_rad': max(roll_values, default=float('nan')),
        'max_abs_roll_rad': max(map(abs, roll_values), default=float('nan')),
        'peak_abs_p_rad_s': max(map(abs, p_values), default=float('nan')),
        'peak_abs_q_rad_s': max(map(abs, q_values), default=float('nan')),
        'onset_rms_threshold_rad_s': 0.05,
        'onset_s': onset,
        'growth_rate_per_s': growth,
        'e_fold_s': 1.0 / growth if growth > 0 else float('nan'),
        'dominant_frequency_hz_zero_crossings': hz,
        'adjacent_2s_rms_peak_ratios': ';'.join(f'{v:.6f}' for v in ratios),
        'rms_series_csv': 'burst_rms.csv',
        'rows': len(samples),
        'duration_s': times[-1] - times[0] if times else float('nan'),
    }, [(t, p_rms, q_rms) for t, p_rms, q_rms in windows]


def run_burst_diagnosis(args):
    cases = {
        'A': (0.0, None, 1.0),
        'B': (0.3, 1.5, 1.0),
        'C': (0.3, 2.5, 1.0),
        'D': (0.3, 0.746, 0.0),
        'E': (0.3, 0.746, 0.3),
        'F': (0.3, 0.3, 1.0),
        'G': (0.3, 0.0, 1.0),
        'H': (0.3, 0.0, 0.0),
        'I': (0.3, 0.2, 1.0),
        'J': (0.3, 0.4, 1.0),
    }
    case = args.burst_diagnosis
    wz, kd, kp = cases[case]
    output = args.out
    output.mkdir(parents=True, exist_ok=True)
    if any(output.iterdir()):
        raise FileExistsError(f'refusing to reuse non-empty output directory: {output}')
    config = yaml.safe_load((ROOT / 'src/auv_control/config/controller.yaml').read_text())
    params = config['depth_attitude_controller']['ros__parameters']
    params.update({'desired_z': -8.0, 'desired_yaw': 0.0,
                   'yaw_mode': 'rate', 'vel_mode': 'velocity'})
    if kd is not None:
        params['roll']['kd'] = kd
    params['roll']['kp'] = kp
    config_path = output / 'controller_runtime.yaml'
    config_path.write_text(yaml.safe_dump(config, sort_keys=False))
    env = os.environ.copy()
    env['ROS_LOG_DIR'] = '/tmp/ros-log'
    Path(env['ROS_LOG_DIR']).mkdir(parents=True, exist_ok=True)
    launch_log = (output / 'launch.log').open('w')
    rclpy.init()
    node = ManeuverRecorder('M1', fixed_wz=wz, duration_s=40.0)
    launch = subprocess.Popen([
        'ros2', 'launch', 'auv_description', 'gazebo_auv_fortress.launch.py',
        'world_name:=auv_underwater', 'spawn_z:=-8.0', 'enable_controller:=true',
        'headless:=true', f'controller_config:={config_path}'], cwd=ROOT,
        stdout=launch_log, stderr=subprocess.STDOUT, start_new_session=True, env=env)
    try:
        deadline = time.monotonic() + 900
        while rclpy.ok() and node.phase != 'done':
            rclpy.spin_once(node, timeout_sec=0.05)
            if launch.poll() is not None:
                raise RuntimeError(f'{case}: launch exited early with {launch.returncode}')
            if time.monotonic() > deadline:
                raise TimeoutError(f'{case}: timed out')
    finally:
        if node.rows and node.phase != 'done':
            atomic_csv(output / 'partial.csv', CSV_HEADER, node.rows)
        node.command(0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        stop_group(launch)
        launch_log.close()
    launch_text = (output / 'launch.log').read_text(errors='replace')
    match = re.search(r'ign gazebo-1\]: process started with pid \[(\d+)\]', launch_text)
    if not match:
        raise RuntimeError(f'{case}: launch log lacks Gazebo process-start PID')
    if not node.rows or float(node.rows[0][2]) >= 2.0:
        raise RuntimeError(f'{case}: first CSV frame sim_t is not below 2.0 s')
    for row_num, row in enumerate(node.rows, 1):
        for value in row:
            if isinstance(value, str) and value in ('running', 'pull_out', 'final_leg', 'done'):
                continue
            try:
                if not math.isfinite(float(value)):
                    raise RuntimeError(f'{case}: non-finite value at row {row_num}')
            except (TypeError, ValueError):
                raise RuntimeError(f'{case}: invalid value at row {row_num}')
    raw_path = output / f'{case.lower()}.csv'
    atomic_csv(raw_path, CSV_HEADER, node.rows)
    summary, rms_rows = burst_diagnostic_metrics(node.rows)
    summary.update({'case': case, 'command_vx_m_s': 0.3, 'command_wz_rad_s': wz,
                    'runtime_roll_kp': params['roll']['kp'],
                    'runtime_roll_kd': params['roll']['kd'], 'gazebo_pid': match.group(1),
                    'first_sim_t': float(node.rows[0][2]), 'csv': str(raw_path)})
    atomic_csv(output / 'burst_rms.csv',
               ['elapsed_s', 'rms_p_body_rad_s', 'rms_q_body_rad_s'], rms_rows)
    atomic_csv(output / 'summary.csv', list(summary), [[summary[k] for k in summary]])
    if sum(1 for _ in raw_path.open()) != summary['rows'] + 1:
        raise RuntimeError(f'{raw_path}: CSV line count mismatch')
    print(' '.join(f'{k}={v}' for k, v in summary.items()), flush=True)


def stop_group(process):
    if process and process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try: process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM); process.wait(timeout=5)


def mean(rows, index, lo, hi):
    values = [float(r[index]) for r in rows if lo <= float(r[0]) <= hi]
    return statistics.mean(values) if values else float('nan')


CSV_HEADER = ['elapsed_s', 'phase', 'sim_t', 'x', 'y', 'z', 'yaw', 'vx_odom', 'vy_odom',
              'vz', 'wx', 'wy', 'wz'] + STATE_FIELDS
MANEUVER_CSV_HEADER = CSV_HEADER + [
    'desired_z_commanded', 'roll_deg_quaternion', 'pitch_deg_quaternion',
    'pitch_i_term', 'pitch_pid_saturated', 'pitch_integral_frozen']


def atomic_csv(path, header, rows):
    fd, temp_name = tempfile.mkstemp(prefix=path.stem + '-', suffix='.tmp', dir=path.parent)
    os.close(fd)
    temp_path = Path(temp_name)
    try:
        with temp_path.open('w', newline='') as stream:
            writer = csv.writer(stream, lineterminator='\n')
            writer.writerow(header)
            writer.writerows(rows)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temp_path, path)
    finally:
        temp_path.unlink(missing_ok=True)


def rms(values):
    return math.sqrt(statistics.mean(value * value for value in values)) if values else float('nan')


def sweep_metrics(rows, wz_cmd):
    active = [row for row in rows if row[1] == 'yaw_rate' and math.isfinite(float(row[0]))]
    times = [float(row[0]) for row in active]
    p_values = [float(row[40]) for row in active]
    q_values = [float(row[41]) for row in active]
    rms_points = []
    for index, time_s in enumerate(times):
        start = index
        while start > 0 and times[start - 1] >= time_s - 0.5:
            start -= 1
        if time_s - times[start] >= 0.45:
            rms_points.append((time_s, rms(p_values[start:index + 1])))
    onset = next((time_s for time_s, value in rms_points if value > 0.10), float('nan'))

    def growth_rate(values):
        points = []
        for index, time_s in enumerate(times):
            start = index
            while start > 0 and times[start - 1] >= time_s - 0.5:
                start -= 1
            if time_s - times[start] >= 0.45:
                value = rms(values[start:index + 1])
                if value > 0.0:
                    points.append((time_s, math.log(value)))
        fit = points
        if len(fit) >= 2:
            avg_t = statistics.mean(t for t, _ in fit)
            avg_y = statistics.mean(y for _, y in fit)
            denom = sum((t - avg_t) ** 2 for t, _ in fit)
            if denom:
                return sum((t - avg_t) * (y - avg_y) for t, y in fit) / denom
        return float('nan')

    growth = growth_rate(p_values)
    growth_q = growth_rate(q_values)

    freq = float('nan')
    if math.isfinite(onset):
        osc = [(t, p) for t, p in zip(times, p_values) if t >= onset]
        crossings = sum(1 for (_, prev), (_, curr) in zip(osc, osc[1:]) if prev * curr < 0.0)
        span = osc[-1][0] - osc[0][0] if len(osc) > 1 else 0.0
        if span > 0:
            freq = crossings / (2.0 * span)

    pre = [row for row in active if not math.isfinite(onset) or float(row[0]) < onset]
    post = [row for row in active if math.isfinite(onset) and float(row[0]) >= onset]
    best_torque_corr = float('nan')
    best_torque_lag = float('nan')
    if len(post) > 10:
        torque = [float(row[36]) for row in post]
        roll_rate = [float(row[40]) for row in post]
        dt = statistics.median(float(post[i + 1][0]) - float(post[i][0])
                               for i in range(len(post) - 1))
        max_lag = min(round(0.5 / dt), len(post) // 4)
        correlations = []
        for lag in range(-max_lag, max_lag + 1):
            if lag >= 0:
                x, y = torque[lag:], roll_rate[:len(roll_rate) - lag or None]
            else:
                x, y = torque[:lag], roll_rate[-lag:]
            if len(x) < 3:
                continue
            mean_x, mean_y = statistics.mean(x), statistics.mean(y)
            denom = math.sqrt(sum((v - mean_x) ** 2 for v in x) *
                              sum((v - mean_y) ** 2 for v in y))
            corr = (sum((u - mean_x) * (v - mean_y) for u, v in zip(x, y)) / denom
                    if denom else float('nan'))
            correlations.append((corr, lag * dt))
        if correlations:
            best_torque_corr, best_torque_lag = max(correlations, key=lambda item: abs(item[0]))
    clean_times = {round(t, 6) for t, value in rms_points if value < 0.05}
    clean = [row for row in active if round(float(row[0]), 6) in clean_times]
    wz_mean = statistics.mean(float(row[32]) for row in clean) if clean else float('nan')
    drag_denominator = statistics.mean(float(row[32]) * abs(float(row[32])) for row in clean) if clean else 0.0
    drag = statistics.mean(float(row[19]) for row in clean) / drag_denominator if abs(drag_denominator) > 1e-9 else float('nan')

    return {
        'wz_cmd': wz_cmd,
        'rows': len(rows),
        'divergence_onset_s': onset,
        'peak_abs_p': max((abs(value) for value in p_values), default=float('nan')),
        'peak_abs_q': max((abs(value) for value in q_values), default=float('nan')),
        'p_osc_freq_hz': freq,
        'growth_rate_per_s': growth,
        'growth_rate_q_per_s': growth_q,
        'wz_final_error': abs(float(wz_cmd) - statistics.mean(float(row[32]) for row in active[-100:])) if active else float('nan'),
        'wz_clean_err': abs(float(wz_cmd) - wz_mean) if clean else float('nan'),
        'nRabsR_clean': drag,
        'tau_x_rms_pre': rms([float(row[36]) for row in pre]),
        'tau_x_rms_post': rms([float(row[36]) for row in post]),
        'tau_y_rms_pre': rms([float(row[37]) for row in pre]),
        'tau_y_rms_post': rms([float(row[37]) for row in post]),
        'tau_x_applied_rms_pre': rms([float(row[38]) for row in pre]),
        'tau_x_applied_rms_post': rms([float(row[38]) for row in post]),
        'tau_x_p_peak_corr': best_torque_corr,
        'tau_x_p_lag_s': best_torque_lag,
        'tau_y_applied_rms_pre': rms([float(row[39]) for row in pre]),
        'tau_y_applied_rms_post': rms([float(row[39]) for row in post]),
        'z_min': min((float(row[5]) for row in rows), default=float('nan')),
        'z_max': max((float(row[5]) for row in rows), default=float('nan')),
        'saturation_min': min((float(row[22]) for row in rows), default=float('nan')),
    }


def run_wz_sweep(args):
    output = args.out
    output.mkdir(parents=True, exist_ok=True)
    env = os.environ.copy()
    env['ROS_LOG_DIR'] = '/tmp/ros-log'
    Path(env['ROS_LOG_DIR']).mkdir(exist_ok=True)
    config = yaml.safe_load((ROOT / 'src/auv_control/config/controller.yaml').read_text())
    params = config['depth_attitude_controller']['ros__parameters']
    params['desired_z'] = -8.0
    params['desired_yaw'] = 0.0
    params['yaw_mode'] = 'angle'
    config_path = output / 'controller_wz_sweep.yaml'
    config_path.write_text(yaml.safe_dump(config, sort_keys=False))
    summaries = []

    for wz_cmd in (0.0, 0.1, 0.2, 0.3):
        label = f'{wz_cmd:.1f}'
        launch_log = (output / f'wz_{label}_launch.log').open('w')
        launch = subprocess.Popen(
            ['ros2', 'launch', 'auv_description', 'gazebo_auv_fortress.launch.py',
             'world_name:=auv_underwater', 'spawn_z:=-8.0', 'enable_controller:=true',
             'headless:=true', f'controller_config:={config_path}'],
            cwd=ROOT, stdout=launch_log, stderr=subprocess.STDOUT,
            start_new_session=True, env=env)
        rclpy.init()
        node = WzSweepRecorder(wz_cmd)
        try:
            import time
            deadline = time.monotonic() + 300
            while rclpy.ok() and node.phase != 'done':
                rclpy.spin_once(node, timeout_sec=0.05)
                if time.monotonic() > deadline:
                    raise TimeoutError(f'wz={wz_cmd} phase={node.phase}')
        finally:
            node.command(0.0)
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            stop_group(launch)
            launch_log.close()
        csv_path = output / f'wz_{label}.csv'
        atomic_csv(csv_path, CSV_HEADER, node.rows)
        summary = sweep_metrics(node.rows, wz_cmd)
        summary['accepted'] = ';'.join(node.mode_ack)
        summary['csv'] = str(csv_path)
        summaries.append(summary)
        print(' '.join(f'{key}={value}' for key, value in summary.items()), flush=True)

    fields = list(summaries[0])
    atomic_csv(output / 'summary.csv', fields, [[row[field] for field in fields] for row in summaries])
    for summary in summaries:
        path = Path(summary['csv'])
        with path.open(newline='') as stream:
            line_count = sum(1 for _ in stream)
        if line_count != int(summary['rows']) + 1:
            raise RuntimeError(f'{path}: {line_count} lines != rows+1 ({summary["rows"] + 1})')


def run_isolation(args):
    output = args.out
    output.mkdir(parents=True, exist_ok=True)
    env = os.environ.copy()
    env['ROS_LOG_DIR'] = '/tmp/ros-log'
    Path(env['ROS_LOG_DIR']).mkdir(exist_ok=True)
    base_config = yaml.safe_load((ROOT / 'src/auv_control/config/controller.yaml').read_text())
    summaries = []
    cases = [
        ('E1', 0.3, 'velocity', 'angle', True),
        ('E2', 0.3, 'force', 'rate', False),
        ('E3', 0.3, 'velocity', 'rate', False),
    ]
    if args.case:
        cases = [case for case in cases if case[0] == args.case]
    if not cases:
        raise ValueError(f'no isolation case selected: {args.case}')
    if args.wz_values:
        values = [float(value) for value in args.wz_values.split(',')]
        cases = [(f'{label}_wz{value:.1f}', value, vel_mode, yaw_mode, ramp)
                 for label, _, vel_mode, yaw_mode, ramp in cases
                 for value in values]
    for label, wz_cmd, vel_mode, yaw_mode, ramp_yaw in cases:
        config = yaml.safe_load(yaml.safe_dump(base_config))
        params = config['depth_attitude_controller']['ros__parameters']
        params['desired_z'] = -8.0
        params['desired_yaw'] = 0.0
        params['vel_mode'] = vel_mode
        params['yaw_mode'] = yaw_mode
        config_path = output / f'{label.lower()}_controller.yaml'
        config_path.write_text(yaml.safe_dump(config, sort_keys=False))
        launch_log = (output / f'{label.lower()}_launch.log').open('w')
        launch = subprocess.Popen(
            ['ros2', 'launch', 'auv_description', 'gazebo_auv_fortress.launch.py',
             'world_name:=auv_underwater', 'spawn_z:=-8.0', 'enable_controller:=true',
             'headless:=true', f'controller_config:={config_path}'],
            cwd=ROOT, stdout=launch_log, stderr=subprocess.STDOUT,
            start_new_session=True, env=env)
        rclpy.init()
        node = WzSweepRecorder(wz_cmd, vel_mode=vel_mode, ramp_yaw=ramp_yaw,
                               settle_duration=5.0, run_duration=40.0)
        try:
            import time
            deadline = time.monotonic() + 600
            while rclpy.ok() and node.phase != 'done':
                rclpy.spin_once(node, timeout_sec=0.05)
                if time.monotonic() > deadline:
                    raise TimeoutError(f'{label} phase={node.phase}')
        finally:
            node.command(0.0)
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            stop_group(launch)
            launch_log.close()
        csv_path = output / f'{label.lower()}.csv'
        atomic_csv(csv_path, CSV_HEADER, node.rows)
        summary = sweep_metrics(node.rows, wz_cmd)
        summary.update({'experiment': label, 'vel_mode': vel_mode,
                        'yaw_mode': yaw_mode, 'rows': len(node.rows),
                        'accepted': ';'.join(node.mode_ack), 'csv': str(csv_path)})
        summaries.append(summary)
        print(' '.join(f'{key}={value}' for key, value in summary.items()), flush=True)
    fields = list(summaries[0])
    atomic_csv(output / 'summary.csv', fields,
               [[row[field] for field in fields] for row in summaries])
    for summary in summaries:
        path = Path(summary['csv'])
        with path.open(newline='') as stream:
            line_count = sum(1 for _ in stream)
        if line_count != int(summary['rows']) + 1:
            raise RuntimeError(f'{path}: {line_count} lines != rows+1 ({summary["rows"] + 1})')


def post_roll_slope(xs, ys):
    if len(xs) < 2:
        return float('nan')
    x_mean, y_mean = statistics.mean(xs), statistics.mean(ys)
    denom = sum((x - x_mean) ** 2 for x in xs)
    return sum((x - x_mean) * (y - y_mean) for x, y in zip(xs, ys)) / denom if denom else float('nan')


def post_roll_rms_series(rows):
    active = [row for row in rows if row['phase'] == 'wz_step']
    result = []
    start = 0
    for end, row in enumerate(active):
        t1 = float(row['segment_s'])
        while start < end and float(active[start]['segment_s']) < t1 - 0.5:
            start += 1
        t0 = float(active[start]['segment_s'])
        if t1 - t0 < 0.48:
            continue
        window = active[start:end + 1]
        p = [float(row['ctrl_p_body_filtered']) for row in window]
        q = [float(row['ctrl_q_body_filtered']) for row in window]
        result.append({'t_s': (t0 + t1) / 2,
                       'rms_p_rad_s': rms(p), 'rms_q_rad_s': rms(q)})
    return result


def post_roll_metrics(case, rows):
    saturation = [float(row['ctrl_saturation_scale']) for row in rows]
    result = {'case': case, 'rows': len(rows), 'saturation_min': min(saturation)}
    if case == 'V':
        active = [row for row in rows if row['phase'] == 'vx_step']
        steady = [row for row in active if 25.0 <= float(row['segment_s']) <= 30.0]
        vx_values = [float(row['ctrl_vx_meas']) for row in steady]
        settle = settling_entry(
            [(float(row['segment_s']), float(row['ctrl_vx_meas'])) for row in active],
            target=0.3, band=0.006)
        error = abs(0.3 - statistics.mean(vx_values)) if vx_values else float('nan')
        result.update({
            'vx_steady_mean_m_s': statistics.mean(vx_values) if vx_values else float('nan'),
            'vx_steady_std_m_s': statistics.pstdev(vx_values) if vx_values else float('nan'),
            'vx_steady_window_s': '25-30', 'vx_steady_error_m_s': error,
            'vx_settling_time_s': settle if settle is not None else 'never',
            'criterion_1': bool(error < 0.05 and settle is not None and settle < 8.0),
        })
    elif case == 'W':
        active = [row for row in rows if row['phase'] == 'wz_step']
        clean = [row for row in active if 5.0 <= float(row['segment_s']) <= 35.0]
        wz = [float(row['ctrl_wz_meas']) for row in clean]
        rms_series = post_roll_rms_series(rows)
        slope_times = [item['t_s'] for item in rms_series]
        p_log = [math.log(max(item['rms_p_rad_s'], 1e-12)) for item in rms_series]
        q_log = [math.log(max(item['rms_q_rad_s'], 1e-12)) for item in rms_series]
        p_peak = max((abs(float(row['ctrl_p_body_filtered'])) for row in active), default=float('nan'))
        result.update({
            'wz_mean_rad_s': statistics.mean(wz) if wz else float('nan'),
            'wz_std_rad_s': statistics.pstdev(wz) if wz else float('nan'),
            'wz_window_s': '5-35',
            'wz_steady_error_rad_s': abs(0.3 - statistics.mean(wz)) if wz else float('nan'),
            'rms_p_log_slope_per_s': post_roll_slope(slope_times, p_log),
            'rms_q_log_slope_per_s': post_roll_slope(slope_times, q_log),
            'peak_abs_p_rad_s': p_peak,
            'peak_abs_q_rad_s': max((abs(float(row['ctrl_q_body_filtered'])) for row in active),
                                    default=float('nan')),
            'criterion_2': bool(wz and abs(0.3 - statistics.mean(wz)) < 0.05),
            'roll_stability_pass': bool(post_roll_slope(slope_times, p_log) <= 0 and p_peak <= 0.1),
            '_rms_series': rms_series,
        })
    else:
        active = [row for row in rows if row['phase'] == 'vx_zero' and
                  abs(float(row['vx_cmd'])) < 1e-12]
        tail = [abs(float(row['ctrl_vx_meas'])) for row in active
                if 15.0 <= float(row['segment_s']) <= 20.0]
        zero_samples = [(float(row['segment_s']), float(row['ctrl_vx_meas']))
                        for row in active]
        settle = settling_entry(zero_samples, target=0.0, band=0.006)
        bins = []
        for start in range(20):
            values = [abs(float(row['ctrl_vx_meas'])) for row in active
                      if start <= float(row['segment_s']) < start + 1]
            if values:
                bins.append((start, statistics.mean(values)))
        increases = [max(0.0, b[1] - a[1]) for a, b in zip(bins, bins[1:])]
        monotonic = len(bins) >= 2 and all(b[1] <= a[1] for a, b in zip(bins, bins[1:]))
        result.update({
            'vx_pre_zero_mean_m_s': statistics.mean(
                float(row['ctrl_vx_meas']) for row in rows
                if row['phase'] == 'vx_step' and 10.0 <= float(row['segment_s']) <= 15.0),
            'vx_zero_2pct_entry_s': settle if settle is not None else 'never',
            'vx_zero_tail_mean_abs_m_s': statistics.mean(tail) if tail else float('nan'),
            'vx_zero_tail_window_s': '15-20',
            'vx_zero_monotonic_1s_bins': monotonic,
            'vx_zero_max_1s_bin_increase_m_s': max(increases, default=float('nan')),
            'vx_zero_1s_bins': bins,
            'criterion_3': bool(tail and statistics.mean(tail) < 0.02 and monotonic),
        })
    return result


def settling_entry(samples, target, band):
    if len(samples) < 2:
        return None
    end_t = samples[-1][0]
    for index, (time_s, value) in enumerate(samples):
        if abs(value - target) <= band and end_t - time_s >= 1.0 and all(
                abs(future - target) <= band for _, future in samples[index:]):
            return time_s
    return None


def write_post_roll_csv(path, rows):
    fd, temporary = tempfile.mkstemp(prefix=path.stem + '-', suffix='.tmp', dir=path.parent)
    os.close(fd)
    try:
        with open(temporary, 'w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=POST_ROLL_FIELDS, lineterminator='\n')
            writer.writeheader()
            writer.writerows(rows)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
    finally:
        Path(temporary).unlink(missing_ok=True)


def run_post_roll_case(case, output, config_base, used_pids):
    case_dir = output / case
    case_dir.mkdir(parents=True, exist_ok=True)
    csv_path = case_dir / f'{case.lower()}.csv'
    if csv_path.exists():
        raise FileExistsError(f'refusing to overwrite {csv_path}')
    config = yaml.safe_load(yaml.safe_dump(config_base))
    params = config['depth_attitude_controller']['ros__parameters']
    params['desired_z'] = -8.0
    config_path = case_dir / 'controller_runtime.yaml'
    config_path.write_text(yaml.safe_dump(config, sort_keys=False))

    env = os.environ.copy()
    env['ROS_LOG_DIR'] = '/tmp/ros-log'
    Path(env['ROS_LOG_DIR']).mkdir(parents=True, exist_ok=True)
    launch_log_path = case_dir / 'launch.log'
    launch_log = launch_log_path.open('w')
    launch = subprocess.Popen(
        ['ros2', 'launch', 'auv_description', 'gazebo_auv_fortress.launch.py',
         'world_name:=auv_underwater', 'spawn_z:=-8.0', 'enable_controller:=true',
         'headless:=true', f'controller_config:={config_path}'],
        cwd=ROOT, stdout=launch_log, stderr=subprocess.STDOUT,
        start_new_session=True, env=env)
    rclpy.init()
    node = PostRollBaselineRecorder(case)
    try:
        import time
        deadline = time.monotonic() + 900.0
        while rclpy.ok() and node.phase != 'done':
            rclpy.spin_once(node, timeout_sec=0.05)
            if launch.poll() is not None:
                raise RuntimeError(f'{case}: launch exited early with {launch.returncode}')
            if time.monotonic() > deadline:
                raise TimeoutError(f'{case}: timed out in phase {node.phase}')
    except Exception:
        if node.rows:
            write_post_roll_csv(case_dir / f'{case.lower()}.partial.csv', node.rows)
        raise
    finally:
        node.publish_command()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        stop_group(launch)
        launch_log.close()

    launch_text = launch_log_path.read_text(errors='replace')
    match = re.search(r'ign gazebo-1\]: process started with pid \[(\d+)\]', launch_text)
    if not match:
        raise RuntimeError(f'{case}: launch log lacks its Gazebo process-start PID')
    gazebo_pid = match.group(1)
    if gazebo_pid in used_pids:
        raise RuntimeError(f'{case}: reused Gazebo PID {gazebo_pid}; runs are not independent')
    used_pids.add(gazebo_pid)
    if not node.rows or float(node.rows[0]['sim_t']) >= 2.0:
        raise RuntimeError(f'{case}: first CSV frame sim_t is not below 2.0 s')
    for row_number, row in enumerate(node.rows, 1):
        for field in POST_ROLL_FIELDS:
            value = row[field]
            if value == '' or field == 'phase':
                continue
            try:
                finite = math.isfinite(float(value))
            except (TypeError, ValueError):
                finite = False
            if not finite:
                write_post_roll_csv(case_dir / f'{case.lower()}.partial.csv', node.rows)
                raise RuntimeError(f'{case}: non-finite {field} at CSV row {row_number}')
    write_post_roll_csv(csv_path, node.rows)
    with csv_path.open(newline='') as stream:
        count = sum(1 for _ in stream)
    if count != len(node.rows) + 1:
        raise RuntimeError(f'{csv_path}: {count} lines != {len(node.rows) + 1}')
    summary = post_roll_metrics(case, node.rows)
    summary.update({'gazebo_pid': gazebo_pid, 'first_sim_t': node.rows[0]['sim_t'],
                    'accepted': ';'.join(node.mode_ack), 'csv': str(csv_path)})
    if case == 'W':
        series = summary.pop('_rms_series')
        rms_path = case_dir / 'w_rms_0p5s.csv'
        atomic_csv(rms_path, ['t_s', 'rms_p_rad_s', 'rms_q_rad_s'],
                   [[row['t_s'], row['rms_p_rad_s'], row['rms_q_rad_s']] for row in series])
        summary['rms_csv'] = str(rms_path)
    return summary


def write_post_roll_report(output, summaries):
    by_case = {item['case']: item for item in summaries}
    v, w, z = by_case['V'], by_case['W'], by_case['Z']
    saturation_min = min(item['saturation_min'] for item in summaries)
    sat_pass = saturation_min >= 0.9
    criteria = [v['criterion_1'], w['criterion_2'], z['criterion_3'], sat_pass]
    report = [
        '# T10c Post-Roll Baseline', '',
        'Three independent serial headless Gazebo launches were run in `auv_underwater`, each with `spawn_z=-8.0 m`; runtime parameter file overrides only `desired_z=-8.0 m`, and W switches `yaw_mode` to `rate` through the controller parameter service. Controller gains and `controller.yaml` were not modified. Linear feedback is `/odom.twist.linear` in the body frame; no pseudo-DVL was used.', '',
        '| Segment | Measured result | Window | Criterion |',
        '|---|---|---|---|',
        f"| V: vx=0.3 | mean {v['vx_steady_mean_m_s']:.5f} ± {v['vx_steady_std_m_s']:.5f} m/s; error {v['vx_steady_error_m_s']:.5f} m/s; settle {v['vx_settling_time_s']} s | steady 25–30 s; settle band ±0.006 m/s | {'PASS' if v['criterion_1'] else 'FAIL'}: error <0.05 and settle <8 s |",
        f"| W: wz=0.3 | mean {w['wz_mean_rad_s']:.5f} ± {w['wz_std_rad_s']:.5f} rad/s; error {w['wz_steady_error_rad_s']:.5f} rad/s | turn 5–35 s | {'PASS' if w['criterion_2'] else 'FAIL'}: error <0.05 rad/s |",
        f"| Z: vx 0.3→0 | final mean |vx| {z['vx_zero_tail_mean_abs_m_s']:.5f} m/s; 1 s bins monotonic={z['vx_zero_monotonic_1s_bins']}; largest upward bin change {z['vx_zero_max_1s_bin_increase_m_s']:.5f} m/s | final 15–20 s after zero; monotonicity on 1 s mean-|vx| bins | {'PASS' if z['criterion_3'] else 'FAIL'}: tail <0.02 and monotonic |",
        f"| All segments | minimum saturation_scale {saturation_min:.5f} | entire recorded run | {'PASS' if sat_pass else 'FAIL'}: ≥0.9 |", '',
        '## W Roll Stability', '',
        'RMS uses 25 body-rate samples (0.5 s nominal window); the reported slopes are least-squares slopes of `ln(rms)` versus turn-relative seconds over the full W interval. Positive slope indicates growth.', '',
        f"- `ln(rms|p|)` slope: {w['rms_p_log_slope_per_s']:.6f} s^-1; `peak|p|={w['peak_abs_p_rad_s']:.6f} rad/s`.",
        f"- `ln(rms|q|)` slope: {w['rms_q_log_slope_per_s']:.6f} s^-1; `peak|q|={w['peak_abs_q_rad_s']:.6f} rad/s`.",
        f"- Roll stability check (slope ≤0 and peak|p| ≤0.1): {'PASS' if w['roll_stability_pass'] else 'FAIL'}.",
        f"- Full 0.5 s RMS series: `{w['rms_csv']}`. Raw CSVs: V `{v['csv']}`, W `{w['csv']}`, Z `{z['csv']}`.", '',
        '## Roll Comparison', '',
        'Previous T10c-diag reference: roll RMS rose from about 0.005 to 0.253, 1.22, 1.94, and 2.35 rad/s in successive 2 s windows, with peak |p|=3.22 rad/s and onset near 3.5 s. Compare that growth with this run’s 0.5 s RMS series and fitted slope above.', '',
        f"## Verdict\n\nFour requested criteria: {'PASS' if all(criteria) else 'FAIL'}. Roll stability stop condition: {'PASS' if w['roll_stability_pass'] else 'FAIL'}.", '',
        'No gain changes were made. Any failed criterion is recorded as measured; the output is not a tuning recommendation.',
    ]
    path = ROOT / 'reports/t10c_velocity.md'
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix('.md.tmp')
    temporary.write_text('\n'.join(report) + '\n')
    os.replace(temporary, path)
    return path


def write_post_roll_stop_report(output, summaries):
    v, w = summaries
    path = ROOT / 'reports/t10c_velocity.md'
    path.parent.mkdir(parents=True, exist_ok=True)
    with Path(w['rms_csv']).open(newline='') as stream:
        rms_rows = list(csv.DictReader(stream))
    binned = []
    for start in range(0, 40, 2):
        values = [float(row['rms_p_rad_s']) for row in rms_rows
                  if start <= float(row['t_s']) < start + 2]
        if values:
            binned.append((start, statistics.mean(values), max(values)))
    completed_saturation = min(float(v['saturation_min']), float(w['saturation_min']))
    v_settle = v['vx_settling_time_s']
    v_settle_text = 'never' if v_settle == 'never' else f'{float(v_settle):.3f}'
    lines = [
        '# T10c Post-Roll Baseline: Stopped at W', '',
        'V and W completed in independent serial headless Gazebo processes. The W roll-instability stop condition was met, so Z was intentionally not run. No gain changes were made.', '',
        '| Segment/check | Measurement | Window | Result |',
        '|---|---|---|---|',
        f"| V: vx steady error / settle | {v['vx_steady_error_m_s']:.5f} m/s / {v_settle_text} s; mean/std {v['vx_steady_mean_m_s']:.5f} ± {v['vx_steady_std_m_s']:.5f} m/s | 25–30 s steady; ±0.006 m/s settle band | {'PASS' if v['criterion_1'] else 'FAIL'} |",
        f"| W: wz steady error | {w['wz_steady_error_rad_s']:.5f} rad/s; mean/std {w['wz_mean_rad_s']:.5f} ± {w['wz_std_rad_s']:.5f} rad/s | 5–35 s | {'PASS' if w['criterion_2'] else 'FAIL'} |",
        '| Z: zero-command recovery | Not measured | Stopped after W roll instability | NOT RUN |',
        f"| Saturation in completed V/W runs | min {completed_saturation:.5f} | Full V and W runs | {'PASS' if completed_saturation >= 0.9 else 'FAIL'}; overall pending Z |", '',
        '## W Roll Stability', '',
        f"- 0.5 s sliding RMS; slope from least-squares fit of `ln(rms)` versus turn-relative time: p `{w['rms_p_log_slope_per_s']:.6f} s^-1`, q `{w['rms_q_log_slope_per_s']:.6f} s^-1`.",
        f"- Peak body rates: `peak|p|={w['peak_abs_p_rad_s']:.6f} rad/s`, `peak|q|={w['peak_abs_q_rad_s']:.6f} rad/s`; roll stability **FAIL** (positive p slope and peak above 0.1 rad/s).", '',
        '| W turn time (s) | mean sliding RMS |p| in 2 s bin (rad/s) | max sliding RMS |p| (rad/s) |',
        '|---:|---:|---:|',
    ]
    lines.extend(f'| {start}–{start + 2} | {mean_p:.6f} | {peak_p:.6f} |'
                 for start, mean_p, peak_p in binned)
    lines += [
        '', f"Full RMS series: `{w['rms_csv']}`. Raw V/W CSVs: `{v['csv']}`, `{w['csv']}`. Z was not run due to the stop condition.", '',
        'Old T10c-diag comparison: 0.5 s roll-rate RMS previously grew from about 0.005 through 0.253, 1.22, 1.94, and 2.35 rad/s in successive 2 s windows, with peak `|p|=3.22 rad/s` and onset near 3.5 s.',
    ]
    temporary = path.with_suffix('.md.tmp')
    temporary.write_text('\n'.join(lines) + '\n')
    os.replace(temporary, path)
    return path


def run_post_roll_baseline(args):
    output = args.out
    output.mkdir(parents=True, exist_ok=True)
    if any(output.iterdir()):
        raise FileExistsError(f'refusing to reuse non-empty output directory: {output}')
    config_base = yaml.safe_load((ROOT / 'src/auv_control/config/controller.yaml').read_text())
    used_pids = set()
    summaries = []
    for case in ('V', 'W', 'Z'):
        summary = run_post_roll_case(case, output, config_base, used_pids)
        summaries.append(summary)
        print(' '.join(f'{key}={value}' for key, value in summary.items()), flush=True)
        if case == 'W' and (summary['rms_p_log_slope_per_s'] > 0 or
                            summary['peak_abs_p_rad_s'] > 0.1):
            fields = list(dict.fromkeys(key for item in summaries for key in item))
            atomic_csv(output / 'summary_partial.csv', fields,
                       [[item.get(field, '') for field in fields] for item in summaries])
            report_path = write_post_roll_stop_report(output, summaries)
            print(f'roll instability stop condition met; Z not run; report={report_path}', flush=True)
            return
    fields = list(dict.fromkeys(key for item in summaries for key in item))
    atomic_csv(output / 'summary.csv', fields,
               [[item.get(field, '') for field in fields] for item in summaries])
    report_path = write_post_roll_report(output, summaries)
    print(f'report={report_path}', flush=True)


def run_post_roll_zero_only(args):
    output = args.out
    output.mkdir(parents=True, exist_ok=True)
    if any(output.iterdir()):
        raise FileExistsError(f'refusing to reuse non-empty output directory: {output}')
    config_base = yaml.safe_load((ROOT / 'src/auv_control/config/controller.yaml').read_text())
    summary = run_post_roll_case('Z', output, config_base, set())
    atomic_csv(output / 'summary.csv', list(summary), [[summary[key] for key in summary]])
    csv_path = Path(summary['csv'])
    with csv_path.open(newline='') as stream:
        line_count = sum(1 for _ in stream)
    if line_count != int(summary['rows']) + 1:
        raise RuntimeError(f'{csv_path}: {line_count} lines != rows+1 ({summary["rows"] + 1})')
    print(' '.join(f'{key}={value}' for key, value in summary.items()), flush=True)


def main():
    parser = argparse.ArgumentParser(); parser.add_argument('--duration', type=float, default=10.0)
    parser.add_argument('--out', type=Path); parser.add_argument('--axis', default='all')
    parser.add_argument('--wz-sweep', action='store_true')
    parser.add_argument('--isolation', action='store_true')
    parser.add_argument('--case', choices=['E1', 'E2', 'E3'])
    parser.add_argument('--wz-values')
    parser.add_argument('--maneuver', choices=['M1', 'M2', 'M3', 'M4', 'M5'])
    parser.add_argument('--roll-kd', type=float,
                        help='runtime-only roll derivative gain for maneuver tests')
    parser.add_argument('--burst-diagnosis', choices=['A', 'B', 'C', 'D', 'E', 'F', 'G', 'H', 'I', 'J'])
    parser.add_argument('--post-roll-baseline', action='store_true')
    parser.add_argument('--post-roll-zero-only', action='store_true')
    args = parser.parse_args()
    args.out = args.out or ROOT/'logs'/('t10c_zero_round' if args.post_roll_zero_only else ('t10c_round_after_roll' if args.post_roll_baseline else ('t10c_fix' if args.isolation else ('t10c_diag' if args.wz_sweep else 't10c'))))
    args.out.mkdir(parents=True, exist_ok=True)
    if args.post_roll_zero_only:
        run_post_roll_zero_only(args)
        return
    if args.post_roll_baseline:
        run_post_roll_baseline(args)
        return
    if args.wz_sweep:
        run_wz_sweep(args)
        return
    if args.isolation:
        run_isolation(args)
        return
    if args.maneuver:
        run_maneuver(args)
        return
    if args.burst_diagnosis:
        run_burst_diagnosis(args)
        return
    config = yaml.safe_load((ROOT/'src/auv_control/config/controller.yaml').read_text())
    params = config['depth_attitude_controller']['ros__parameters']
    params['desired_z'] = -8.0
    params['desired_yaw'] = 0.8
    config_path = args.out/'controller_t10c.yaml'; config_path.write_text(yaml.safe_dump(config, sort_keys=False))
    env = os.environ.copy(); env['ROS_LOG_DIR']='/tmp/ros-log'; Path('/tmp/ros-log').mkdir(exist_ok=True)
    launch_log = (args.out/'launch.log').open('w')
    launch = subprocess.Popen(['ros2','launch','auv_description','gazebo_auv_fortress.launch.py',
        'world_name:=auv_underwater','spawn_z:=-8.0','enable_controller:=true','headless:=true',
        f'controller_config:={config_path}'], cwd=ROOT, stdout=launch_log, stderr=subprocess.STDOUT,
        start_new_session=True, env=env)
    yaw_settle_duration, zero_duration = 8.0, 5.0
    rclpy.init(); node = T10cRecorder(yaw_settle_duration, args.duration, zero_duration, args.duration)
    try:
        import time; deadline=time.monotonic()+300
        while rclpy.ok() and node.phase != 'done':
            rclpy.spin_once(node, timeout_sec=0.05)
            if time.monotonic()>deadline: raise TimeoutError(f'phase={node.phase}')
    finally:
        node.command(0,0); node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
        stop_group(launch); launch_log.close()
    header=['sim_t','phase','stamp','x','y','z','yaw','vx_odom','vy_odom','vz','wx','wy','wz']+STATE_FIELDS
    csv_path=args.out/'t10c.csv'
    csv_tmp = Path(tempfile.mkstemp(prefix='t10c-', suffix='.csv', dir=args.out)[1])
    with csv_tmp.open('w',newline='') as f:
        w=csv.writer(f,lineterminator='\n'); w.writerow(header); w.writerows(node.rows)
    os.replace(csv_tmp, csv_path)
    a0,a1=yaw_settle_duration,yaw_settle_duration+args.duration
    c0,c1=a1,a1+zero_duration; b0,b1=c1,c1+args.duration
    a_rows = [r for r in node.rows if a0 <= float(r[0]) <= a1]
    vx_settle_time = float('nan')
    for row in a_rows:
        if abs(float(row[28]) - 0.3) < 0.05 and all(abs(float(future[28]) - 0.3) < 0.05 for future in a_rows[a_rows.index(row):]):
            vx_settle_time = float(row[0]) - a0
            break
    b_rows = [r for r in node.rows if b1 - 2.0 <= float(r[0]) <= b1]
    tau_cmd_mean = mean(node.rows, 18, b1-2.0, b1)
    tau_applied_mean = mean(node.rows, 19, b1-2.0, b1)
    wz_mean = mean(node.rows, 32, b1-2.0, b1)
    result={'rows':len(node.rows),'z_min':min(float(r[5]) for r in node.rows),'z_max':max(float(r[5]) for r in node.rows),
      'vx_steady_error':abs(0.3-mean(node.rows,28,a1-2,a1)),
      'wz_steady_error':abs(0.3-mean(node.rows,32,b1-2,b1)),
      'vx_settle_time_s':vx_settle_time,
      'vx_zero_residual':abs(mean(node.rows,28,c1-2,c1)),
      'saturation_min':min(float(r[22]) for r in node.rows),'saturation_mean':statistics.mean(float(r[22]) for r in node.rows),
      'tau_z_cmd_mean':tau_cmd_mean,'tau_z_applied_mean':tau_applied_mean,
      'yaw_rate_mean':wz_mean,
      'nRabsR_effective':tau_applied_mean / (wz_mean * wz_mean) if wz_mean else float('nan'),
      'accepted':';'.join(node.mode_ack),'csv':str(csv_path)}
    result['verdict']='PASS' if result['vx_steady_error']<.05 and result['wz_steady_error']<.05 and result['vx_zero_residual']<.05 and result['saturation_min']>=.9 and result['vx_settle_time_s'] < 8.0 and min(result['z_min'],result['z_max']) < -1.5 else 'FAIL'
    with (args.out/'summary.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(result)); w.writeheader(); w.writerow(result)
    print(' '.join(f'{k}={v}' for k,v in result.items()))

if __name__=='__main__': main()
