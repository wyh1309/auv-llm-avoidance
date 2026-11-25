#!/usr/bin/env python3
"""Serially measure T10c surge, zero-command recovery, and yaw-rate control."""
import argparse
import csv
import math
import os
import signal
import statistics
import subprocess
import tempfile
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


def stop_group(process):
    if process and process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try: process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM); process.wait(timeout=5)


def mean(rows, index, lo, hi):
    values = [float(r[index]) for r in rows if lo <= float(r[0]) <= hi]
    return statistics.mean(values) if values else float('nan')


CSV_HEADER = ['sim_t', 'phase', 'stamp', 'x', 'y', 'z', 'yaw', 'vx_odom', 'vy_odom',
              'vz', 'wx', 'wy', 'wz'] + STATE_FIELDS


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


def main():
    parser = argparse.ArgumentParser(); parser.add_argument('--duration', type=float, default=10.0)
    parser.add_argument('--out', type=Path); parser.add_argument('--axis', default='all')
    parser.add_argument('--wz-sweep', action='store_true')
    parser.add_argument('--isolation', action='store_true')
    parser.add_argument('--case', choices=['E1', 'E2', 'E3'])
    parser.add_argument('--wz-values')
    args = parser.parse_args()
    args.out = args.out or ROOT/'logs'/('t10c_fix' if args.isolation else ('t10c_diag' if args.wz_sweep else 't10c'))
    args.out.mkdir(parents=True, exist_ok=True)
    if args.wz_sweep:
        run_wz_sweep(args)
        return
    if args.isolation:
        run_isolation(args)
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
