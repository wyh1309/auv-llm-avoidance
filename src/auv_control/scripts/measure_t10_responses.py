#!/usr/bin/env python3
"""Serially capture baseline depth, roll, pitch, and yaw step responses."""
import csv
import math
import os
import re
import signal
import statistics
import subprocess
import time
from pathlib import Path

import yaml
import sys

SOURCE_SCRIPTS = Path(os.environ.get('AUV_WS_ROOT', '/home/yihan/auv_ws')) / 'src' / 'auv_control' / 'scripts'
sys.path.insert(0, str(SOURCE_SCRIPTS))
from t10_criteria import calculate_metrics

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Float64MultiArray


ROOT = Path(__file__).resolve().parents[3]
if not (ROOT / 'src' / 'auv_control').is_dir():
    ROOT = Path(os.environ.get('AUV_WS_ROOT', '/home/yihan/auv_ws'))
OUT = ROOT / os.environ.get('T10_OUTPUT_DIR', 'logs/t10_responses_round2')
STEP_AFTER = 12.0
DURATION = 32.0
DEEP_CONFIG = OUT / 'controller_deep_baseline.yaml'
CASES = [
    ('depth', 0.2, -40.0, 'z'),
    ('roll', 0.1, 0.0, 'roll'),
    ('pitch', 0.1, 0.0, 'pitch'),
    ('yaw', 0.1, 0.0, 'yaw'),
]
USED_GAZEBO_PIDS = set()
ROLL_DECAY_OUT = ROOT / 'logs' / 't10_roll_decay'


def stop_group(process, timeout=10):
    if process and process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            process.wait(timeout=5)


def run_case(axis, amplitude, baseline, field):
    case_dir = OUT / axis
    case_dir.mkdir(parents=True, exist_ok=True)
    env = os.environ.copy()
    env['ROS_LOG_DIR'] = '/tmp/ros-log'
    Path(env['ROS_LOG_DIR']).mkdir(parents=True, exist_ok=True)
    launch_log = (case_dir / 'launch.log').open('w')
    launch = subprocess.Popen([
        'ros2', 'launch', 'auv_description', 'gazebo_auv_fortress.launch.py',
        'world_name:=auv_underwater', 'spawn_z:=-40.0',
        'enable_controller:=true', 'headless:=true',
        f'controller_config:={DEEP_CONFIG}'], cwd=ROOT,
        stdout=launch_log, stderr=subprocess.STDOUT, start_new_session=True, env=env)
    logger_log = None
    logger = None
    output = case_dir / f'{axis}_step.csv'
    try:
        # Start logging as soon as launch begins so the first recorded
        # simulation stamp proves this was a fresh, independent run.
        logger_log = (case_dir / 'step_logger.log').open('w')
        logger = subprocess.Popen([
            'ros2', 'run', 'auv_control', 'step_logger', '--axis', axis,
            '--amp', str(amplitude), '--baseline', str(baseline),
            '--step-after', str(STEP_AFTER), '--duration', str(DURATION), '--out', str(output)],
            cwd=ROOT, stdout=logger_log, stderr=subprocess.STDOUT,
            start_new_session=True, env=env)
        code = logger.wait(timeout=150)
        if code:
            raise RuntimeError(f'{axis} step_logger exited with {code}')
        logger_log.flush()
        parameter_name = {
            'depth': 'desired_z', 'roll': 'desired_roll',
            'pitch': 'desired_pitch', 'yaw': 'desired_yaw',
        }[axis]
        accepted = f'accepted {parameter_name}={baseline + amplitude:.6f}'
        if accepted not in (case_dir / 'step_logger.log').read_text():
            raise RuntimeError(f'{axis}: controller did not acknowledge target {baseline + amplitude}')
    finally:
        stop_group(logger)
        if logger_log:
            logger_log.close()
        stop_group(launch)
        launch_log.close()

    launch_text = (case_dir / 'launch.log').read_text(errors='replace')
    gazebo_match = re.search(
        r'ign gazebo-1\]: process started with pid \[(\d+)\]', launch_text)
    if gazebo_match is None:
        raise RuntimeError(f'{axis}: launch log lacks its own Gazebo process-start PID')
    gazebo_pid = gazebo_match.group(1)
    if gazebo_pid in USED_GAZEBO_PIDS:
        raise RuntimeError(f'{axis}: Gazebo PID {gazebo_pid} was reused within this measurement run')
    USED_GAZEBO_PIDS.add(gazebo_pid)

    odom_path = case_dir / f'{axis}_step.odom.csv'
    raw_path = case_dir / f'{axis}_step.odom.raw.csv'
    with odom_path.open(newline='') as stream:
        rows = list(csv.DictReader(stream))
    if not rows:
        raise RuntimeError(f'{axis}: empty odometry CSV')
    with raw_path.open(newline='') as stream:
        raw_rows = list(csv.DictReader(stream))
    if not raw_rows:
        raise RuntimeError(f'{axis}: empty raw odometry CSV')
    first_sim_stamp = (int(raw_rows[0]['stamp_sec']) +
                       int(raw_rows[0]['stamp_nanosec']) * 1e-9)
    if first_sim_stamp >= 2.0:
        raise RuntimeError(
            f'{axis}: first odometry simulation stamp {first_sim_stamp:.6f} s is not < 2.0 s')
    t = [float(row['t']) for row in rows]
    values = [float(row[field]) for row in rows]
    pre = [value for stamp, value in zip(t, values) if 0.5 <= stamp < STEP_AFTER - 0.2]
    steady = [value for stamp, value in zip(t, values) if stamp >= DURATION - 2.0]
    if not pre or not steady:
        raise RuntimeError(f'{axis}: insufficient pre/post samples')
    initial = statistics.mean(pre)
    final = statistics.mean(steady)
    target = baseline + amplitude
    signed_response = (values[-1] - initial) * (1.0 if amplitude > 0.0 else -1.0)
    with output.open(newline='') as stream:
        state_rows = list(csv.DictReader(stream))
    saturation_values = [float(row['saturation_scale']) for row in state_rows]
    metric_rows = []
    for row in rows:
        metric_row = {'t': row['t'], axis: row[field]}
        metric_rows.append(metric_row)
    metrics = calculate_metrics(metric_rows, axis, amplitude, baseline,
                                step_time=STEP_AFTER, duration=DURATION,
                                saturation_values=saturation_values)
    result = {
        'axis': axis, 'amplitude': amplitude, 'baseline_target': baseline,
        'target_after_step': target, 'rows': len(rows), 't_end': t[-1],
        'measurement_initial_mean': initial, 'measurement_final_mean': final,
        'z_min': min(float(row['z']) for row in rows),
        'z_max': max(float(row['z']) for row in rows),
        'final_error_to_target': final - target,
        'step_direction_peak_response': (metrics['peak_value'] - initial) *
                                        (1.0 if amplitude > 0.0 else -1.0),
        'peak_overshoot_beyond_command': max(0.0, metrics['overshoot_fraction']) * abs(amplitude),
        'measurement_field': field,
        'odom_csv': str(odom_path),
        **metrics,
    }
    return result


def euler_from_quaternion(x, y, z, w):
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    sin_pitch = 2.0 * (w * y - z * x)
    pitch = math.asin(max(-1.0, min(1.0, sin_pitch)))
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


def quaternion_from_euler(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


def rotate_world_to_body(qx, qy, qz, qw, vx, vy, vz):
    # q^-1 * v * q, using the vector form of quaternion rotation.
    tx = -qy * vz + qz * vy
    ty = -qz * vx + qx * vz
    tz = -qx * vy + qy * vx
    cx = -qy * tz + qz * ty
    cy = -qz * tx + qx * tz
    cz = -qx * ty + qy * tx
    return (vx + 2.0 * (qw * tx + cx),
            vy + 2.0 * (qw * ty + cy),
            vz + 2.0 * (qw * tz + cz))


class RollDecayRecorder(Node):
    def __init__(self, output):
        super().__init__('t10_roll_decay_recorder', parameter_overrides=[])
        self.output = output
        self.sim_time = None
        self.latest = None
        self.release_time = None
        self.disturbance_seen = False
        self.rows = []
        self.history = []
        self.saturation = 1.0
        self.tau_x_cmd = 0.0
        self.tau_x_applied = 0.0
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.on_odom, 20)
        self.clock_sub = self.create_subscription(Clock, '/clock', self.on_clock, 20)
        self.state_sub = self.create_subscription(
            Float64MultiArray, '/controller_state', self.on_state, 20)

    def on_clock(self, msg):
        self.sim_time = msg.clock.sec + msg.clock.nanosec * 1e-9

    def on_state(self, msg):
        if len(msg.data) != 29:
            return
        self.saturation = msg.data[9]
        self.tau_x_cmd = msg.data[23]
        self.tau_x_applied = msg.data[25]

    def on_odom(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        pose = msg.pose.pose
        twist = msg.twist.twist
        q = pose.orientation
        roll, pitch, yaw = euler_from_quaternion(q.x, q.y, q.z, q.w)
        body_rate = rotate_world_to_body(
            q.x, q.y, q.z, q.w,
            twist.angular.x, twist.angular.y, twist.angular.z)
        self.latest = {
            'sim_t': stamp, 'x': pose.position.x, 'y': pose.position.y,
            'z': pose.position.z, 'roll': roll, 'pitch': pitch, 'yaw': yaw,
            'qx': q.x, 'qy': q.y, 'qz': q.z, 'qw': q.w,
            'p_body': body_rate[0], 'q_body': body_rate[1],
            'r_body': body_rate[2],
        }
        self.history.append((stamp, roll, body_rate[0]))
        while self.history and stamp - self.history[0][0] > 2.1:
            self.history.pop(0)
        if self.release_time is None and self.disturbance_seen and abs(roll) >= math.radians(8.0):
            self.release_time = stamp
        relative = '' if self.release_time is None else stamp - self.release_time
        self.rows.append([
            stamp, relative, roll, body_rate[0], body_rate[1], body_rate[2],
            pose.position.z, self.saturation, self.tau_x_cmd, self.tau_x_applied,
        ])


def spin_until(node, predicate, timeout_wall, description):
    deadline = time.monotonic() + timeout_wall
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)
        if predicate():
            return
    raise RuntimeError(f'timed out waiting for {description}')


def run_roll_decay(output):
    output = output.resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    config_path = output.parent / 'controller_roll_decay.yaml'
    config = yaml.safe_load((ROOT / 'src/auv_control/config/controller.yaml').read_text())
    params = config['depth_attitude_controller']['ros__parameters']
    params['desired_z'] = -40.0
    params['desired_roll'] = 0.0
    config_path.write_text(yaml.safe_dump(config, sort_keys=False))

    launch_log = (output.parent / 'launch.log').open('w')
    env = os.environ.copy()
    env['ROS_LOG_DIR'] = '/tmp/ros-log'
    Path(env['ROS_LOG_DIR']).mkdir(parents=True, exist_ok=True)
    launch = subprocess.Popen([
        'ros2', 'launch', 'auv_description', 'gazebo_auv_fortress.launch.py',
        'world_name:=auv_underwater', 'spawn_z:=-40.0',
        'enable_controller:=true', 'headless:=true',
        f'controller_config:={config_path}'], cwd=ROOT,
        stdout=launch_log, stderr=subprocess.STDOUT, start_new_session=True, env=env)
    rclpy.init()
    node = RollDecayRecorder(output)
    try:
        spin_until(node, lambda: node.latest is not None and node.sim_time is not None,
                   90.0, 'initial odometry and simulation clock')
        spin_until(node, lambda: node.sim_time >= 5.0 and len(node.history) > 50 and
                   node.history[-1][0] - node.history[0][0] >= 1.8 and
                   all(abs(phi) < math.radians(0.2) and abs(p) < 0.005
                       for _, phi, p in node.history),
                   90.0, 'two seconds of stable zero-roll state')

        state = node.latest
        target_q = quaternion_from_euler(math.radians(10.0), state['pitch'], state['yaw'])
        request = (
            f'name: "auv" position: {{x: {state["x"]:.12f}, y: {state["y"]:.12f}, '
            f'z: {state["z"]:.12f}}} orientation: {{x: {target_q[0]:.12f}, '
            f'y: {target_q[1]:.12f}, z: {target_q[2]:.12f}, w: {target_q[3]:.12f}}}')
        response = subprocess.run([
            'ign', 'service', '-s', '/world/auv_underwater/set_pose',
            '--reqtype', 'ignition.msgs.Pose', '--reptype', 'ignition.msgs.Boolean',
            '--timeout', '3000', '--req', request], cwd=ROOT, env=env,
            text=True, capture_output=True, timeout=8)
        (output.parent / 'set_pose.log').write_text(response.stdout + response.stderr)
        if response.returncode != 0 or 'data: true' not in response.stdout:
            raise RuntimeError(f'Gazebo set_pose failed: {response.stdout} {response.stderr}')
        node.disturbance_seen = True
        spin_until(node, lambda: node.release_time is not None,
                   8.0, '10 degree roll disturbance in odometry')
        release = node.release_time
        spin_until(node, lambda: node.latest is not None and
                   node.latest['sim_t'] >= release + 8.0,
                   45.0, '8 seconds of free-return response')
    finally:
        launch_log.flush()
        stop_group(launch)
        launch_log.close()
        node.destroy_node()
        rclpy.shutdown()

    launch_text = (output.parent / 'launch.log').read_text(errors='replace')
    match = re.search(r'ign gazebo-1\]: process started with pid \[(\d+)\]', launch_text)
    if match is None:
        raise RuntimeError('roll decay launch lacks its own Gazebo process-start PID')
    if match.group(1) in USED_GAZEBO_PIDS:
        raise RuntimeError('roll decay reused a Gazebo PID from this script execution')
    first = next((row for row in node.rows if row[0] >= 0.0), None)
    if first is None or first[0] >= 2.0:
        raise RuntimeError('roll decay did not record a fresh first simulation timestamp < 2 s')

    tmp_path = output.with_suffix(output.suffix + '.tmp')
    with tmp_path.open('w', newline='') as stream:
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow(['sim_t', 't_after_10deg', 'roll_rad', 'p_body_rad_s',
                         'q_body_rad_s', 'r_body_rad_s', 'z_m', 'saturation_scale',
                         'tau_x_cmd_Nm', 'tau_x_applied_Nm'])
        writer.writerows(node.rows)
    tmp_path.replace(output)


def main():
    import argparse

    parser = argparse.ArgumentParser()
    parser.add_argument('--roll-decay', action='store_true',
                        help='run one independent 10 degree roll free-return experiment')
    parser.add_argument('--out', type=Path,
                        default=ROLL_DECAY_OUT / 'roll_decay.csv')
    args = parser.parse_args()
    if args.roll_decay:
        run_roll_decay(args.out)
        return
    if args.out != ROLL_DECAY_OUT / 'roll_decay.csv':
        parser.error('--out is only valid with --roll-decay')

    OUT.mkdir(parents=True, exist_ok=True)
    config_path = ROOT / 'src' / 'auv_control' / 'config' / 'controller.yaml'
    config = yaml.safe_load(config_path.read_text())
    config['depth_attitude_controller']['ros__parameters']['desired_z'] = -40.0
    DEEP_CONFIG.write_text(yaml.safe_dump(config, sort_keys=False))
    results = [run_case(*case) for case in CASES]
    with (OUT / 'summary.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(results[0]),
                                lineterminator='\n')
        writer.writeheader()
        writer.writerows(results)
    for row in results:
        print(' '.join(f'{key}={value}' for key, value in row.items()))


if __name__ == '__main__':
    main()
