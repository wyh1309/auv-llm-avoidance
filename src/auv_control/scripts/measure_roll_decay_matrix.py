#!/usr/bin/env python3
"""Capture independent roll free-return runs for the T10 closure matrix."""
import argparse
import csv
import math
import os
import re
import signal
import subprocess
import time
from pathlib import Path

import yaml
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

SCRIPT_PATH = Path(__file__).resolve()
ROOT = next((parent for parent in SCRIPT_PATH.parents
             if (parent / 'src/auv_control').is_dir()),
            Path(os.environ.get('AUV_WS_ROOT', '/home/yihan/auv_ws')))
BASE_CONFIG = ROOT / 'src/auv_control/config/controller.yaml'
FIELDS = [
    'sim_t', 't_after_10deg', 'roll_rad', 'p_body_rad_s', 'q_body_rad_s',
    'r_body_rad_s', 'z_m', 'saturation_scale', 'tau_x_cmd_Nm',
    'tau_x_applied_Nm', 'pulse_active', 'pulse_torque_Nm',
]


def euler_roll(q):
    return math.atan2(2.0 * (q.w * q.x + q.y * q.z),
                      1.0 - 2.0 * (q.x * q.x + q.y * q.y))


def body_rates(q, omega):
    # Rotate world-frame angular velocity by the inverse pose quaternion.
    qx, qy, qz, qw = -q.x, -q.y, -q.z, q.w
    vx, vy, vz = omega.x, omega.y, omega.z
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    return (vx + qw * tx + qy * tz - qz * ty,
            vy + qw * ty + qz * tx - qx * tz,
            vz + qw * tz + qx * ty - qy * tx)


def quaternion_from_euler(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


class Capture(Node):
    def __init__(self):
        super().__init__('t10_roll_decay_matrix_recorder')
        self.latest = None
        self.history = []
        self.rows = []
        self.release_stamp = None
        self.threshold_rad = None
        self.release_armed = False
        self.saturation = 1.0
        self.tau_x_cmd = 0.0
        self.tau_x_applied = 0.0
        self.state_count = 0
        self.pulse_active = False
        self.pulse_torque = 0.0
        self.pulse_started = False
        self.pulse_end_stamp = None
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.on_odom, 20)
        self.state_sub = self.create_subscription(
            Float64MultiArray, '/controller_state', self.on_state, 20)
        self.pulse_sub = self.create_subscription(
            Float64MultiArray, '/roll_torque_pulse_state', self.on_pulse_state, 20)

    def on_state(self, msg):
        if len(msg.data) != 29:
            return
        self.saturation = float(msg.data[9])
        self.tau_x_cmd = float(msg.data[23])
        self.tau_x_applied = float(msg.data[25])
        self.state_count += 1

    def on_pulse_state(self, msg):
        if len(msg.data) != 3:
            return
        stamp, active, torque = map(float, msg.data)
        active_now = active >= 0.5
        if active_now:
            self.pulse_started = True
        elif self.pulse_started and self.pulse_end_stamp is None:
            self.pulse_end_stamp = stamp
        self.pulse_active = active_now
        self.pulse_torque = torque

    def on_odom(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        pose, twist = msg.pose.pose, msg.twist.twist
        roll = euler_roll(pose.orientation)
        p, q, r = body_rates(pose.orientation, twist.angular)
        sample = {'sim_t': stamp, 'roll': roll, 'p': p, 'q': q, 'r': r,
                  'z': pose.position.z}
        self.latest = sample
        sample.update({
            'x': pose.position.x, 'y': pose.position.y,
            'qx': pose.orientation.x, 'qy': pose.orientation.y,
            'qz': pose.orientation.z, 'qw': pose.orientation.w,
        })
        self.history.append(sample)
        while self.history and stamp - self.history[0]['sim_t'] > 2.2:
            self.history.pop(0)
        if self.release_armed and self.release_stamp is None and \
                self.pulse_end_stamp is not None and stamp >= self.pulse_end_stamp:
            self.release_stamp = stamp
        if self.release_armed and self.release_stamp is None and \
                self.threshold_rad is not None and \
                abs(roll) >= self.threshold_rad:
            self.release_stamp = stamp
        relative = '' if self.release_stamp is None else stamp - self.release_stamp
        self.rows.append([
            stamp, relative, roll, p, q, r, pose.position.z,
            self.saturation, self.tau_x_cmd, self.tau_x_applied,
            int(self.pulse_active), self.pulse_torque,
        ])


def spin_until(node, predicate, launch, timeout, label):
    deadline = time.monotonic() + timeout
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)
        if launch.poll() is not None:
            raise RuntimeError(f'Gazebo exited while waiting for {label}: {launch.returncode}')
        if predicate():
            return
    raise TimeoutError(f'timed out waiting for {label}')


def stop_group(proc):
    if proc is not None and proc.poll() is None:
        os.killpg(proc.pid, signal.SIGINT)
        try:
            proc.wait(timeout=12)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGTERM)
            proc.wait(timeout=5)


def atomic_csv(path, rows):
    tmp = path.with_suffix(path.suffix + '.tmp')
    with tmp.open('w', newline='') as stream:
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow(FIELDS)
        writer.writerows(rows)
    tmp.replace(path)


def write_yaml(path, payload):
    tmp = path.with_suffix(path.suffix + '.tmp')
    tmp.write_text(yaml.safe_dump(payload, sort_keys=False))
    tmp.replace(path)


def run_trial(out_dir, label, amplitude_deg, kp, kd=0.746,
              excite='pose', pulse_torque_nm=2.0, pulse_duration_s=0.05,
              pulse_start_delay_s=7.0):
    out_dir.mkdir(parents=True, exist_ok=True)
    output = out_dir / 'response.csv'
    if output.exists():
        raise FileExistsError(f'refusing to overwrite {output}')

    config = yaml.safe_load(BASE_CONFIG.read_text())
    params = config['depth_attitude_controller']['ros__parameters']
    params['desired_z'] = -8.0
    params['desired_roll'] = 0.0
    params['roll']['kp'] = kp
    params['roll']['ki'] = 0.0
    params['roll']['kd'] = kd
    params['roll_torque_pulse_enabled'] = excite == 'torque-pulse'
    params['roll_torque_pulse_nm'] = pulse_torque_nm
    params['roll_torque_pulse_duration'] = pulse_duration_s
    params['roll_torque_pulse_start_delay'] = pulse_start_delay_s
    config_path = out_dir / 'controller_runtime.yaml'
    write_yaml(config_path, config)

    env = os.environ.copy()
    env['ROS_LOG_DIR'] = '/tmp/ros-log'
    Path(env['ROS_LOG_DIR']).mkdir(parents=True, exist_ok=True)
    launch_log_path = out_dir / 'launch.log'
    launch_log = launch_log_path.open('w')
    launch = subprocess.Popen([
        'ros2', 'launch', 'auv_description', 'gazebo_auv_fortress.launch.py',
        'world_name:=auv_underwater', 'spawn_z:=-8.0',
        'enable_controller:=true', 'headless:=true',
        f'controller_config:={config_path}',
    ], cwd=ROOT, stdout=launch_log, stderr=subprocess.STDOUT,
        start_new_session=True, env=env)
    node = Capture()
    try:
        spin_until(node, lambda: node.latest is not None, launch, 90, 'first odometry')
        spin_until(
            node, lambda: node.latest['sim_t'] >= 5.0 and len(node.history) > 60 and
            node.history[-1]['sim_t'] - node.history[0]['sim_t'] >= 1.8 and
            all(abs(s['roll']) < math.radians(0.2) and abs(s['p']) < 0.005
                for s in node.history),
            launch, 90, '5 s startup and stable roll window')
        pre_release = {
            'sim_t': node.latest['sim_t'], 'roll_rad': node.latest['roll'],
            'p_body_rad_s': node.latest['p'], 'tau_x_cmd_Nm': node.tau_x_cmd,
            'tau_x_applied_Nm': node.tau_x_applied,
        }
        if abs(pre_release['tau_x_applied_Nm']) > 0.02:
            raise RuntimeError(f'nonzero actuator torque before disturbance: {pre_release}')

        node.release_armed = True
        if excite == 'pose':
            state = node.latest
            qx0, qy0, qz0, qw0 = state['qx'], state['qy'], state['qz'], state['qw']
            sin_pitch = 2.0 * (qw0 * qy0 - qz0 * qx0)
            pitch = math.asin(max(-1.0, min(1.0, sin_pitch)))
            yaw = math.atan2(2.0 * (qw0 * qz0 + qx0 * qy0),
                             1.0 - 2.0 * (qy0 * qy0 + qz0 * qz0))
            qx, qy, qz, qw = quaternion_from_euler(math.radians(amplitude_deg), pitch, yaw)
            request = (
                f'name: "auv" position: {{x: {state["x"]:.12f}, '
                f'y: {state["y"]:.12f}, z: {state["z"]:.12f}}} '
                f'orientation: {{x: {qx:.12f}, y: {qy:.12f}, z: {qz:.12f}, w: {qw:.12f}}}')
            node.threshold_rad = math.radians(amplitude_deg * 0.85)
            response = subprocess.run([
                'ign', 'service', '-s', '/world/auv_underwater/set_pose',
                '--reqtype', 'ignition.msgs.Pose', '--reptype', 'ignition.msgs.Boolean',
                '--timeout', '3000', '--req', request], cwd=ROOT, env=env,
                text=True, capture_output=True, timeout=8)
            (out_dir / 'set_pose.log').write_text(response.stdout + response.stderr)
            if response.returncode != 0 or 'data: true' not in response.stdout:
                raise RuntimeError(f'set_pose failed: {response.stdout}\n{response.stderr}')
            spin_until(node, lambda: node.release_stamp is not None,
                       launch, 8, 'first threshold-crossing release frame')
        elif excite == 'torque-pulse':
            spin_until(node, lambda: node.pulse_started, launch, 30,
                       'runtime torque pulse start')
            spin_until(node, lambda: node.pulse_end_stamp is not None,
                       launch, 10, 'runtime torque pulse release')
            spin_until(node, lambda: node.release_stamp is not None,
                       launch, 2, 'first odometry frame after pulse release')
        else:
            raise ValueError(f'unknown excitation mode: {excite}')
        release = node.release_stamp
        spin_until(node, lambda: node.latest['sim_t'] >= release + 10.0,
                   launch, 45, '10 s release response')
    except Exception:
        if node.rows:
            atomic_csv(out_dir / 'response.partial.csv', node.rows)
        raise
    finally:
        node.destroy_node()
        stop_group(launch)
        launch_log.flush()
        launch_log.close()

    launch_text = launch_log_path.read_text(errors='replace')
    match = re.search(r'ign gazebo-1\]: process started with pid \[(\d+)\]', launch_text)
    if not match:
        raise RuntimeError(f'{out_dir}: launch log lacks its own Gazebo PID line')
    stamps = [float(row[0]) for row in node.rows]
    if not stamps or stamps[0] >= 2.0:
        raise RuntimeError(f'{out_dir}: first CSV simulation timestamp is not <2 s')
    if len({match.group(1)}) != 1:
        raise RuntimeError(f'{out_dir}: invalid Gazebo PID')
    release_rows = [row for row in node.rows if row[1] != '']
    if len(release_rows) < 450 or float(release_rows[-1][1]) < 9.95:
        raise RuntimeError(f'{out_dir}: incomplete 10 s release record')
    post_stamps = [float(row[0]) for row in release_rows]
    frame_steps = [round((b - a) * 50) for a, b in zip(post_stamps, post_stamps[1:])]
    if not frame_steps or any(step != 1 for step in frame_steps):
        raise RuntimeError(f'{out_dir}: release CSV has non-contiguous odometry frames')
    first_three_p = [abs(float(row[3])) for row in release_rows[:3]]
    first_three_tau = [abs(float(row[8])) for row in release_rows[:3]]
    pulse_peak = max(
        abs(math.degrees(float(row[2]))) for row in release_rows
        if float(row[0]) <= release + 2.0) if excite == 'torque-pulse' else 0.0
    if excite == 'torque-pulse' and max(first_three_p, default=0.0) > 2.0:
        atomic_csv(out_dir / 'response.rejected.csv', node.rows)
        raise RuntimeError(
            f'{out_dir}: torque pulse too large; first-three |p| '
            f'{max(first_three_p):.4g} rad/s exceeds 2.0')
    if excite == 'torque-pulse' and not 9.0 <= pulse_peak <= 11.0:
        atomic_csv(out_dir / 'response.rejected.csv', node.rows)
        raise RuntimeError(
            f'{out_dir}: pulse peak {pulse_peak:.3f} deg is outside 10 +/- 1 deg')

    atomic_csv(output, node.rows)
    write_yaml(out_dir / 'run.yaml', {
        'group': label, 'amplitude_deg': amplitude_deg, 'roll_kp_runtime': kp,
        'roll_ki_runtime': 0.0, 'roll_kd_runtime': kd,
        'spawn_z_m': -8.0, 'desired_z_m': -8.0, 'desired_roll_rad': 0.0,
        'startup_min_sim_s': 5.0, 'release_duration_s': 10.0,
        'excitation': excite, 'pulse_torque_Nm': pulse_torque_nm if excite == 'torque-pulse' else 0.0,
        'pulse_duration_s': pulse_duration_s if excite == 'torque-pulse' else 0.0,
        'pulse_frames': math.ceil(pulse_duration_s / 0.02) if excite == 'torque-pulse' else 0,
        'pulse_start_delay_s': pulse_start_delay_s if excite == 'torque-pulse' else 0.0,
        'release_rule': ('first odometry sample at/after controller pulse inactive timestamp'
                         if excite == 'torque-pulse' else
                         'first odometry sample with |roll| >= 85% of requested amplitude'),
        'release_sim_t': release, 'pre_release': pre_release,
        'first_sim_t': stamps[0], 'last_sim_t': stamps[-1], 'rows': len(node.rows),
        'gazebo_pid': match.group(1), 'post_release_frames_contiguous': True,
        'saturation_min': min(float(row[7]) for row in release_rows),
        'peak_abs_roll_deg': max(abs(math.degrees(float(row[2]))) for row in release_rows),
        'first_three_release_abs_p_rad_s': first_three_p,
        'first_three_release_abs_tau_x_cmd_Nm': first_three_tau,
        'peak_abs_roll_deg': max(abs(math.degrees(float(row[2]))) for row in release_rows),
        'peak_pulse_window_abs_roll_deg': max(
            abs(math.degrees(float(row[2]))) for row in node.rows
            if release <= float(row[0]) <= release + 2.0),
        'peak_roll_after_pulse_deg': max(
            abs(math.degrees(float(row[2]))) for row in node.rows
            if float(row[0]) >= release),
        'max_abs_p_rad_s': max(abs(float(row[3])) for row in release_rows),
    })
    print(f'{out_dir}: pid={match.group(1)} first_sim_t={stamps[0]:.3f} '
          f'release={release:.3f} rows={len(node.rows)} post_rows={len(release_rows)} '
          f'tau_applied_before={pre_release["tau_x_applied_Nm"]:.6g}', flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', type=Path, default=ROOT / 'logs/t10_roll_decay_z8')
    parser.add_argument('--runs-per-group', type=int, default=3)
    parser.add_argument('--start-run', type=int, default=1,
                        help='first run number; use for non-overwriting retries')
    parser.add_argument('--only', choices=['A', 'B', 'C'])
    parser.add_argument('--roll-kd', type=float, default=0.746,
                        help='runtime roll derivative gain override')
    parser.add_argument('--excite', choices=['pose', 'torque-pulse'], default='pose')
    parser.add_argument('--pulse-torque-nm', type=float, default=2.0)
    parser.add_argument('--pulse-duration-s', type=float, default=0.05)
    parser.add_argument('--pulse-start-delay-s', type=float, default=7.0)
    parser.add_argument('--group', choices=['A', 'B', 'C', 'D', 'P'], default=None,
                        help='D is the active-controller pulse group; P is kp=0 passive reference')
    args = parser.parse_args()
    if args.runs_per_group < 1 or args.start_run < 1:
        parser.error('--runs-per-group and --start-run must be positive')
    groups = [('A', 10.0, 1.0), ('B', 5.0, 1.0), ('C', 10.0, 0.0)]
    if args.group == 'D':
        groups = [('D', 10.0, 1.0)]
    elif args.group == 'P':
        groups = [('P', 10.0, 0.0)]
    if args.only:
        groups = [group for group in groups if group[0] == args.only]
    rclpy.init()
    try:
        for label, amp, kp in groups:
            for repeat in range(args.start_run, args.start_run + args.runs_per_group):
                run_trial(args.out / f'{label}_{amp:g}deg' / f'run{repeat}',
                          label, amp, kp, args.roll_kd, args.excite,
                          args.pulse_torque_nm, args.pulse_duration_s,
                          args.pulse_start_delay_s)
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
