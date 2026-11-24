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
                'vy_cmd','vy_meas','wz_cmd','wz_meas','cmd_clamped']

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
        if len(msg.data) == 21: self.latest_state = list(msg.data)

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


def stop_group(process):
    if process and process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try: process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM); process.wait(timeout=5)


def mean(rows, index, lo, hi):
    values = [float(r[index]) for r in rows if lo <= float(r[0]) <= hi]
    return statistics.mean(values) if values else float('nan')


def main():
    parser = argparse.ArgumentParser(); parser.add_argument('--duration', type=float, default=10.0)
    parser.add_argument('--out', type=Path, default=ROOT/'logs'/'t10c'); parser.add_argument('--axis', default='all')
    args = parser.parse_args(); args.out.mkdir(parents=True, exist_ok=True)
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
