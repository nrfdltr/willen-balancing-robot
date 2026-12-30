#!/usr/bin/env python3
"""Repeatable 8s test (hold 2s -> cruise 0.30 m/s 3s -> brake/hold 3s).
Logs motor & battery efficiency metrics for comparing CAD iterations.
Usage: python3 benchmark.py v1_baseline
"""
import csv
import math
import os
import sys
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64


CSV_PATH = os.path.expanduser('~/willen_ws/cad_benchmarks.csv')


class WillenBenchmark(Node):
    def __init__(self, label: str):
        super().__init__('willen_benchmark')
        self.label = label
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.pitch = 0.0
        self.torque = 0.0
        self.wheel_vel = 0.0
        self.samples = []

        self.create_subscription(Float64, '/willen/pitch_deg', self._pitch_cb, 10)
        self.create_subscription(Float64, '/willen/torque_avg', self._tau_cb, 10)
        self.create_subscription(JointState, '/joint_states', self._js_cb, 10)

    def _pitch_cb(self, msg): self.pitch = msg.data
    def _tau_cb(self, msg): self.torque = msg.data

    def _js_cb(self, msg):
        if 'left_wheel_joint' in msg.name and 'right_wheel_joint' in msg.name:
            iL = msg.name.index('left_wheel_joint')
            iR = msg.name.index('right_wheel_joint')
            if len(msg.velocity) > max(iL, iR):
                self.wheel_vel = 0.5 * (msg.velocity[iL] + msg.velocity[iR])

    def send_vel(self, vx):
        t = Twist()
        t.linear.x = float(vx)
        self.cmd_pub.publish(t)

    def run(self):
        # Test profile: (duration_s, target_linear_m_s, phase_name)
        phases = [
            (2.0, 0.00, 'Hold'),
            (3.0, 0.30, 'Cruise 0.30 m/s'),
            (3.0, 0.00, 'Brake & Hold'),
        ]
        dt = 0.02  # 50 Hz logger
        self.get_logger().info(f'Starting benchmark [{self.label}] (8.0 s)...')

        for dur, vx, name in phases:
            self.get_logger().info(f'  Phase: {name}')
            t_end = time.monotonic() + dur
            while time.monotonic() < t_end and rclpy.ok():
                self.send_vel(vx)
                rclpy.spin_once(self, timeout_sec=0.0)
                self.samples.append((self.pitch, self.torque, self.wheel_vel))
                time.sleep(dt)

        self.send_vel(0.0)
        self.report()

    def report(self):
        n = len(self.samples)
        if n == 0:
            self.get_logger().error('No samples collected!')
            return

        peak_pitch = max(abs(p) for p, _, _ in self.samples)
        peak_tau = max(abs(t) for _, t, _ in self.samples)
        rms_tau = math.sqrt(sum(t * t for _, t, _ in self.samples) / n)
        # Total mechanical power across BOTH wheels (|tau * omega| * 2)
        avg_mech_w = sum(2.0 * abs(t * w) for _, t, w in self.samples) / n
        # Thermal/current proxy: I^2*R is proportional to tau_rms^2 (same motor K_t)
        i2r_proxy = rms_tau * rms_tau
        survived = peak_pitch < 40.0

        print('\n=== WILLEN BENCHMARK SUMMARY ===')
        print(f'Iteration      : {self.label}')
        print(f'Survived?      : {"YES" if survived else "NO (tipped!)"}')
        print(f'Peak |pitch|   : {peak_pitch:6.2f} deg')
        print(f'Peak |torque|  : {peak_tau:6.3f} N*m/wheel')
        print(f'RMS torque     : {rms_tau:6.3f} N*m/wheel  (lower = cooler motor & longer battery!)')
        print(f'Avg mech power : {avg_mech_w:6.3f} W (2 wheels)')
        print(f'I^2*R proxy    : {i2r_proxy:6.4f} (N*m)^2   (compare CAD iterations directly!)')
        print(f'Saved to       : {CSV_PATH}\n')

        write_header = not os.path.exists(CSV_PATH)
        with open(CSV_PATH, 'a', newline='') as f:
            w = csv.writer(f)
            if write_header:
                w.writerow(['label', 'survived', 'peak_pitch_deg', 'peak_tau_nm',
                            'rms_tau_nm', 'avg_mech_w', 'i2r_proxy'])
            w.writerow([self.label, survived, f'{peak_pitch:.2f}', f'{peak_tau:.3f}',
                        f'{rms_tau:.3f}', f'{avg_mech_w:.3f}', f'{i2r_proxy:.4f}'])


def main():
    label = sys.argv[1] if len(sys.argv) > 1 else 'v1_baseline'
    rclpy.init()
    node = WillenBenchmark(label)
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
