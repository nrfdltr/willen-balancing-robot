#!/usr/bin/env python3
"""Runs the 3-lane obstacle course N times and prints a pass-rate scorecard."""
import math, os, signal, subprocess, sys, time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu

ROBOTS = ['willen_jump', 'willen_half', 'willen_bump']

def quat_to_rpy(x, y, z, w):
    roll = math.atan2(2*(w*x + y*z), 1 - 2*(x*x + y*y))
    sinp = max(-1.0, min(1.0, 2*(w*y - z*x)))
    pitch = math.asin(sinp)
    yaw = math.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)

class Monitor(Node):
    def __init__(self):
        super().__init__('obstacle_monitor')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.stats = {r: {'max_p': 0.0, 'max_r': 0.0, 'yaw0': None, 'yaw': 0.0, 'fell': False} for r in ROBOTS}
        for r in ROBOTS:
            self.create_subscription(Imu, f'/{r}/imu', lambda m, r=r: self.cb(r, m), 10)

    def cb(self, r, msg):
        roll, pitch, yaw = quat_to_rpy(msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w)
        s = self.stats[r]
        s['max_p'] = max(s['max_p'], abs(pitch))
        s['max_r'] = max(s['max_r'], abs(roll))
        if s['yaw0'] is None:
            s['yaw0'] = yaw
        s['yaw'] = yaw
        if abs(pitch) > 45.0 or abs(roll) > 45.0:
            s['fell'] = True

    def drive(self, vx, dur):
        t = Twist(); t.linear.x = float(vx)
        end = time.monotonic() + dur
        while time.monotonic() < end and rclpy.ok():
            self.cmd_pub.publish(t)
            rclpy.spin_once(self, timeout_sec=0.02)

def run_trial(idx):
    print(f'\n--- Trial {idx} starting ---')
    proc = subprocess.Popen(
        ['bash', '-ic', 'ros2 launch willen_description multi_sim.launch.py'],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, preexec_fn=os.setsid
    )
    time.sleep(10.0)  # wait for Gazebo + 3 robots to spawn & settle
    mon = Monitor()
    try:
        mon.drive(0.0, 3.0)   # hold upright
        mon.drive(0.32, 30.0)  # drive all 3 straight into obstacles
        mon.drive(0.0, 2.5)
        return mon.stats
    finally:
        mon.destroy_node()
        os.killpg(os.getpgid(proc.pid), signal.SIGINT)
        time.sleep(2.5)

def main():
    trials = int(sys.argv[1]) if len(sys.argv) > 1 else 5
    rclpy.init()
    wins = {r: 0 for r in ROBOTS}
    for i in range(1, trials + 1):
        res = run_trial(i)
        for r in ROBOTS:
            s = res[r]
            dyaw = (s['yaw'] - (s['yaw0'] or 0.0) + 180) % 360 - 180
            ok = not s['fell']
            if ok: wins[r] += 1
            print(f"  {r:12s}: {'SURVIVED' if ok else 'FELL    '} | maxP={s['max_p']:5.1f} deg | maxR={s['max_r']:5.1f} deg | yawDrift={dyaw:+5.1f} deg")
    print('\n=== PASS RATE SUMMARY ===')
    for r in ROBOTS:
        print(f'  {r:12s}: {wins[r]}/{trials} survived')
    rclpy.shutdown()

if __name__ == '__main__':
    main()
