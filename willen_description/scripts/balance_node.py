#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64


WHEEL_RADIUS = 0.0325  # WILLEN-V1.1: dia 65 mm


def quat_to_rpy(x, y, z, w):
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sinp)
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


def wrap_angle(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def clamp(val, lo, hi):
    return max(lo, min(hi, val))


class WillenBalanceNode(Node):
    def __init__(self):
        super().__init__('willen_balance_node')

        # Inner loop: Balance PID (hardened for ramp climbs & drop landings)
        self.declare_parameter('kp', 3.5)
        self.declare_parameter('ki', 0.0)
        self.declare_parameter('kd', 0.50)
        self.declare_parameter('max_torque', 1.4)      # N*m/wheel (URDF limit is 1.5)

        # Outer loop: Encoder feedback (stops creeping / controls speed)
        self.declare_parameter('kv', 0.018)
        self.declare_parameter('kx', 0.003)
        self.declare_parameter('target_vel', 0.0)
        self.declare_parameter('max_lean_rad', 0.26)   # ~15 deg for ramp climbing

        # Steering + NEW Heading Hold (keeps robot straight over bumps!)
        self.declare_parameter('k_turn', 0.14)
        self.declare_parameter('k_heading', 0.35)      # N*m per rad yaw drift
        self.declare_parameter('max_turn_torque', 0.30)
        self.declare_parameter('target_yaw_rate', 0.0)

        self.integral = 0.0
        self.last_time = None
        self.count = 0

        self.wheel_pos = 0.0
        self.wheel_vel = 0.0
        self.pos_offset = None
        self.holding_pos = True
        self.ramped_vel = 0.0
        self.heading_ref = None

        self.left_pub = self.create_publisher(Float64, '/left_wheel/cmd_torque', 10)
        self.right_pub = self.create_publisher(Float64, '/right_wheel/cmd_torque', 10)
        self.pitch_pub = self.create_publisher(Float64, '/willen/pitch_deg', 10)
        self.tgt_pitch_pub = self.create_publisher(Float64, '/willen/target_pitch_deg', 10)
        self.torque_pub = self.create_publisher(Float64, '/willen/torque_avg', 10)

        self.create_subscription(Imu, '/imu', self.imu_cb, 10)
        self.create_subscription(JointState, '/joint_states', self.js_cb, 10)
        self.create_subscription(Twist, '/cmd_vel', self.cmd_cb, 10)

        self.get_logger().info('Willen Hardened Controller ready! (Heading Hold + Drop Guard)')

    def cmd_cb(self, msg: Twist):
        lin = clamp(msg.linear.x, -0.50, 0.50)
        ang = clamp(msg.angular.z, -2.5, 2.5)
        tgt_w = lin / WHEEL_RADIUS
        self.set_parameters([
            rclpy.parameter.Parameter('target_vel', rclpy.parameter.Parameter.Type.DOUBLE, float(tgt_w)),
            rclpy.parameter.Parameter('target_yaw_rate', rclpy.parameter.Parameter.Type.DOUBLE, float(ang)),
        ])

    def js_cb(self, msg: JointState):
        if 'left_wheel_joint' not in msg.name or 'right_wheel_joint' not in msg.name:
            return
        iL = msg.name.index('left_wheel_joint')
        iR = msg.name.index('right_wheel_joint')
        raw_pos = 0.5 * (msg.position[iL] + msg.position[iR])
        if self.pos_offset is None:
            self.pos_offset = raw_pos
        self.wheel_pos = raw_pos - self.pos_offset
        if len(msg.velocity) > max(iL, iR):
            self.wheel_vel = 0.5 * (msg.velocity[iL] + msg.velocity[iR])

    def publish_wheels(self, left_tau, right_tau):
        ml, mr = Float64(), Float64()
        ml.data, mr.data = float(left_tau), float(right_tau)
        self.left_pub.publish(ml)
        self.right_pub.publish(mr)

    def publish_telemetry(self, pitch_rad, target_pitch_rad, torque_avg):
        mp, mt, mu = Float64(), Float64(), Float64()
        mp.data = math.degrees(pitch_rad)
        mt.data = math.degrees(target_pitch_rad)
        mu.data = float(torque_avg)
        self.pitch_pub.publish(mp)
        self.tgt_pitch_pub.publish(mt)
        self.torque_pub.publish(mu)

    def imu_cb(self, msg: Imu):
        kp = self.get_parameter('kp').value
        ki = self.get_parameter('ki').value
        kd = self.get_parameter('kd').value
        max_tau = self.get_parameter('max_torque').value
        kv = self.get_parameter('kv').value
        kx = self.get_parameter('kx').value
        target_vel = self.get_parameter('target_vel').value
        max_lean = self.get_parameter('max_lean_rad').value
        k_turn = self.get_parameter('k_turn').value
        k_head = self.get_parameter('k_heading').value
        max_turn = self.get_parameter('max_turn_torque').value
        target_yaw = self.get_parameter('target_yaw_rate').value

        q = msg.orientation
        roll, pitch, yaw = quat_to_rpy(q.x, q.y, q.z, q.w)
        pitch_rate = msg.angular_velocity.y
        yaw_rate = msg.angular_velocity.z

        if self.heading_ref is None:
            self.heading_ref = yaw

        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        dt = 0.005 if self.last_time is None else clamp(t - self.last_time, 0.0, 0.05)
        self.last_time = t

        # Safety cutoff if fallen (pitch OR roll > ~45 deg)
        if abs(pitch) > 0.8 or abs(roll) > 0.8:
            self.integral = 0.0
            self.publish_wheels(0.0, 0.0)
            self.publish_telemetry(pitch, 0.0, 0.0)
            return

        # Smooth velocity ramp
        max_accel = 12.0
        dv = clamp(target_vel - self.ramped_vel, -max_accel * dt, max_accel * dt)
        self.ramped_vel += dv

        # Settle-aware home latch
        settled_stop = abs(target_vel) < 0.05 and abs(self.wheel_vel) < 0.4
        if settled_stop and not self.holding_pos:
            self.pos_offset += self.wheel_pos
            self.wheel_pos = 0.0
            self.holding_pos = True
        elif abs(target_vel) >= 0.05:
            self.holding_pos = False

        # Drop / Emergency Recovery Guard:
        # When pitch gets big (> ~12.6 deg), ignore outer loop so 100% of torque catches the fall!
        if abs(pitch) > 0.22:
            target_pitch = 0.0
        else:
            vel_err = clamp(self.wheel_vel - self.ramped_vel, -15.0, 15.0)
            pos_err = self.wheel_pos if self.holding_pos else 0.0
            target_pitch = clamp(-(kv * vel_err + kx * pos_err), -max_lean, max_lean)

        # Inner balance PID
        error = pitch - target_pitch
        self.integral = clamp(self.integral + error * dt, -0.5, 0.5)
        balance_tau = kp * error + ki * self.integral + kd * pitch_rate

        # Heading Hold when driving straight; rate control when actively turning
        if abs(target_yaw) < 0.05:
            head_err = wrap_angle(self.heading_ref - yaw)
            turn_tau = clamp(k_head * head_err - k_turn * yaw_rate, -max_turn, max_turn)
        else:
            self.heading_ref = yaw  # follow new heading after user finishes turning
            turn_tau = clamp(k_turn * (target_yaw - yaw_rate), -max_turn, max_turn)

        left_tau = clamp(balance_tau - turn_tau, -max_tau, max_tau)
        right_tau = clamp(balance_tau + turn_tau, -max_tau, max_tau)

        self.publish_wheels(left_tau, right_tau)
        self.publish_telemetry(pitch, target_pitch, 0.5 * (left_tau + right_tau))

        self.count += 1
        if self.count % 50 == 0:
            self.get_logger().info(
                f'p={math.degrees(pitch):+5.1f} r={math.degrees(roll):+5.1f} '
                f'dy={math.degrees(wrap_angle(yaw - self.heading_ref)):+5.1f} | '
                f'v={self.wheel_vel:+5.2f} | tau=({left_tau:+.2f},{right_tau:+.2f})'
            )


def main():
    rclpy.init()
    node = WillenBalanceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_wheels(0.0, 0.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
