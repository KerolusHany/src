#!/usr/bin/env python3
"""
task1_control_node.py
─────────────────────
Pure PID lane-following controller for Task 1.

Subscribes:
  /lane_error   std_msgs/Float32   ← lateral pixel error from vision node
  /imu/data     sensor_msgs/Imu    ← heading stabilisation
  /odom         nav_msgs/Odometry  ← detect finish line

Publishes:
  /cmd_vel      geometry_msgs/Twist
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg      import Float32
from sensor_msgs.msg   import Imu
from nav_msgs.msg      import Odometry
from geometry_msgs.msg import Twist
import math


class Task1ControlNode(Node):

    def __init__(self):
        super().__init__('task1_control_node')

        # ── Parameters ───────────────────────────────────────────────
        self.declare_parameter('kp',           0.003)
        self.declare_parameter('ki',           0.0001)
        self.declare_parameter('kd',           0.001)
        self.declare_parameter('windup',       50.0)
        self.declare_parameter('linear_speed', 0.15)
        self.declare_parameter('finish_x',     10.0)
        self.declare_parameter('max_angular',  1.5)

        self._load()

        # ── PID state ────────────────────────────────────────────────
        self._integral   = 0.0
        self._prev_error = 0.0

        # ── Sensor data ──────────────────────────────────────────────
        self.lane_error = 0.0
        self.robot_x    = 0.0
        self.yaw        = 0.0
        self.finished   = False

        # ── Subscribers ──────────────────────────────────────────────
        self.create_subscription(
            Float32, '/lane_error', self._cb_lane, 10)
        self.create_subscription(
            Imu, '/imu/data', self._cb_imu, 10)
        self.create_subscription(
            Odometry, '/odom', self._cb_odom, 10)

        # ── Publisher ────────────────────────────────────────────────
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # ── Live parameter update ────────────────────────────────────
        self.add_on_set_parameters_callback(
            lambda params: [self._load(), 
                            rclpy.node.SetParametersResult(successful=True)][-1])

        # ── 20 Hz loop ───────────────────────────────────────────────
        self.create_timer(0.05, self._loop)

        self.get_logger().info('Task 1 control node started.')
        self.get_logger().info(f'  kp={self.kp}  ki={self.ki}  kd={self.kd}')
        self.get_logger().info(f'  speed={self.spd}  finish_x={self.finish_x}')

    # ── Load / reload params ─────────────────────────────────────────
    def _load(self):
        self.kp        = self.get_parameter('kp').value
        self.ki        = self.get_parameter('ki').value
        self.kd        = self.get_parameter('kd').value
        self.windup    = self.get_parameter('windup').value
        self.spd       = self.get_parameter('linear_speed').value
        self.finish_x  = self.get_parameter('finish_x').value
        self.max_ang   = self.get_parameter('max_angular').value

    # ── Callbacks ────────────────────────────────────────────────────
    def _cb_lane(self, msg: Float32):
        self.lane_error = msg.data

    def _cb_imu(self, msg: Imu):
        q = msg.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.yaw = math.atan2(siny, cosy)

    def _cb_odom(self, msg: Odometry):
        self.robot_x = msg.pose.pose.position.x

    # ── PID ──────────────────────────────────────────────────────────
    def _pid(self, error: float) -> float:
        self._integral += error
        self._integral  = max(-self.windup, min(self.windup, self._integral))
        d               = error - self._prev_error
        self._prev_error = error
        out = self.kp * error + self.ki * self._integral + self.kd * d
        return max(-self.max_ang, min(self.max_ang, out))

    # ── Main loop ────────────────────────────────────────────────────
    def _loop(self):

        # ── Finish check ─────────────────────────────────────────────
        if self.robot_x >= self.finish_x:
            if not self.finished:
                self.finished = True
                self.get_logger().info(f'Finish line reached at x={self.robot_x:.2f} m — STOP')
            self.pub.publish(Twist()) # Publishes zero velocity
            return

        # ── PID on lane error ────────────────────────────────────────
        angular = -self._pid(self.lane_error)

        cmd           = Twist()
        cmd.linear.x  = self.spd
        cmd.angular.z = angular
        self.pub.publish(cmd)

        self.get_logger().info(
            f'x={self.robot_x:.2f}  error={self.lane_error:.1f}px'
            f'  yaw={math.degrees(self.yaw):.1f}°'
            f'  w={angular:.3f}',
            throttle_duration_sec=0.5)


def main(args=None):
    rclpy.init(args=args)
    node = Task1ControlNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()