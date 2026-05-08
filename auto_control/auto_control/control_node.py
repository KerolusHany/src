#!/usr/bin/env python3
"""
control_node.py
───────────────────────────────────────────────────────────────────────
Unified control node for Task 1 (lane following) and Task 2 (obstacle
avoidance with lane switching).

Subscriptions
  /lane_error                     std_msgs/Float32     ← from lane_detection_node
  /ultrasonic/front_center/range  sensor_msgs/Range    ← from scan_to_range
  /ultrasonic/front_left/range    sensor_msgs/Range
  /ultrasonic/front_right/range   sensor_msgs/Range
  /imu/data                       sensor_msgs/Imu      ← heading stabilisation
  /odom                           nav_msgs/Odometry    ← position tracking

Publications
  /cmd_vel                        geometry_msgs/Twist

ROS Parameters  (all tunable live with ros2 param set)
  mode               string   lane_follow | avoid | manual | stop
  pid.kp / ki / kd   float
  task.linear_speed  float
  task.obstacle_dist_thresh  float
  task.lane_width    float
  task.finish_x      float
  task.switch_angular_speed  float
"""

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter

from std_msgs.msg      import Float32
from sensor_msgs.msg   import Range, Imu
from nav_msgs.msg      import Odometry
from geometry_msgs.msg import Twist

from enum import Enum, auto
import math


# ══════════════════════════════════════════════════════════════════════
#  FSM States
# ══════════════════════════════════════════════════════════════════════
class State(Enum):
    LANE_FOLLOW  = auto()   # PID lane keeping
    SWITCH_LEFT  = auto()   # right lane → left lane
    SWITCH_RIGHT = auto()   # left  lane → right lane
    FINISHED     = auto()   # past finish line → stop


# ══════════════════════════════════════════════════════════════════════
#  PID Controller (single axis)
# ══════════════════════════════════════════════════════════════════════
class PID:
    def __init__(self, kp: float, ki: float, kd: float, windup: float = 50.0):
        self.kp      = kp
        self.ki      = ki
        self.kd      = kd
        self.windup  = windup
        self._integral   = 0.0
        self._prev_error = 0.0

    def reset(self):
        self._integral   = 0.0
        self._prev_error = 0.0

    def compute(self, error: float) -> float:
        self._integral  += error
        self._integral   = max(-self.windup,
                               min(self.windup, self._integral))
        derivative       = error - self._prev_error
        self._prev_error = error
        return (self.kp * error
                + self.ki * self._integral
                + self.kd * derivative)


# ══════════════════════════════════════════════════════════════════════
#  Control Node
# ══════════════════════════════════════════════════════════════════════
class ControlNode(Node):

    def __init__(self):
        super().__init__('control_node')

        # ── Declare ROS parameters ────────────────────────────────────
        self.declare_parameter('mode',                     'lane_follow')

        # PID
        self.declare_parameter('pid.kp',                   0.003)
        self.declare_parameter('pid.ki',                   0.0001)
        self.declare_parameter('pid.kd',                   0.001)
        self.declare_parameter('pid.windup_limit',         50.0)

        # Velocity limits
        self.declare_parameter('max_linear_velocity',      0.5)
        self.declare_parameter('max_angular_velocity',     1.5)

        # Task parameters
        self.declare_parameter('task.linear_speed',        0.15)
        self.declare_parameter('task.obstacle_dist_thresh',0.60)
        self.declare_parameter('task.lane_width',          0.40)
        self.declare_parameter('task.finish_x',            9.80)
        self.declare_parameter('task.switch_angular_speed',0.40)

        # ── Load parameters ───────────────────────────────────────────
        self._load_params()

        # ── PID object ────────────────────────────────────────────────
        self.pid = PID(self.Kp, self.Ki, self.Kd, self.windup)

        # ── Sensor state ──────────────────────────────────────────────
        self.lane_error       = 0.0
        self.dist_center      = 999.0
        self.dist_left        = 999.0
        self.dist_right       = 999.0
        self.robot_x          = 0.0
        self.robot_y          = 0.0
        self.yaw              = 0.0     # radians, from IMU

        # ── FSM state ─────────────────────────────────────────────────
        self.fsm_state        = State.LANE_FOLLOW
        self.current_lane     = 'right'
        self.switch_start_y   = 0.0

        # ── Subscribers ───────────────────────────────────────────────
        self.create_subscription(
            Float32, '/lane_error',
            self._cb_lane_error, 10)

        self.create_subscription(
            Range, '/ultrasonic/front_center/range',
            self._cb_range_center, 10)

        self.create_subscription(
            Range, '/ultrasonic/front_left/range',
            self._cb_range_left, 10)

        self.create_subscription(
            Range, '/ultrasonic/front_right/range',
            self._cb_range_right, 10)

        self.create_subscription(
            Imu, '/imu/data',
            self._cb_imu, 10)

        self.create_subscription(
            Odometry, '/odom',
            self._cb_odom, 10)

        # ── Publisher ─────────────────────────────────────────────────
        self.pub_vel = self.create_publisher(Twist, '/cmd_vel', 10)

        # ── Parameter change callback ─────────────────────────────────
        self.add_on_set_parameters_callback(self._on_param_change)

        # ── 20 Hz control loop ────────────────────────────────────────
        self.create_timer(0.05, self._control_loop)

        self.get_logger().info(
            f'Control node ready  |  mode = "{self.mode}"')
        self.get_logger().info(
            'Change mode:  ros2 param set /control_node mode avoid')

    # ══════════════════════════════════════════════════════════════════
    #  Parameter helpers
    # ══════════════════════════════════════════════════════════════════
    def _load_params(self):
        self.mode     = self.get_parameter('mode').value

        self.Kp       = self.get_parameter('pid.kp').value
        self.Ki       = self.get_parameter('pid.ki').value
        self.Kd       = self.get_parameter('pid.kd').value
        self.windup   = self.get_parameter('pid.windup_limit').value

        self.max_lin  = self.get_parameter('max_linear_velocity').value
        self.max_ang  = self.get_parameter('max_angular_velocity').value

        self.spd      = self.get_parameter('task.linear_speed').value
        self.obs_thr  = self.get_parameter('task.obstacle_dist_thresh').value
        self.lane_w   = self.get_parameter('task.lane_width').value
        self.finish_x = self.get_parameter('task.finish_x').value
        self.sw_ang   = self.get_parameter('task.switch_angular_speed').value

    def _on_param_change(self, params):
        for p in params:
            self.get_logger().info(f'Param updated: {p.name} = {p.value}')
        self._load_params()
        # update PID gains live
        self.pid.kp     = self.Kp
        self.pid.ki     = self.Ki
        self.pid.kd     = self.Kd
        self.pid.windup = self.windup
        return rclpy.node.SetParametersResult(successful=True)

    # ══════════════════════════════════════════════════════════════════
    #  Sensor callbacks
    # ══════════════════════════════════════════════════════════════════
    def _cb_lane_error(self, msg: Float32):
        self.lane_error = msg.data

    def _cb_range_center(self, msg: Range):
        self.dist_center = msg.range
        if msg.range < self.obs_thr:
            self.get_logger().info(
                f'[CENTER] obstacle at {msg.range:.2f} m', throttle_duration_sec=1.0)

    def _cb_range_left(self, msg: Range):
        self.dist_left = msg.range

    def _cb_range_right(self, msg: Range):
        self.dist_right = msg.range

    def _cb_imu(self, msg: Imu):
        # Extract yaw from quaternion
        q  = msg.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.yaw  = math.atan2(siny_cosp, cosy_cosp)

    def _cb_odom(self, msg: Odometry):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y

    # ══════════════════════════════════════════════════════════════════
    #  Utility
    # ══════════════════════════════════════════════════════════════════
    def _publish(self, linear: float, angular: float):
        cmd           = Twist()
        cmd.linear.x  = max(-self.max_lin, min(self.max_lin,  linear))
        cmd.angular.z = max(-self.max_ang, min(self.max_ang, angular))
        self.pub_vel.publish(cmd)

    def _stop(self):
        self.pub_vel.publish(Twist())

    # ══════════════════════════════════════════════════════════════════
    #  Main control loop
    # ══════════════════════════════════════════════════════════════════
    def _control_loop(self):
        if self.mode == 'lane_follow':
            self._task1_lane_follow()

        elif self.mode == 'avoid':
            self._task2_avoid()

        elif self.mode == 'manual':
            self._manual_forward()

        elif self.mode == 'stop':
            self._stop()

        else:
            self.get_logger().warn(
                f'Unknown mode "{self.mode}". '
                'Options: lane_follow | avoid | manual | stop',
                throttle_duration_sec=3.0)
            self._stop()

    # ══════════════════════════════════════════════════════════════════
    #  Task 1 — PID lane following
    # ══════════════════════════════════════════════════════════════════
    def _task1_lane_follow(self):
        if self.robot_x >= self.finish_x:
            self._stop()
            self.get_logger().info(
                'Task 1 complete — finish line reached!', once=True)
            return

        angular = -self.pid.compute(self.lane_error)
        angular  = max(-self.max_ang, min(self.max_ang, angular))
        self._publish(self.spd, angular)

    # ══════════════════════════════════════════════════════════════════
    #  Task 2 — Obstacle avoidance FSM
    # ══════════════════════════════════════════════════════════════════
    def _task2_avoid(self):

        # ── Check finish ──────────────────────────────────────────────
        if self.fsm_state == State.FINISHED:
            self._stop()
            return

        if self.robot_x >= self.finish_x:
            self.fsm_state = State.FINISHED
            self.get_logger().info('Task 2 complete — finish line reached!')
            self._stop()
            return

        # ── LANE_FOLLOW ───────────────────────────────────────────────
        if self.fsm_state == State.LANE_FOLLOW:

            obstacle_ahead = self.dist_center < self.obs_thr

            if obstacle_ahead:
                if self.current_lane == 'right':
                    self.get_logger().info(
                        f'Obstacle at {self.dist_center:.2f} m → switching LEFT')
                    self.fsm_state = State.SWITCH_LEFT
                else:
                    self.get_logger().info(
                        f'Obstacle at {self.dist_center:.2f} m → switching RIGHT')
                    self.fsm_state = State.SWITCH_RIGHT

                self.switch_start_y = self.robot_y
                self.pid.reset()
                return

            # Normal lane-follow PID
            angular = -self.pid.compute(self.lane_error)
            angular  = max(-self.max_ang, min(self.max_ang, angular))
            self._publish(self.spd, angular)

        # ── SWITCH_LEFT  (y increases in ROS frame) ───────────────────
        elif self.fsm_state == State.SWITCH_LEFT:
            lateral = self.robot_y - self.switch_start_y

            if lateral >= self.lane_w:
                self.current_lane = 'left'
                self.fsm_state    = State.LANE_FOLLOW
                self.pid.reset()
                self.get_logger().info('Lane change complete → now in LEFT lane')
                return

            progress = min(lateral / self.lane_w, 1.0)
            self.get_logger().info(
                f'Switching LEFT  {progress*100:.0f}%  y={self.robot_y:.3f}',
                throttle_duration_sec=0.5)
            self._publish(self.spd, self.sw_ang)

        # ── SWITCH_RIGHT  (y decreases in ROS frame) ──────────────────
        elif self.fsm_state == State.SWITCH_RIGHT:
            lateral = self.switch_start_y - self.robot_y

            if lateral >= self.lane_w:
                self.current_lane = 'right'
                self.fsm_state    = State.LANE_FOLLOW
                self.pid.reset()
                self.get_logger().info('Lane change complete → now in RIGHT lane')
                return

            progress = min(lateral / self.lane_w, 1.0)
            self.get_logger().info(
                f'Switching RIGHT  {progress*100:.0f}%  y={self.robot_y:.3f}',
                throttle_duration_sec=0.5)
            self._publish(self.spd, -self.sw_ang)

    # ══════════════════════════════════════════════════════════════════
    #  Manual — constant forward (for testing / tuning)
    # ══════════════════════════════════════════════════════════════════
    def _manual_forward(self):
        self._publish(self.spd, 0.0)


# ══════════════════════════════════════════════════════════════════════
def main(args=None):
    rclpy.init(args=args)
    node = ControlNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()