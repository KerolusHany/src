#!/usr/bin/env python3
"""
task2_control_node.py  –  FIXED lane-switch version
────────────────────────────────────────────────────
Root cause of the original bug:
  - Fixed angular speed during switch overshoots badly
  - Robot ends up pointing backward after the switch

Fix:
  - Lane switch is now a 3-phase heading-controlled manoeuvre
    Phase 1: rotate to +/-SWITCH_HEADING_DEG
    Phase 2: drive forward holding that heading until target Y reached
    Phase 3: rotate back to 0 deg (align with road)
  - All phases use IMU yaw feedback
  - Target Y is computed from odometry at switch start
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg      import Float32, String
from sensor_msgs.msg   import Range, Imu
from nav_msgs.msg      import Odometry
from geometry_msgs.msg import Twist
from enum import Enum, auto
import math


# ── FSM states ────────────────────────────────────────────────────────
class State(Enum):
    LANE_FOLLOW   = auto()
    SW_STEER_OUT  = auto()   # Phase 1: rotate to switch heading
    SW_TRANSLATE  = auto()   # Phase 2: drive sideways to target Y
    SW_STEER_IN   = auto()   # Phase 3: rotate back to 0 heading
    FINISHED      = auto()


class Task2ControlNode(Node):

    def __init__(self):
        super().__init__('task2_control_node')

        # ── Parameters ──────────────────────────────────────────────
        self.declare_parameter('kp',                    0.003)
        self.declare_parameter('ki',                    0.0001)
        self.declare_parameter('kd',                    0.001)
        self.declare_parameter('windup',                50.0)
        self.declare_parameter('linear_speed',          0.15)
        self.declare_parameter('max_angular',           1.0)
        self.declare_parameter('obstacle_dist_thresh',  0.55)
        self.declare_parameter('lane_width',            0.40)
        self.declare_parameter('finish_x',              9.80)

        # Switch tuning
        self.declare_parameter('switch_heading_deg',    25.0)  # target yaw during switch
        self.declare_parameter('switch_heading_kp',     2.5)   # P gain for heading control
        self.declare_parameter('switch_align_tol_deg',  3.0)   # deg tolerance for alignment
        self.declare_parameter('switch_y_tolerance',    0.03)  # m tolerance for target Y

        self._load()

        # ── PID state ────────────────────────────────────────────────
        self._integral   = 0.0
        self._prev_error = 0.0

        # ── Sensor state ─────────────────────────────────────────────
        self.lane_error  = 0.0
        self.dist_center = 999.0
        self.dist_left   = 999.0
        self.dist_right  = 999.0
        self.robot_x     = 0.0
        self.robot_y     = 0.0
        self.yaw         = 0.0   # radians, from IMU

        # ── FSM ──────────────────────────────────────────────────────
        self.state          = State.LANE_FOLLOW
        self.current_lane   = 'right'
        self.switch_dir     = 1      # +1 = switch left,  -1 = switch right
        self.target_y       = 0.0   # Y position of destination lane centre
        self.target_heading = 0.0   # yaw to hold during SW_TRANSLATE (radians)

        # ── Pub / Sub ────────────────────────────────────────────────
        self.create_subscription(Float32, '/lane_error',
                                 self._cb_lane,   10)
        self.create_subscription(Range,   '/ultrasonic/front_center/range',
                                 self._cb_center, 10)
        self.create_subscription(Range,   '/ultrasonic/front_left/range',
                                 self._cb_left,   10)
        self.create_subscription(Range,   '/ultrasonic/front_right/range',
                                 self._cb_right,  10)
        self.create_subscription(Imu,     '/imu/data',
                                 self._cb_imu,    10)
        self.create_subscription(Odometry, '/odom',
                                 self._cb_odom,   10)

        self.pub_vel  = self.create_publisher(Twist,  '/cmd_vel',      10)
        self.pub_lane = self.create_publisher(String, '/current_lane', 10)

        self.add_on_set_parameters_callback(
            lambda p: [self._load(),
                       rclpy.node.SetParametersResult(successful=True)][-1])

        self.create_timer(0.05, self._loop)   # 20 Hz

        self.get_logger().info('Task 2 control node started  (heading-controlled switch)')
        self.get_logger().info(
            f'  obs_thresh={self.obs_thr}m  lane_width={self.lane_w}m'
            f'  switch_heading={self.sw_hdg_deg}°')

    # ── Load params ──────────────────────────────────────────────────
    def _load(self):
        self.kp            = self.get_parameter('kp').value
        self.ki            = self.get_parameter('ki').value
        self.kd            = self.get_parameter('kd').value
        self.windup        = self.get_parameter('windup').value
        self.spd           = self.get_parameter('linear_speed').value
        self.max_ang       = self.get_parameter('max_angular').value
        self.obs_thr       = self.get_parameter('obstacle_dist_thresh').value
        self.lane_w        = self.get_parameter('lane_width').value
        self.finish_x      = self.get_parameter('finish_x').value
        self.sw_hdg_deg    = self.get_parameter('switch_heading_deg').value
        self.sw_hdg_kp     = self.get_parameter('switch_heading_kp').value
        self.sw_align_tol  = math.radians(
            self.get_parameter('switch_align_tol_deg').value)
        self.sw_y_tol      = self.get_parameter('switch_y_tolerance').value

    # ── Callbacks ────────────────────────────────────────────────────
    def _cb_lane(self,   msg): self.lane_error  = msg.data
    def _cb_center(self, msg): self.dist_center = msg.range
    def _cb_left(self,   msg): self.dist_left   = msg.range
    def _cb_right(self,  msg): self.dist_right  = msg.range

    def _cb_imu(self, msg):
        q = msg.orientation
        self.yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def _cb_odom(self, msg):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y

    # ── Helpers ──────────────────────────────────────────────────────
    def _pid(self, error: float) -> float:
        self._integral += error
        self._integral  = max(-self.windup, min(self.windup, self._integral))
        d = error - self._prev_error
        self._prev_error = error
        out = self.kp * error + self.ki * self._integral + self.kd * d
        return max(-self.max_ang, min(self.max_ang, out))

    def _reset_pid(self):
        self._integral   = 0.0
        self._prev_error = 0.0

    def _drive(self, linear, angular):
        cmd = Twist()
        cmd.linear.x  = float(linear)
        cmd.angular.z = float(max(-self.max_ang, min(self.max_ang, angular)))
        self.pub_vel.publish(cmd)

    def _stop(self):
        self.pub_vel.publish(Twist())

    @staticmethod
    def _angle_diff(a, b):
        """Signed difference a-b wrapped to [-pi, pi]."""
        d = a - b
        while d >  math.pi: d -= 2 * math.pi
        while d < -math.pi: d += 2 * math.pi
        return d

    # ── Start a lane switch ──────────────────────────────────────────
    def _start_switch(self, direction: int):
        """
        direction: +1 = switch left (y increases)
                   -1 = switch right (y decreases)
        """
        self.switch_dir     = direction
        self.target_y       = self.robot_y + direction * self.lane_w
        self.target_heading = math.radians(self.sw_hdg_deg * direction)
        self.state          = State.SW_STEER_OUT
        self._reset_pid()
        side = 'LEFT' if direction > 0 else 'RIGHT'
        self.get_logger().info(
            f'Lane switch → {side}  '
            f'target_y={self.target_y:.3f}m  '
            f'target_heading={math.degrees(self.target_heading):.1f}°')

    # ── Main loop ────────────────────────────────────────────────────
    def _loop(self):
        lane_msg      = String()
        lane_msg.data = self.current_lane
        self.pub_lane.publish(lane_msg)

        if self.state == State.FINISHED:
            self._stop()
            return

        if self.robot_x >= self.finish_x:
            self.state = State.FINISHED
            self.get_logger().info('Task 2 complete — STOP')
            self._stop()
            return

        if   self.state == State.LANE_FOLLOW:  self._s_lane_follow()
        elif self.state == State.SW_STEER_OUT: self._s_steer_out()
        elif self.state == State.SW_TRANSLATE: self._s_translate()
        elif self.state == State.SW_STEER_IN:  self._s_steer_in()

    # ── State: LANE_FOLLOW ───────────────────────────────────────────
    def _s_lane_follow(self):
        if self.dist_center < self.obs_thr:
            if self.current_lane == 'right':
                self.get_logger().info(
                    f'Obstacle {self.dist_center:.2f}m  →  switching LEFT')
                self._start_switch(+1)
            else:
                self.get_logger().info(
                    f'Obstacle {self.dist_center:.2f}m  →  switching RIGHT')
                self._start_switch(-1)
            return

        angular = -self._pid(self.lane_error)
        self._drive(self.spd, angular)

        self.get_logger().info(
            f'[{self.current_lane.upper():>5}] '
            f'x={self.robot_x:.2f}  err={self.lane_error:.1f}px  '
            f'C={self.dist_center:.2f}m  '
            f'yaw={math.degrees(self.yaw):.1f}°',
            throttle_duration_sec=0.5)

    # ── State: SW_STEER_OUT  (Phase 1 – rotate to switch heading) ────
    def _s_steer_out(self):
        yaw_err = self._angle_diff(self.target_heading, self.yaw)

        self.get_logger().info(
            f'[STEER OUT] yaw={math.degrees(self.yaw):.1f}°  '
            f'target={math.degrees(self.target_heading):.1f}°  '
            f'err={math.degrees(yaw_err):.1f}°',
            throttle_duration_sec=0.3)

        if abs(yaw_err) < self.sw_align_tol:
            # heading reached → start translating
            self.state = State.SW_TRANSLATE
            self.get_logger().info('Phase 2: TRANSLATE')
            return

        angular = self.sw_hdg_kp * yaw_err
        angular = max(-self.max_ang, min(self.max_ang, angular))
        self._drive(self.spd * 0.7, angular)   # slow down while turning

    # ── State: SW_TRANSLATE  (Phase 2 – drive to target Y) ───────────
    def _s_translate(self):
        y_remaining = (self.target_y - self.robot_y) * self.switch_dir

        self.get_logger().info(
            f'[TRANSLATE] y={self.robot_y:.3f}  '
            f'target_y={self.target_y:.3f}  '
            f'remaining={y_remaining:.3f}m  '
            f'yaw={math.degrees(self.yaw):.1f}°',
            throttle_duration_sec=0.3)

        if y_remaining <= self.sw_y_tol:
            # target Y reached → steer back to straight
            self.state = State.SW_STEER_IN
            self.get_logger().info('Phase 3: STEER IN')
            return

        # Hold target heading with P controller
        yaw_err = self._angle_diff(self.target_heading, self.yaw)
        angular = self.sw_hdg_kp * yaw_err
        angular = max(-self.max_ang, min(self.max_ang, angular))
        self._drive(self.spd, angular)

    # ── State: SW_STEER_IN  (Phase 3 – align back to 0°) ─────────────
    def _s_steer_in(self):
        yaw_err = self._angle_diff(0.0, self.yaw)

        self.get_logger().info(
            f'[STEER IN] yaw={math.degrees(self.yaw):.1f}°  '
            f'err={math.degrees(yaw_err):.1f}°',
            throttle_duration_sec=0.3)

        if abs(yaw_err) < self.sw_align_tol:
            # aligned → lane change complete
            self.current_lane = 'left'  if self.switch_dir > 0 else 'right'
            self.state        = State.LANE_FOLLOW
            self._reset_pid()
            self.get_logger().info(
                f'Lane change done → now in {self.current_lane.upper()} lane  '
                f'y={self.robot_y:.3f}')
            return

        angular = self.sw_hdg_kp * yaw_err
        angular = max(-self.max_ang, min(self.max_ang, angular))
        self._drive(self.spd * 0.7, angular)


def main(args=None):
    rclpy.init(args=args)
    node = Task2ControlNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()