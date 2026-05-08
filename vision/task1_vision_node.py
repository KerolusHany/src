#!/usr/bin/env python3
"""
task1_vision_node.py
─────────────────────
Lane detection for Task 1 (single lane).

Subscribes : /front_camera/camera/image_raw   sensor_msgs/Image
Publishes  : /lane_error                       std_msgs/Float32
             /lane_image                       sensor_msgs/Image  (debug)
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg    import Float32
from cv_bridge       import CvBridge
import cv2
import numpy as np


class Task1VisionNode(Node):

    def __init__(self):
        super().__init__('task1_vision_node')

        # ── Parameters ───────────────────────────────────────────────
        self.declare_parameter('roi_top_ratio',   0.55)
        self.declare_parameter('canny_low',       50)
        self.declare_parameter('canny_high',      150)
        self.declare_parameter('hough_threshold', 30)
        self.declare_parameter('min_line_length', 20)
        self.declare_parameter('max_line_gap',    50)
        self.declare_parameter('min_slope',       0.3)

        self._load()

        self.bridge = CvBridge()

        # ── Subscribers ──────────────────────────────────────────────
        self.create_subscription(
            Image,
            '/front_camera/camera/image_raw',
            self._cb_image, 10)

        # ── Publishers ───────────────────────────────────────────────
        self.pub_error = self.create_publisher(Float32, '/lane_error',  10)
        self.pub_debug = self.create_publisher(Image,   '/lane_image',  10)
        self.pub_edges = self.create_publisher(Image,   '/lane_edges',  10)

        self.add_on_set_parameters_callback(
            lambda p: [self._load(),
                       rclpy.node.SetParametersResult(successful=True)][-1])

        self.get_logger().info('Task 1 vision node started.')

    def _load(self):
        self.roi_top    = self.get_parameter('roi_top_ratio').value
        self.c_low      = self.get_parameter('canny_low').value
        self.c_high     = self.get_parameter('canny_high').value
        self.h_thresh   = self.get_parameter('hough_threshold').value
        self.min_len    = self.get_parameter('min_line_length').value
        self.max_gap    = self.get_parameter('max_line_gap').value
        self.min_slope  = self.get_parameter('min_slope').value

    # ── Main image callback ──────────────────────────────────────────
    def _cb_image(self, msg: Image):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        h, w  = frame.shape[:2]
        cx    = w // 2
        debug = frame.copy()

        # ── 1. Greyscale → Blur → Canny ──────────────────────────────
        grey  = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        blur  = cv2.GaussianBlur(grey, (5, 5), 0)
        edges = cv2.Canny(blur, self.c_low, self.c_high)

        # ── 2. ROI mask ───────────────────────────────────────────────
        roi_y = int(h * self.roi_top)
        mask  = np.zeros_like(edges)
        cv2.fillPoly(mask, [np.array([
            (0, h), (0, roi_y), (w, roi_y), (w, h)
        ], dtype=np.int32)], 255)
        masked = cv2.bitwise_and(edges, mask)

        # draw ROI line on debug frame
        cv2.line(debug, (0, roi_y), (w, roi_y), (128, 128, 128), 1)

        # ── 3. Hough lines ────────────────────────────────────────────
        lines = cv2.HoughLinesP(
            masked,
            rho=1, theta=np.pi / 180,
            threshold=self.h_thresh,
            minLineLength=self.min_len,
            maxLineGap=self.max_gap
        )

        # ── 4. Separate left / right lines ───────────────────────────
        left_x_bottoms  = []
        right_x_bottoms = []

        if lines is not None:
            for line in lines:
                x1, y1, x2, y2 = line[0]
                if x2 == x1:
                    continue
                slope = (y2 - y1) / (x2 - x1)

                if abs(slope) < self.min_slope:
                    continue

                b        = y1 - slope * x1
                x_bottom = int((h - b) / slope)

                if slope < 0:
                    left_x_bottoms.append(x_bottom)
                    cv2.line(debug, (x1,y1),(x2,y2),(0,255,0),2)
                else:
                    right_x_bottoms.append(x_bottom)
                    cv2.line(debug, (x1,y1),(x2,y2),(0,0,255),2)

        # ── 5. Lane centre error ──────────────────────────────────────
        error  = 0.0
        status = 'BOTH'

        if left_x_bottoms and right_x_bottoms:
            lx    = int(np.mean(left_x_bottoms))
            rx    = int(np.mean(right_x_bottoms))
            lane_cx = (lx + rx) // 2
            error   = float(lane_cx - cx)
            status  = 'BOTH'
            # draw lane centre
            cv2.circle(debug, (lane_cx, h - 10), 8, (0, 255, 255), -1)
            cv2.line(debug, (lx, h), (lx, roi_y), (0, 200, 0),   2)
            cv2.line(debug, (rx, h), (rx, roi_y), (0, 0, 200),   2)

        elif left_x_bottoms:
            error  =  float(w)     # lost right → steer right
            status = 'LEFT ONLY'
        elif right_x_bottoms:
            error  = -float(w)     # lost left  → steer left
            status = 'RIGHT ONLY'
        else:
            status = 'NO LINES'

        # ── 6. Overlay info on debug frame ────────────────────────────
        cv2.line(debug, (cx, h), (cx, roi_y), (200, 200, 200), 1)
        cv2.putText(debug, f'error={error:.1f}px', (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255,255,255), 2)
        cv2.putText(debug, f'lines={status}', (10, 60),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255,255,255), 2)

        # ── 7. Publish ────────────────────────────────────────────────
        err_msg      = Float32()
        err_msg.data = error
        self.pub_error.publish(err_msg)
        self.pub_debug.publish(
            self.bridge.cv2_to_imgmsg(debug,  encoding='bgr8'))
        self.pub_edges.publish(
            self.bridge.cv2_to_imgmsg(masked, encoding='mono8'))


def main(args=None):
    rclpy.init(args=args)
    node = Task1VisionNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()