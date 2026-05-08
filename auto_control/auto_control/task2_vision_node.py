#!/usr/bin/env python3
"""
task2_vision_node.py
─────────────────────
Lane detection for Task 2 (two-lane road).
Detects BOTH the centre divider and outer edges.
Publishes which lane the robot is currently in.

Subscribes : /front_camera/camera/image_raw   sensor_msgs/Image
Publishes  : /lane_error                       std_msgs/Float32
             /lane_image                       sensor_msgs/Image
             /lane_edges                       sensor_msgs/Image
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg    import Float32, String
from cv_bridge       import CvBridge
import cv2
import numpy as np


class Task2VisionNode(Node):

    def __init__(self):
        super().__init__('task2_vision_node')

        # ── Parameters ───────────────────────────────────────────────
        self.declare_parameter('roi_top_ratio',    0.55)
        self.declare_parameter('canny_low',        50)
        self.declare_parameter('canny_high',       150)
        self.declare_parameter('hough_threshold',  25)
        self.declare_parameter('min_line_length',  20)
        self.declare_parameter('max_line_gap',     60)
        self.declare_parameter('min_slope',        0.3)

        self._load()
        self.bridge = CvBridge()

        # ── Subscribers ──────────────────────────────────────────────
        self.create_subscription(
            Image,
            '/front_camera/camera/image_raw',
            self._cb_image, 10)

        # ── Publishers ───────────────────────────────────────────────
        self.pub_error = self.create_publisher(Float32, '/lane_error', 10)
        self.pub_debug = self.create_publisher(Image,   '/lane_image', 10)
        self.pub_edges = self.create_publisher(Image,   '/lane_edges', 10)

        self.add_on_set_parameters_callback(
            lambda p: [self._load(),
                       rclpy.node.SetParametersResult(successful=True)][-1])

        self.get_logger().info('Task 2 vision node started.')

    def _load(self):
        self.roi_top   = self.get_parameter('roi_top_ratio').value
        self.c_low     = self.get_parameter('canny_low').value
        self.c_high    = self.get_parameter('canny_high').value
        self.h_thresh  = self.get_parameter('hough_threshold').value
        self.min_len   = self.get_parameter('min_line_length').value
        self.max_gap   = self.get_parameter('max_line_gap').value
        self.min_slope = self.get_parameter('min_slope').value

    # ── Average a list of (slope, intercept) lines ───────────────────
    def _average_line(self, h, slopes_intercepts):
        if not slopes_intercepts:
            return None
        slopes     = [s for s, _ in slopes_intercepts]
        intercepts = [b for _, b in slopes_intercepts]
        m = np.mean(slopes)
        b = np.mean(intercepts)
        # extrapolate to bottom and ROI top
        y1 = h
        y2 = int(h * self.roi_top)
        if m == 0:
            return None
        x1 = int((y1 - b) / m)
        x2 = int((y2 - b) / m)
        return (x1, y1, x2, y2)

    def _cb_image(self, msg: Image):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        h, w  = frame.shape[:2]
        cx    = w // 2
        debug = frame.copy()

        # ── 1. Preprocessing ─────────────────────────────────────────
        grey   = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        blur   = cv2.GaussianBlur(grey, (5, 5), 0)
        edges  = cv2.Canny(blur, self.c_low, self.c_high)

        # ── 2. ROI ────────────────────────────────────────────────────
        roi_y = int(h * self.roi_top)
        mask  = np.zeros_like(edges)
        cv2.fillPoly(mask, [np.array([
            (0, h), (0, roi_y), (w, roi_y), (w, h)
        ], dtype=np.int32)], 255)
        masked = cv2.bitwise_and(edges, mask)
        cv2.line(debug, (0, roi_y), (w, roi_y), (80, 80, 80), 1)

        # ── 3. Hough lines ────────────────────────────────────────────
        lines = cv2.HoughLinesP(
            masked, 1, np.pi/180,
            threshold=self.h_thresh,
            minLineLength=self.min_len,
            maxLineGap=self.max_gap
        )

        # ── 4. Classify lines into left / right ───────────────────────
        left_si  = []   # (slope, intercept) for left  lines
        right_si = []   # (slope, intercept) for right lines

        if lines is not None:
            for line in lines:
                x1, y1, x2, y2 = line[0]
                if x2 == x1:
                    continue
                slope = (y2 - y1) / (x2 - x1)
                if abs(slope) < self.min_slope:
                    continue
                intercept = y1 - slope * x1

                if slope < 0 and x1 < cx and x2 < cx:
                    left_si.append((slope, intercept))
                elif slope > 0 and x1 > cx and x2 > cx:
                    right_si.append((slope, intercept))

        # ── 5. Average into single left / right lines ─────────────────
        left_line  = self._average_line(h, left_si)
        right_line = self._average_line(h, right_si)

        # ── 6. Draw averaged lines ────────────────────────────────────
        if left_line:
            cv2.line(debug,
                     (left_line[0],  left_line[1]),
                     (left_line[2],  left_line[3]),
                     (0, 255, 0), 3)

        if right_line:
            cv2.line(debug,
                     (right_line[0], right_line[1]),
                     (right_line[2], right_line[3]),
                     (0, 0, 255), 3)

        # ── 7. Compute lane centre error ──────────────────────────────
        error  = 0.0
        status = ''

        if left_line and right_line:
            lane_cx = (left_line[0] + right_line[0]) // 2
            error   = float(lane_cx - cx)
            status  = 'BOTH'
            cv2.circle(debug, (lane_cx, h - 10), 10, (0,255,255), -1)

        elif left_line:
            error  =  float(w)
            status = 'LEFT ONLY → turn right'

        elif right_line:
            error  = -float(w)
            status = 'RIGHT ONLY → turn left'

        else:
            status = 'NO LINES DETECTED'

        # ── 8. Overlay text ───────────────────────────────────────────
        cv2.line(debug, (cx, h), (cx, roi_y), (200,200,200), 1)
        cv2.putText(debug, f'error={error:.1f}px',
                    (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7,(255,255,255),2)
        cv2.putText(debug, status,
                    (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7,(255,255,255),2)

        # ── 9. Publish ────────────────────────────────────────────────
        err_msg      = Float32()
        err_msg.data = error
        self.pub_error.publish(err_msg)
        self.pub_debug.publish(
            self.bridge.cv2_to_imgmsg(debug,  encoding='bgr8'))
        self.pub_edges.publish(
            self.bridge.cv2_to_imgmsg(masked, encoding='mono8'))


def main(args=None):
    rclpy.init(args=args)
    node = Task2VisionNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()