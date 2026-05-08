#!/usr/bin/env python3
"""
Converts LaserScan (from gz gpu_ray) → Range  for each ultrasonic sensor.
Subscribes : /ultrasonic/*/scan    sensor_msgs/LaserScan
Publishes  : /ultrasonic/*/range   sensor_msgs/Range
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, Range
import math


class ScanToRange(Node):

    SENSORS = [
        ('front_center', 'ultrasonic_front_center_link'),
        ('front_left',   'ultrasonic_front_left_link'),
        ('front_right',  'ultrasonic_front_right_link'),
    ]

    def __init__(self):
        super().__init__('scan_to_range')

        self.pubs = {}

        for name, frame in self.SENSORS:
            scan_topic  = f'/ultrasonic/{name}/scan'
            range_topic = f'/ultrasonic/{name}/range'

            self.pubs[name] = self.create_publisher(Range, range_topic, 10)

            # closure to capture name + frame per subscription
            self.create_subscription(
                LaserScan,
                scan_topic,
                self._make_callback(name, frame),
                10
            )
            self.get_logger().info(
                f'{scan_topic}  →  {range_topic}')

    def _make_callback(self, name: str, frame: str):
        def callback(msg: LaserScan):
            # take minimum valid range from all rays
            valid = [r for r in msg.ranges
                     if not math.isnan(r) and not math.isinf(r)
                     and msg.range_min <= r <= msg.range_max]

            distance = min(valid) if valid else msg.range_max

            out                   = Range()
            out.header.stamp      = msg.header.stamp
            out.header.frame_id   = frame
            out.radiation_type    = Range.ULTRASOUND
            out.field_of_view     = 0.3491   # 20 degrees
            out.min_range         = msg.range_min
            out.max_range         = msg.range_max
            out.range             = distance

            self.pubs[name].publish(out)
        return callback


def main(args=None):
    rclpy.init(args=args)
    node = ScanToRange()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()