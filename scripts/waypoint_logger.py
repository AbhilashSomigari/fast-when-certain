#!/usr/bin/env python3
"""
Record pure pursuit waypoints while you drive one lap by hand.

Saves the car's x, y from the particle filter every SPACING metres, one
"x,y" line per waypoint and no header: a format the controller reads
(pure_pursuit.load_waypoints). Stops by itself once the car is back within
CLOSE metres of the first waypoint after at least MIN_LAP metres of
driving, or on Ctrl+C.

A quicker raceline than record.sh + bag_to_csv.py (no bag needed). Copied
from the course's pure pursuit lab.

Usage (ROS sourced, particle filter running, pose set in RViz first):
  python3 scripts/waypoint_logger.py ~/track.csv [odom_topic]
odom_topic defaults to /pf/pose/odom. Then copy the file to
fwc_controller/waypoints/track.csv and rebuild fwc_controller.
"""

import math
import sys

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node

SPACING = 0.1   # m between saved waypoints
CLOSE = 0.5     # m from the first waypoint that closes the lap
MIN_LAP = 5.0   # m driven before the lap can close


class WaypointLogger(Node):
    """Write x, y of every SPACING metres of driving until the lap closes."""

    def __init__(self, path, topic):
        super().__init__('waypoint_logger')
        self.path = path
        self.file = open(path, 'w')
        self.points = []
        self.length = 0.0
        self.done = False
        self.create_subscription(Odometry, topic, self.pose_callback, 10)
        self.get_logger().info(
            'Saving %s to %s. Drive one lap and stop where you started.'
            % (topic, path))

    def pose_callback(self, msg):
        if self.done:
            return
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        if self.points:
            step = math.hypot(x - self.points[-1][0], y - self.points[-1][1])
            if step < SPACING:
                return
            self.length += step
        self.points.append((x, y))
        self.file.write('%.4f,%.4f\n' % (x, y))
        self.file.flush()
        x0, y0 = self.points[0]
        if self.length > MIN_LAP and math.hypot(x - x0, y - y0) < CLOSE:
            self.done = True


def main():
    if len(sys.argv) not in (2, 3):
        sys.exit(__doc__)
    topic = sys.argv[2] if len(sys.argv) == 3 else '/pf/pose/odom'
    rclpy.init()
    node = WaypointLogger(sys.argv[1], topic)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    node.file.close()
    how = 'Lap closed' if node.done else 'Stopped'
    print('%s: %d waypoints, %.1f m, saved to %s'
          % (how, len(node.points), node.length, node.path))
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
