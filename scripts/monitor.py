#!/usr/bin/env python3
"""
Print the filter's health once a second: means of /pf/stats over that second, the latest
/pf/confidence, the latest /drive speed and the top real speed (from the filter's pose) in that
second.

Usage (with the filter running): python3 scripts/monitor.py
Healthy laps: inlier near 1 (sim) or steady (car), confidence near 1, spread a few cm.
"""

import numpy as np
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32, Float32MultiArray


def main():
    rclpy.init()
    node = rclpy.create_node('fwc_monitor')
    stats, latest = [], {'confidence': None, 'speed': None}
    poses = []          # (t, x, y) of the filter's pose in the last second
    node.create_subscription(Float32MultiArray, '/pf/stats',
                             lambda m: stats.append(list(m.data)), 10)
    node.create_subscription(Float32, '/pf/confidence',
                             lambda m: latest.__setitem__('confidence', m.data), 10)
    node.create_subscription(
        Odometry, '/pf/pose/odom',
        lambda m: poses.append((node.get_clock().now().nanoseconds * 1e-9,
                                m.pose.pose.position.x, m.pose.pose.position.y)), 10)
    node.create_subscription(AckermannDriveStamped, '/drive',
                             lambda m: latest.__setitem__('speed', m.drive.speed), 10)

    def show(name, fmt):
        return '-' if latest[name] is None else fmt % latest[name]

    def top_speed():
        """Fastest distance per 0.2 s in the last second (m/s)."""
        if len(poses) < 2:
            return '-'
        p = np.array(poses)
        j = np.minimum(np.searchsorted(p[:, 0], p[:, 0] + 0.2), len(p) - 1)
        dt = p[j, 0] - p[:, 0]
        ok = dt > 0.1
        if not ok.any():
            return '-'
        return '%.2f' % np.max(np.hypot(p[j, 1] - p[:, 1], p[j, 2] - p[:, 2])[ok] / dt[ok])

    def tick():
        if not stats:
            print('no /pf/stats yet (filter waiting for a 2D Pose Estimate?)')
            return
        inlier, spread, ess = np.mean(stats, axis=0)
        print('%3d updates/s  inlier %.2f  spread %.3f m  ess %.2f  confidence %s  '
              'speed %s m/s  real top %s m/s'
              % (len(stats), inlier, spread, ess, show('confidence', '%.2f'),
                 show('speed', '%.2f'), top_speed()))
        stats.clear()
        poses.clear()

    node.create_timer(1.0, tick)
    rclpy.spin(node)


if __name__ == '__main__':
    main()
