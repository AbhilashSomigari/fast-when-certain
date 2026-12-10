#!/usr/bin/env python3
"""
Pure pursuit on the particle filter pose, with optional confidence-aware speed,
and follow the gap around obstacles that aren't in the map.

On start-up the waypoint CSV is cleaned, cut to one lap, resampled, smoothed
and given a speed profile (pure_pursuit.prepare_path, speed_profile). Every
pose on /pf/pose/odom goes through pure_pursuit.PurePursuit.step. No pose, no
drive command: the filter publishes nothing until it has a 2D Pose Estimate.

With adaptive_speed on, the latest /pf/confidence is used; if it is older
than conf_timeout it counts as 0.

With avoid on (avoid.Driver), every /scan is checked for obstacles on the
raceline ahead (the map comes from /map_server/map, like the filter's):
  mode TRACK  - pure pursuit's command goes out on /drive (on every pose)
  mode AVOID  - gap follow's command goes out on /drive (on every scan), at most
                pure pursuit's speed; backwards for a moment when stuck (also
                when stuck against something in TRACK)
  mode FOLLOW - pure pursuit steers, at most the speed that keeps the gap to
                the other car (on every pose)
With overtake on (overtake.Overtaker), pure pursuit drives; every /scan picks
the line it follows and a speed cap:
  mode TRACK  - the raceline
  mode FOLLOW - a gap behind the other car, waiting on a passing lane
  mode PASS   - a passing lane beside the raceline, at its profile speed
The line moves out to a lane (and back) gradually, never as a step. Pinned
on a wall (stuck), it backs up as in avoid (same stuck_* / reverse_* keys).
With both on (demo 3, layered.Layered): the overtaker handles the other car,
gap follow (AVOID) everything else that isn't in the map, and the stuck
back-up; the other car's beams are left out of gap follow's obstacle search.
The demos (launch demo:=): 1 pure pursuit only, 2 + avoid, 3 + avoid + overtake.
In every mode the speed is 0 while the time-to-collision brake is on. Each mode
change is logged with its reason (obstacle size and place, side, stuck, ...).
Published: /controller/mode (Int8, 0 TRACK / 1 AVOID / 2 FOLLOW / 3 PASS),
/controller/offset (Float32, m from the raceline), on /dynamic_viz: obstacle
points (id 2, orange), the other car's predicted points (id 3, magenta) and
the line pure pursuit follows while it isn't the raceline (id 4, green).
"""

import os
import time

from ackermann_msgs.msg import AckermannDriveStamped
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from nav_msgs.srv import GetMap
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, Int8
from visualization_msgs.msg import Marker

from fwc_controller import avoid
from fwc_controller import gap_follow
from fwc_controller import layered
from fwc_controller import overtake
from fwc_controller import pure_pursuit as pp

MODES = {avoid.TRACK: 'TRACK', avoid.AVOID: 'AVOID', avoid.FOLLOW: 'FOLLOW',
         overtake.PASS: 'PASS'}

PARAMS = {
    'odom_topic': '/pf/pose/odom',
    'drive_topic': '/drive',
    'confidence_topic': '/pf/confidence',
    'frame_id': 'map',
    'waypoints': 'track.csv',
    'waypoint_spacing': 0.05,
    'smoothing_window': 9,
    'search_window': 100,
    'lookahead_distance': 0.9,
    'lookahead_speed_gain': 0.05,
    'wheelbase': 0.3302,
    'max_steering': 0.4189,
    'max_speed': 5.0,
    'min_speed': 1.5,
    'max_lateral_accel': 5.0,
    'max_decel': 5.0,
    'speed_scale': 1.0,
    'adaptive_speed': False,
    'conf_min_speed': 0.8,
    'conf_rise_rate': 0.5,
    'conf_timeout': 0.5,
    'lookahead_conf_gain': 0.3,
    'speed_preview': 0.0,
    'scan_topic': '/scan',
    'avoid': False,
    'overtake': False,
}
PARAMS.update(avoid.DEFAULTS)
PARAMS.update({'ot_' + k: v for k, v in overtake.DEFAULTS.items()
               if k not in overtake.SHARED})
PARAMS.update({'gap_' + k: v for k, v in gap_follow.DEFAULTS.items()})


class Controller(Node):

    def __init__(self):
        super().__init__('controller')
        p = {name: self.declare_parameter(name, default).value
             for name, default in PARAMS.items()}
        self.p = p

        waypoints = p['waypoints']
        if not os.path.isabs(waypoints):
            waypoints = os.path.join(
                get_package_share_directory('fwc_controller'),
                'waypoints', waypoints)
        raw = pp.load_waypoints(waypoints)
        path = pp.prepare_path(raw, p['waypoint_spacing'],
                               p['smoothing_window'])
        speeds = pp.speed_profile(path, p['max_speed'], p['min_speed'],
                                  p['max_lateral_accel'], p['max_decel'])
        self.pursuit = pp.PurePursuit(
            path, speeds, p['lookahead_distance'], p['lookahead_speed_gain'],
            p['wheelbase'], p['max_steering'], p['speed_scale'],
            p['search_window'], p['adaptive_speed'], p['conf_min_speed'],
            p['conf_rise_rate'], p['lookahead_conf_gain'],
            p['speed_preview'])
        self.get_logger().info(
            'Loaded %d waypoints from %s (%d after resampling), '
            'speed %.2f-%.2f m/s x %.2f, adaptive_speed %s'
            % (len(raw), waypoints, len(path), speeds.min(), speeds.max(),
               p['speed_scale'], p['adaptive_speed']))

        self.confidence = None
        self.confidence_time = None
        self.last_pose_time = None
        self.pose = None              # latest laser pose (x, y, yaw) and speed
        self.speed = 0.0
        self.goal = None
        self.track_speed = None       # pure pursuit's latest speed command (AVOID's limit)
        self.steering = 0.0
        self.mode = avoid.TRACK
        self.last_reason = ''

        self.pub_drive = self.create_publisher(
            AckermannDriveStamped, p['drive_topic'], 10)
        self.pub_env_viz = self.create_publisher(Marker, '/env_viz', 10)
        self.pub_dynamic_viz = self.create_publisher(
            Marker, '/dynamic_viz', 10)
        self.create_subscription(
            Odometry, p['odom_topic'], self.pose_callback, 10)
        if p['adaptive_speed']:
            self.create_subscription(
                Float32, p['confidence_topic'], self.confidence_callback, 10)
        self.driver = None
        self.overtaker = None
        self.layered = None
        self.braking = False
        if p['avoid']:
            avoid_params, gap_params = avoid.split_params(p)
            self.driver = avoid.Driver(path,
                                       self.load_wall_mask(p['wall_margin']),
                                       gap_follow.GapFollow(**gap_params),
                                       **avoid_params)
            self.get_logger().info('Obstacle avoidance on (follow the gap)')
        if p['overtake']:
            _, gap_params = avoid.split_params(p)
            self.overtaker = overtake.Overtaker(
                path, p['speed_scale'] * speeds,
                self.load_wall_mask(p['ot_wall_margin']),
                overtake.lane_speed_fn(p['max_speed'], p['min_speed'],
                                       p['max_lateral_accel'], p['max_decel'],
                                       p['speed_scale']),
                gap_follow.GapFollow(**gap_params), **overtake.split_params(p))
            # follows whatever line the overtaker hands out (same numbering)
            self.line_pursuit = pp.PurePursuit(
                path, speeds, p['lookahead_distance'],
                p['lookahead_speed_gain'], p['wheelbase'], p['max_steering'],
                p['speed_scale'], p['search_window'], p['adaptive_speed'],
                p['conf_min_speed'], p['conf_rise_rate'],
                p['lookahead_conf_gain'], p['speed_preview'])
            self.get_logger().info('Overtaking on (passing lanes)')
        if self.driver is not None and self.overtaker is not None:
            self.layered = layered.Layered(self.driver, self.overtaker)
            self.get_logger().info(
                'Demo 3 stack: gap follow for still objects, passing lanes '
                'for the other car')
        if self.driver is not None or self.overtaker is not None:
            self.pub_mode = self.create_publisher(Int8, '/controller/mode', 10)
            self.pub_offset = self.create_publisher(
                Float32, '/controller/offset', 10)
            callback = (self.layered_callback if self.layered is not None
                        else self.overtake_callback if self.overtaker is not None
                        else self.scan_callback)
            self.create_subscription(LaserScan, p['scan_topic'], callback, 10)

        self.path_marker = self.make_marker(0, 0.1, (0.0, 0.0, 1.0))
        self.path_marker.points = [
            Point(x=float(x), y=float(y), z=0.0) for x, y in path]
        self.create_timer(1.0, self.publish_path)

    def load_wall_mask(self, margin):
        """The map's walls, from the map server (as the filter loads it)."""
        client = self.create_client(GetMap, '/map_server/map')
        while not client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for the map server...')
        future = client.call_async(GetMap.Request())
        rclpy.spin_until_future_complete(self, future)
        grid = future.result().map
        info = grid.info
        q = info.origin.orientation
        origin = (info.origin.position.x, info.origin.position.y,
                  pp.yaw_from_quaternion(q.x, q.y, q.z, q.w))
        occupied = avoid.occupied_from_grid(grid.data, info.width, info.height)
        return avoid.WallMask(occupied, info.resolution, origin, margin)

    def confidence_callback(self, msg):
        self.confidence = float(msg.data)
        self.confidence_time = self.get_clock().now()

    def fresh_confidence(self, now):
        if self.confidence_time is None:
            return None
        age = (now - self.confidence_time).nanoseconds * 1e-9
        return self.confidence if age < self.p['conf_timeout'] else None

    def pose_callback(self, msg):
        now = self.get_clock().now()
        dt = 0.0
        if self.last_pose_time is not None:
            dt = (now - self.last_pose_time).nanoseconds * 1e-9
        self.last_pose_time = now
        pose = msg.pose.pose
        q = pose.orientation
        yaw = pp.yaw_from_quaternion(q.x, q.y, q.z, q.w)
        self.speed = msg.twist.twist.linear.x
        self.pose = (pose.position.x, pose.position.y, yaw)
        angle, speed, goal = self.pursuit.step(
            pose.position.x, pose.position.y, yaw,
            self.speed, self.fresh_confidence(now), dt)
        self.goal = goal
        self.track_speed = speed

        if self.overtaker is not None:
            target = self.overtaker.target
            if target is not None:            # a lane, or on the way to / from it
                lp = self.line_pursuit
                lp.path = target[0]
                lp.speeds = target[1] / self.p['speed_scale']
                lp.index = self.pursuit.index
                lp.confidence = self.pursuit.confidence
                angle, speed, goal = lp.step(
                    pose.position.x, pose.position.y, yaw, self.speed,
                    self.fresh_confidence(now), dt)
            if self.overtaker.cap is not None:
                speed = min(speed, self.overtaker.cap)
            if self.overtaker.reverse is not None:      # stuck: backing up
                angle, speed = self.overtaker.reverse
        elif self.mode == avoid.FOLLOW and self.driver.follow_speed is not None:
            speed = min(speed, self.driver.follow_speed)
        if self.mode != avoid.AVOID:
            self.publish_drive(angle, speed, now)
        if self.driver is not None or self.overtaker is not None:
            near = self.pursuit.path[self.pursuit.index]
            self.pub_offset.publish(Float32(data=float(np.hypot(
                near[0] - pose.position.x, near[1] - pose.position.y))))

        marker = self.make_marker(1, 0.2, (1.0, 0.0, 0.0))
        marker.header.stamp = now.to_msg()
        marker.points = [Point(x=float(goal[0]), y=float(goal[1]), z=0.0)]
        self.pub_dynamic_viz.publish(marker)

    def scan_callback(self, msg):
        if self.pose is None:          # not localized yet: nothing drives
            return
        now = self.get_clock().now()
        mode, command, points = self.driver.step(
            now.nanoseconds * 1e-9, self.pose, self.pursuit.index, self.speed,
            msg.ranges, msg.angle_min, msg.angle_increment, self.steering,
            self.goal, self.track_speed)
        if mode != self.mode:
            self.get_logger().info('mode %s -> %s: %s' % (
                MODES[self.mode], MODES[mode], self.driver.reason))
            self.last_reason = self.driver.reason
        elif self.driver.reason != self.last_reason:
            self.get_logger().info('%s: %s' % (MODES[mode], self.driver.reason))
            self.last_reason = self.driver.reason
        self.mode = mode
        self.pub_mode.publish(Int8(data=int(self.mode)))
        if self.mode == avoid.AVOID:
            self.publish_drive(command[0], command[1], now)
        elif self.driver.braking:
            self.publish_drive(self.steering, 0.0, now)
        marker = self.make_marker(2, 0.05, (1.0, 0.5, 0.0))
        marker.header.stamp = now.to_msg()
        marker.points = [Point(x=float(x), y=float(y), z=0.0)
                         for x, y in points[::4]]
        self.pub_dynamic_viz.publish(marker)
        marker = self.make_marker(3, 0.05, (1.0, 0.0, 1.0))
        marker.header.stamp = now.to_msg()
        marker.points = [Point(x=float(x), y=float(y), z=0.0)
                         for x, y in self.driver.predicted[::4]]
        self.pub_dynamic_viz.publish(marker)

    def overtake_callback(self, msg):
        if self.pose is None:          # not localized yet: nothing drives
            return
        now = self.get_clock().now()
        start = time.perf_counter()
        ot = self.overtaker
        mode, line, _ = ot.step(
            now.nanoseconds * 1e-9, self.pose, self.pursuit.index, self.speed,
            msg.ranges, msg.angle_min, msg.angle_increment, self.steering)
        took = time.perf_counter() - start
        if took > 0.015:
            self.get_logger().warn('overtake step took %.0f ms' % (took * 1e3),
                                   throttle_duration_sec=2.0)
        if mode != self.mode or ot.reason != self.last_reason:
            self.get_logger().info('%s%s (line %+d): %s' % (
                '' if mode == self.mode else MODES[self.mode] + ' -> ',
                MODES[mode], line, ot.reason))
            self.last_reason = ot.reason
        self.mode = mode
        self.braking = ot.braking
        self.pub_mode.publish(Int8(data=int(mode)))
        if self.braking:
            self.publish_drive(self.steering, 0.0, now)
        marker = self.make_marker(3, 0.08, (1.0, 0.0, 1.0))
        marker.header.stamp = now.to_msg()
        marker.points = [Point(x=float(x), y=float(y), z=0.0)
                         for x, y in ot.predicted]
        self.pub_dynamic_viz.publish(marker)
        marker = self.make_marker(4, 0.04, (0.0, 0.8, 0.0))
        marker.header.stamp = now.to_msg()
        if ot.target is not None:
            marker.points = [Point(x=float(x), y=float(y), z=0.0)
                             for x, y in ot.target[0][::4]]
        self.pub_dynamic_viz.publish(marker)

    def layered_callback(self, msg):
        if self.pose is None:          # not localized yet: nothing drives
            return
        now = self.get_clock().now()
        start = time.perf_counter()
        stack = self.layered
        mode, command, points = stack.step(
            now.nanoseconds * 1e-9, self.pose, self.pursuit.index, self.speed,
            msg.ranges, msg.angle_min, msg.angle_increment, self.steering,
            self.goal, self.track_speed)
        took = time.perf_counter() - start
        if took > 0.025:
            self.get_logger().warn('demo 3 step took %.0f ms' % (took * 1e3),
                                   throttle_duration_sec=2.0)
        if mode != self.mode or stack.reason != self.last_reason:
            self.get_logger().info('%s%s: %s' % (
                '' if mode == self.mode else MODES[self.mode] + ' -> ',
                MODES[mode], stack.reason))
            self.last_reason = stack.reason
        self.mode = mode
        self.braking = stack.braking
        self.pub_mode.publish(Int8(data=int(mode)))
        if mode == avoid.AVOID:
            self.publish_drive(command[0], command[1], now)
        elif self.braking:
            self.publish_drive(self.steering, 0.0, now)
        ot = self.overtaker
        self.publish_points(2, 0.05, (1.0, 0.5, 0.0), points[::4], now)
        self.publish_points(3, 0.08, (1.0, 0.0, 1.0), ot.predicted, now)
        self.publish_points(4, 0.04, (0.0, 0.8, 0.0),
                            ot.target[0][::4] if ot.target is not None else [],
                            now)

    def publish_points(self, marker_id, scale, rgb, points, now):
        marker = self.make_marker(marker_id, scale, rgb)
        marker.header.stamp = now.to_msg()
        marker.points = [Point(x=float(x), y=float(y), z=0.0) for x, y in points]
        self.pub_dynamic_viz.publish(marker)

    def publish_drive(self, steering, speed, now):
        if (self.driver is not None and self.driver.braking) or self.braking:
            speed = 0.0
        self.steering = float(steering)
        drive = AckermannDriveStamped()
        drive.header.stamp = now.to_msg()
        drive.drive.steering_angle = float(steering)
        drive.drive.speed = float(speed)
        self.pub_drive.publish(drive)

    def make_marker(self, marker_id, scale, rgb):
        marker = Marker()
        marker.header.frame_id = self.p['frame_id']
        marker.id = marker_id
        marker.type = Marker.POINTS
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = scale
        marker.scale.y = scale
        marker.color.a = 1.0
        marker.color.r, marker.color.g, marker.color.b = rgb
        return marker

    def publish_path(self):
        self.path_marker.header.stamp = self.get_clock().now().to_msg()
        self.pub_env_viz.publish(self.path_marker)


def main(args=None):
    rclpy.init(args=args)
    controller = Controller()
    rclpy.spin(controller)
    controller.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
