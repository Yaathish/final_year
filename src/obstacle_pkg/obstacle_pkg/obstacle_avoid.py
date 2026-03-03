#!/usr/bin/env python3
"""
obstacle_avoid.py
-----------------
Sector-based obstacle avoidance node for RPLidar A1.

Subscribes:
  /scan          (sensor_msgs/LaserScan)  – lidar data
  /cmd_vel       (geometry_msgs/Twist)    – desired velocity from teleop

Publishes:
  /cmd_vel_safe  (geometry_msgs/Twist)    – safety-filtered velocity command

Parameters:
  use_pid         (bool,  default: True)  – selects operation mode
  front_thresh    (float, default: 0.5 m) – obstacle detection range in front sector
  side_thresh     (float, default: 0.35 m)– obstacle detection range in side sectors
  angular_gain    (float, default: 1.5)   – proportional gain for avoidance steering

Mode 1 (use_pid=True):  Used with PID and encoder feedback pipeline.
Mode 2 (use_pid=False): Direct motor command without PID.

Sector definitions (angles relative to robot forward = 0 rad):
  Front : -30° to +30°   (i.e. -0.524 to +0.524 rad)
  Left  : +30° to +90°   (i.e. +0.524 to +1.571 rad)
  Right : -90° to -30°   (i.e. -1.571 to -0.524 rad)
"""

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan


# ─── Sector angular limits (radians) ────────────────────────────────────────
FRONT_MIN = -math.pi / 6   # -30°
FRONT_MAX =  math.pi / 6   # +30°
LEFT_MIN  =  math.pi / 6   # +30°
LEFT_MAX  =  math.pi / 2   # +90°
RIGHT_MIN = -math.pi / 2   # -90°
RIGHT_MAX = -math.pi / 6   # -30°


def sector_min_distance(ranges, angle_min, angle_increment,
                        sector_start, sector_end):
    """Return the minimum finite range reading within a sector [sector_start, sector_end] rad."""
    min_dist = float('inf')
    for i, r in enumerate(ranges):
        angle = angle_min + i * angle_increment
        if sector_start <= angle <= sector_end:
            if math.isfinite(r) and r > 0.0:
                min_dist = min(min_dist, r)
    return min_dist


class ObstacleAvoidance(Node):
    """Intercepts /cmd_vel and publishes a safe version on /cmd_vel_safe."""

    def __init__(self):
        super().__init__('obstacle_avoid')

        # ── ROS Parameters ──────────────────────────────────────────────────
        self.declare_parameter('use_pid',      True)
        self.declare_parameter('front_thresh', 0.50)   # metres
        self.declare_parameter('side_thresh',  0.35)   # metres
        self.declare_parameter('angular_gain', 1.5)    # proportional gain

        self.use_pid      = self.get_parameter('use_pid').value
        self.front_thresh = self.get_parameter('front_thresh').value
        self.side_thresh  = self.get_parameter('side_thresh').value
        self.angular_gain = self.get_parameter('angular_gain').value

        mode_str = 'PID + encoder' if self.use_pid else 'direct motor (no PID)'
        self.get_logger().info(f'Obstacle avoidance started – mode: {mode_str}')
        self.get_logger().info(
            f'Thresholds → front={self.front_thresh} m, side={self.side_thresh} m')

        # ── Latest data ──────────────────────────────────────────────────────
        self.latest_scan = None
        self.latest_twist = Twist()   # default: stop

        # ── Subscriptions ────────────────────────────────────────────────────
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10)
        self.cmd_sub = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_callback, 10)

        # ── Publisher ────────────────────────────────────────────────────────
        self.safe_pub = self.create_publisher(Twist, '/cmd_vel_safe', 10)

        # ── Timer: safety check at 20 Hz ─────────────────────────────────────
        self.timer = self.create_timer(0.05, self.safety_check)

    # ────────────────────────────────────────────────────────────────────────
    def scan_callback(self, msg: LaserScan):
        self.latest_scan = msg

    def cmd_callback(self, msg: Twist):
        self.latest_twist = msg

    # ────────────────────────────────────────────────────────────────────────
    def safety_check(self):
        """Apply sector-based obstacle avoidance and publish /cmd_vel_safe."""
        out = Twist()

        # If no lidar data yet, pass through raw command
        if self.latest_scan is None:
            out = self.latest_twist
            self.safe_pub.publish(out)
            return

        scan = self.latest_scan

        # ── Compute per-sector minimum distances ─────────────────────────────
        front_dist = sector_min_distance(
            scan.ranges, scan.angle_min, scan.angle_increment,
            FRONT_MIN, FRONT_MAX)
        left_dist  = sector_min_distance(
            scan.ranges, scan.angle_min, scan.angle_increment,
            LEFT_MIN, LEFT_MAX)
        right_dist = sector_min_distance(
            scan.ranges, scan.angle_min, scan.angle_increment,
            RIGHT_MIN, RIGHT_MAX)

        in_front = self.latest_twist.linear.x

        # ── Start from the desired command ───────────────────────────────────
        out.linear.x  = self.latest_twist.linear.x
        out.angular.z = self.latest_twist.angular.z

        # ── Front obstacle detected ────────────────────────────────────────
        if front_dist < self.front_thresh and in_front > 0.0:
            # Reduce linear velocity proportionally
            scale = front_dist / self.front_thresh
            out.linear.x = self.latest_twist.linear.x * scale

            # Steer toward the freer side
            if left_dist >= right_dist:
                # More space on the left → turn left (positive angular.z)
                error = self.front_thresh - front_dist
                out.angular.z = self.angular_gain * error
            else:
                # More space on the right → turn right (negative angular.z)
                error = self.front_thresh - front_dist
                out.angular.z = -self.angular_gain * error

            self.get_logger().debug(
                f'Obstacle ahead at {front_dist:.2f} m – '
                f'steering {"left" if left_dist >= right_dist else "right"} '
                f'(L={left_dist:.2f} R={right_dist:.2f})')

        # ── Mode annotation only (logic is identical; downstream differs) ──
        # Mode 1: motor_controller listens to /pid_output for final PWM
        # Mode 2: motor_controller uses /cmd_vel_safe directly without PID
        # The 'use_pid' parameter is also passed to motor_controller and
        # the launch file so the correct pipeline is activated.

        self.safe_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleAvoidance()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
