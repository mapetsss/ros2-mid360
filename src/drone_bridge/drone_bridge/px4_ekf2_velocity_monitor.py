#!/usr/bin/env python3
"""Monitor PX4 EKF2 local pose and velocity from MAVROS only."""

import argparse
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy


def stamp_to_sec(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1.0e-9


def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def make_qos_profile(args):
    reliability = (
        ReliabilityPolicy.RELIABLE
        if args.qos == "reliable"
        else ReliabilityPolicy.BEST_EFFORT
    )
    return QoSProfile(
        depth=args.queue_size,
        reliability=reliability,
        durability=DurabilityPolicy.VOLATILE,
    )


class Px4Ekf2VelocityMonitor(Node):
    """Print EKF2 odometry from /mavros/local_position/odom."""

    def __init__(self, args):
        super().__init__("px4_ekf2_velocity_monitor")
        self.topic = args.topic
        self.print_period = 1.0 / max(args.rate, 0.1)
        self.last_print_time = None
        self.create_subscription(
            Odometry,
            self.topic,
            self.callback,
            make_qos_profile(args),
        )
        self.get_logger().info(f"subscribed EKF2 odometry -> {self.topic}")

    def callback(self, msg):
        now = self.get_clock().now().nanoseconds * 1.0e-9
        elapsed = (
            None
            if self.last_print_time is None
            else now - self.last_print_time
        )
        if elapsed is not None and elapsed < self.print_period:
            return
        self.last_print_time = now

        stamp = stamp_to_sec(msg.header.stamp)
        p = msg.pose.pose.position
        v = msg.twist.twist.linear
        yaw_deg = math.degrees(yaw_from_quaternion(msg.pose.pose.orientation))
        speed = math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z)

        self.get_logger().info(
            "EKF2 pose xyz=({:.3f}, {:.3f}, {:.3f}) yaw={:.1f} deg | "
            "velocity xyz=({:.3f}, {:.3f}, {:.3f}) speed={:.3f} m/s | "
            "stamp={:.3f}".format(
                p.x,
                p.y,
                p.z,
                yaw_deg,
                v.x,
                v.y,
                v.z,
                speed,
                stamp,
            )
        )


def parse_args(args=None):
    parser = argparse.ArgumentParser(
        description=(
            "Monitor PX4 EKF2 pose and velocity from "
            "/mavros/local_position/odom only."
        )
    )
    parser.add_argument("--topic", default="/mavros/local_position/odom")
    parser.add_argument("--rate", type=float, default=2.0, help="print rate in Hz")
    parser.add_argument("--queue-size", type=int, default=50)
    parser.add_argument(
        "--qos",
        choices=("best_effort", "reliable"),
        default="best_effort",
        help="ROS 2 subscription reliability",
    )
    return parser.parse_known_args(args)[0]


def main(args=None):
    parsed_args = parse_args(args)
    rclpy.init(args=[])
    node = Px4Ekf2VelocityMonitor(parsed_args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
