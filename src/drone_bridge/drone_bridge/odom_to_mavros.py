#!/usr/bin/env python3
"""Forward FAST-LIO pose odometry to the MAVROS PX4 odometry input."""

import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node


def quaternion_multiply(left, right):
    """Return the Hamilton product of quaternion tuples in x, y, z, w order."""
    lx, ly, lz, lw = left
    rx, ry, rz, rw = right
    return (
        lw * rx + lx * rw + ly * rz - lz * ry,
        lw * ry - lx * rz + ly * rw + lz * rx,
        lw * rz + lx * ry - ly * rx + lz * rw,
        lw * rw - lx * rx - ly * ry - lz * rz,
    )


def quaternion_normalize(quaternion):
    """Normalize a quaternion and return identity for unusable input."""
    norm = math.sqrt(sum(value * value for value in quaternion))
    if norm < 1.0e-12:
        return (0.0, 0.0, 0.0, 1.0)
    return tuple(value / norm for value in quaternion)


def quaternion_from_rpy(roll, pitch, yaw):
    """Construct an x, y, z, w quaternion from roll, pitch and yaw radians."""
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    return quaternion_normalize(
        (
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy,
        )
    )


def rotation_matrix(quaternion):
    """Return a row-major rotation matrix from a normalized quaternion."""
    x, y, z, w = quaternion_normalize(quaternion)
    return (
        (1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)),
        (2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)),
        (2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)),
    )


def rotate_vector(matrix, vector):
    """Rotate a three element vector using a row-major matrix."""
    return tuple(sum(matrix[row][col] * vector[col] for col in range(3)) for row in range(3))


def transform_pose_covariance(covariance, parent_rotation):
    """Rotate a ROS pose covariance after rotating its parent/world frame."""
    jacobian = [[0.0] * 6 for _ in range(6)]
    for row in range(3):
        for col in range(3):
            jacobian[row][col] = parent_rotation[row][col]
            jacobian[row + 3][col + 3] = parent_rotation[row][col]

    source = [list(covariance[row * 6:(row + 1) * 6]) for row in range(6)]
    intermediate = [
        [sum(jacobian[row][k] * source[k][col] for k in range(6)) for col in range(6)]
        for row in range(6)
    ]
    transformed = [
        [
            sum(intermediate[row][k] * jacobian[col][k] for k in range(6))
            for col in range(6)
        ]
        for row in range(6)
    ]
    return [transformed[row][col] for row in range(6) for col in range(6)]


def bound_pose_covariance_diagonal(
    covariance,
    min_position_variance,
    min_orientation_variance,
    min_yaw_variance,
):
    """Ensure PX4 does not receive over-confident EV pose variances."""
    bounded = list(covariance)
    minimums = (
        min_position_variance,
        min_position_variance,
        min_position_variance,
        min_orientation_variance,
        min_orientation_variance,
        min_yaw_variance,
    )

    for axis, minimum in enumerate(minimums):
        index = axis * 6 + axis
        if not math.isfinite(bounded[index]) or bounded[index] < minimum:
            bounded[index] = minimum

    return bounded


class OdomBridge(Node):
    """Publish FAST-LIO pose as ROS ENU/FLU odometry for MAVROS."""

    def __init__(self):
        super().__init__('fastlio_to_mavros_odometry')
        self.declare_parameter('input_topic', '/Odometry')
        self.declare_parameter('output_topic', '/mavros/odometry/out')
        self.declare_parameter('parent_frame', 'odom')
        self.declare_parameter('child_frame', 'base_link')
        self.declare_parameter('parent_yaw_deg', 0.0)
        self.declare_parameter('body_to_base_roll_deg', 0.0)
        self.declare_parameter('body_to_base_pitch_deg', 0.0)
        self.declare_parameter('body_to_base_yaw_deg', 0.0)
        self.declare_parameter('min_position_stddev_m', 0.05)
        self.declare_parameter('min_orientation_stddev_rad', 0.10)
        self.declare_parameter('min_yaw_stddev_rad', 0.15)

        input_topic = self.get_parameter('input_topic').value
        output_topic = self.get_parameter('output_topic').value
        self.parent_frame = self.get_parameter('parent_frame').value
        self.child_frame = self.get_parameter('child_frame').value

        parent_yaw = math.radians(self.get_parameter('parent_yaw_deg').value)
        body_roll = math.radians(self.get_parameter('body_to_base_roll_deg').value)
        body_pitch = math.radians(self.get_parameter('body_to_base_pitch_deg').value)
        body_yaw = math.radians(self.get_parameter('body_to_base_yaw_deg').value)
        self.q_odom_camera_init = quaternion_from_rpy(0.0, 0.0, parent_yaw)
        self.r_odom_camera_init = rotation_matrix(self.q_odom_camera_init)
        self.q_body_base_link = quaternion_from_rpy(body_roll, body_pitch, body_yaw)
        min_position_stddev = self.get_parameter('min_position_stddev_m').value
        min_orientation_stddev = self.get_parameter('min_orientation_stddev_rad').value
        min_yaw_stddev = self.get_parameter('min_yaw_stddev_rad').value
        self.min_position_variance = min_position_stddev * min_position_stddev
        self.min_orientation_variance = min_orientation_stddev * min_orientation_stddev
        self.min_yaw_variance = min_yaw_stddev * min_yaw_stddev

        self.sub = self.create_subscription(Odometry, input_topic, self.callback, 10)
        self.pub = self.create_publisher(Odometry, output_topic, 10)
        self.get_logger().info(
            f'Bridging {input_topic} to {output_topic} as '
            f'{self.parent_frame} -> {self.child_frame}.'
        )
        self.get_logger().warn(
            'Initial setup assumes FAST-LIO body axes match aircraft base_link; '
            'verify motion directions on the ground before arming.'
        )

    def callback(self, msg):
        target = Odometry()
        target.header.stamp = msg.header.stamp
        target.header.frame_id = self.parent_frame
        target.child_frame_id = self.child_frame

        source_position = (
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            msg.pose.pose.position.z,
        )
        target_position = rotate_vector(self.r_odom_camera_init, source_position)
        target.pose.pose.position.x = target_position[0]
        target.pose.pose.position.y = target_position[1]
        target.pose.pose.position.z = target_position[2]

        source_orientation = quaternion_normalize(
            (
                msg.pose.pose.orientation.x,
                msg.pose.pose.orientation.y,
                msg.pose.pose.orientation.z,
                msg.pose.pose.orientation.w,
            )
        )
        target_orientation = quaternion_multiply(
            quaternion_multiply(self.q_odom_camera_init, source_orientation),
            self.q_body_base_link,
        )
        target_orientation = quaternion_normalize(target_orientation)
        target.pose.pose.orientation.x = target_orientation[0]
        target.pose.pose.orientation.y = target_orientation[1]
        target.pose.pose.orientation.z = target_orientation[2]
        target.pose.pose.orientation.w = target_orientation[3]
        target.pose.covariance = bound_pose_covariance_diagonal(
            transform_pose_covariance(msg.pose.covariance, self.r_odom_camera_init),
            self.min_position_variance,
            self.min_orientation_variance,
            self.min_yaw_variance,
        )

        # WARNING: External vision velocity is intentionally not fused.
        # Keep EKF2_EV_CTRL = 11.
        # FAST-LIO currently does not publish a validated body-frame velocity.
        target.twist.twist.linear.x = float('nan')
        target.twist.twist.linear.y = float('nan')
        target.twist.twist.linear.z = float('nan')
        target.twist.twist.angular.x = float('nan')
        target.twist.twist.angular.y = float('nan')
        target.twist.twist.angular.z = float('nan')
        target.twist.covariance = [0.0] * 36
        for axis in range(6):
            target.twist.covariance[axis * 6 + axis] = 1.0e6

        self.pub.publish(target)


def main(args=None):
    rclpy.init(args=args)
    node = OdomBridge()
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
