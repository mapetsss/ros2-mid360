import math

import pytest

from drone_bridge.odom_to_mavros import bound_pose_covariance_diagonal
from drone_bridge.odom_to_mavros import quaternion_from_rpy
from drone_bridge.odom_to_mavros import rotate_vector
from drone_bridge.odom_to_mavros import rotation_matrix
from drone_bridge.odom_to_mavros import transform_pose_covariance


def test_identity_parent_rotation_keeps_pose_covariance():
    covariance = [float(index) for index in range(36)]
    rotation = rotation_matrix(quaternion_from_rpy(0.0, 0.0, 0.0))

    assert rotate_vector(rotation, (1.0, 2.0, 3.0)) == (1.0, 2.0, 3.0)
    assert transform_pose_covariance(covariance, rotation) == covariance


def test_parent_yaw_rotates_position_and_covariance_together():
    rotation = rotation_matrix(quaternion_from_rpy(0.0, 0.0, math.pi / 2.0))
    covariance = [0.0] * 36
    covariance[0] = 1.0
    covariance[7] = 2.0
    covariance[14] = 3.0

    position = rotate_vector(rotation, (1.0, 0.0, 0.0))
    output_covariance = transform_pose_covariance(covariance, rotation)

    assert position == pytest.approx((0.0, 1.0, 0.0))
    assert output_covariance[0] == pytest.approx(2.0)
    assert output_covariance[7] == pytest.approx(1.0)
    assert output_covariance[14] == pytest.approx(3.0)


def test_pose_covariance_diagonal_gets_minimum_variances():
    covariance = [0.0] * 36

    output_covariance = bound_pose_covariance_diagonal(
        covariance,
        min_position_variance=0.0025,
        min_orientation_variance=0.01,
        min_yaw_variance=0.0225,
    )

    assert output_covariance[0] == pytest.approx(0.0025)
    assert output_covariance[7] == pytest.approx(0.0025)
    assert output_covariance[14] == pytest.approx(0.0025)
    assert output_covariance[21] == pytest.approx(0.01)
    assert output_covariance[28] == pytest.approx(0.01)
    assert output_covariance[35] == pytest.approx(0.0225)


def test_pose_covariance_diagonal_keeps_larger_variances():
    covariance = [0.0] * 36
    covariance[0] = 0.5
    covariance[35] = 0.25

    output_covariance = bound_pose_covariance_diagonal(
        covariance,
        min_position_variance=0.0025,
        min_orientation_variance=0.01,
        min_yaw_variance=0.0225,
    )

    assert output_covariance[0] == pytest.approx(0.5)
    assert output_covariance[35] == pytest.approx(0.25)
