from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    bridge_node = Node(
        package='drone_bridge',
        executable='bridge_node',
        name='fastlio_to_mavros_odometry',
        output='screen',
        parameters=[{
            'input_topic': '/Odometry',
            'output_topic': '/mavros/odometry/out',
            'parent_frame': 'odom',
            'child_frame': 'base_link',
            'parent_yaw_deg': 157.5,
            'body_to_base_roll_deg': 0.0,
            'body_to_base_pitch_deg': 0.0,
            'body_to_base_yaw_deg': 0.0,
            'min_position_stddev_m': 0.05,
            'min_orientation_stddev_rad': 0.10,
            'min_yaw_stddev_rad': 0.15,
        }],
    )
    odom_to_odom_ned_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='odom_to_odom_ned_tf',
        arguments=[
            '--x', '0',
            '--y', '0',
            '--z', '0',
            '--qx', '0.7071067811865476',
            '--qy', '0.7071067811865476',
            '--qz', '0',
            '--qw', '0',
            '--frame-id', 'odom',
            '--child-frame-id', 'odom_ned',
        ],
    )
    base_link_to_base_link_frd_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_link_to_base_link_frd_tf',
        arguments=[
            '--x', '0',
            '--y', '0',
            '--z', '0',
            '--qx', '1',
            '--qy', '0',
            '--qz', '0',
            '--qw', '0',
            '--frame-id', 'base_link',
            '--child-frame-id', 'base_link_frd',
        ],
    )
    return LaunchDescription([
        bridge_node,
        odom_to_odom_ned_tf,
        base_link_to_base_link_frd_tf,
    ])
