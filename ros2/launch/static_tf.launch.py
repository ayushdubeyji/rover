#!/usr/bin/env python3
"""
Static Transform Broadcasters for Mecanum Rover Sensors.
Exact geometry:
  - Camera: 11 cm from centre at front (0 deg)
  - ToF Left: 10 cm from centre, rotated +33 deg (+0.57596 rad)
  - ToF Right: 10 cm from centre, rotated -33 deg (-0.57596 rad)
  - Front Ultrasonic: 11 cm from centre at front (0 deg)
  - IMU: Center of chassis
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        # base_footprint -> base_link (ground projection to chassis origin at wheel radius 33.5mm)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_base_footprint_to_base_link',
            arguments=['--x', '0', '--y', '0', '--z', '0.0335',
                       '--roll', '0', '--pitch', '0', '--yaw', '0',
                       '--frame-id', 'base_footprint', '--child-frame-id', 'base_link']
        ),

        # base_link -> camera_link (8 cm from centre, 0 deg)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_base_to_camera',
            arguments=['--x', '0.080', '--y', '0.0', '--z', '0.080',
                       '--roll', '0', '--pitch', '0', '--yaw', '0',
                       '--frame-id', 'base_link', '--child-frame-id', 'camera_link']
        ),

        # camera_link -> camera_optical_frame (REP-103 optical convention)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_camera_to_optical',
            arguments=['--x', '0', '--y', '0', '--z', '0',
                       '--roll', '-1.5707963', '--pitch', '0', '--yaw', '-1.5707963',
                       '--frame-id', 'camera_link', '--child-frame-id', 'camera_optical_frame']
        ),

        # 5x VL53L0X ToF Sensors (94mm ground height = 0.0605m base_link z)
        # FL: (+80mm, +69.6mm, 0 deg)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_base_to_tof_fl',
            arguments=['--x', '0.0800', '--y', '0.0696', '--z', '0.0605',
                       '--roll', '0', '--pitch', '0', '--yaw', '0',
                       '--frame-id', 'base_link', '--child-frame-id', 'tof_fl_link']
        ),

        # FR: (+80mm, -69.6mm, 0 deg)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_base_to_tof_fr',
            arguments=['--x', '0.0800', '--y', '-0.0696', '--z', '0.0605',
                       '--roll', '0', '--pitch', '0', '--yaw', '0',
                       '--frame-id', 'base_link', '--child-frame-id', 'tof_fr_link']
        ),

        # RL: (-80mm, +69.6mm, +135 deg = +2.356194 rad)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_base_to_tof_rl',
            arguments=['--x', '-0.0800', '--y', '0.0696', '--z', '0.0605',
                       '--roll', '0', '--pitch', '0', '--yaw', '2.356194',
                       '--frame-id', 'base_link', '--child-frame-id', 'tof_rl_link']
        ),

        # RR: (-80mm, -69.6mm, -135 deg = -2.356194 rad)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_base_to_tof_rr',
            arguments=['--x', '-0.0800', '--y', '-0.0696', '--z', '0.0605',
                       '--roll', '0', '--pitch', '0', '--yaw', '-2.356194',
                       '--frame-id', 'base_link', '--child-frame-id', 'tof_rr_link']
        ),

        # Pan-Tilt ToF: mounted along optical axis
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_base_to_tof_pantilt',
            arguments=['--x', '0.0800', '--y', '0.0', '--z', '0.0950',
                       '--roll', '0', '--pitch', '0', '--yaw', '0',
                       '--frame-id', 'base_link', '--child-frame-id', 'tof_pantilt_link']
        ),

        # Backwards compatibility ToF frames
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_base_to_tof_front',
            arguments=['--x', '0.0800', '--y', '0.0', '--z', '0.0605',
                       '--roll', '0', '--pitch', '0', '--yaw', '0',
                       '--frame-id', 'base_link', '--child-frame-id', 'tof_front_link']
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_base_to_tof_rear',
            arguments=['--x', '-0.0800', '--y', '0.0', '--z', '0.0605',
                       '--roll', '0', '--pitch', '0', '--yaw', '3.14159',
                       '--frame-id', 'base_link', '--child-frame-id', 'tof_rear_link']
        ),

        # 2x Lateral Ultrasonic Sensors (Left +90 deg, Right -90 deg)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_base_to_us_left',
            arguments=['--x', '0.0', '--y', '0.0515', '--z', '0.0605',
                       '--roll', '0', '--pitch', '0', '--yaw', '1.570796',
                       '--frame-id', 'base_link', '--child-frame-id', 'ultrasonic_left_link']
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_base_to_us_right',
            arguments=['--x', '0.0', '--y', '-0.0515', '--z', '0.0605',
                       '--roll', '0', '--pitch', '0', '--yaw', '-1.570796',
                       '--frame-id', 'base_link', '--child-frame-id', 'ultrasonic_right_link']
        ),

        # base_link -> imu_link
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_base_to_imu',
            arguments=['--x', '0.0', '--y', '0.0', '--z', '0.063',
                       '--roll', '0', '--pitch', '0', '--yaw', '0',
                       '--frame-id', 'base_link', '--child-frame-id', 'imu_link']
        ),

        # base_link -> scan (Virtual 2D LaserScan projection frame)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_base_to_scan',
            arguments=['--x', '0.0', '--y', '0.0', '--z', '0.024',
                       '--roll', '0', '--pitch', '0', '--yaw', '0',
                       '--frame-id', 'base_link', '--child-frame-id', 'scan']
        ),

        # base_link -> mic_array_link (Center mast top: x=0.0m, y=0.0m, z=0.16m)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_base_to_mic_array',
            arguments=['--x', '0.0', '--y', '0.0', '--z', '0.160',
                       '--roll', '0', '--pitch', '0', '--yaw', '0',
                       '--frame-id', 'base_link', '--child-frame-id', 'mic_array_link']
        ),

        # base_link -> ld2402_radar_link (Front center: x=+0.08m, y=0.0m, z=0.06m)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_base_to_ld2402_radar',
            arguments=['--x', '0.080', '--y', '0.0', '--z', '0.060',
                       '--roll', '0', '--pitch', '0', '--yaw', '0',
                       '--frame-id', 'base_link', '--child-frame-id', 'ld2402_radar_link']
        ),
    ])

