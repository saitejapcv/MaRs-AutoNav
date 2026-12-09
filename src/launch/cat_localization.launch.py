import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_path = get_package_share_directory('caterpillar_challenge')
    ekf_config_file = os.path.join(pkg_path, 'config', 'ekf.yaml')
    ekf_zed_config_file = os.path.join(pkg_path, 'config', 'ekf_zed_vio.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    use_zed_vio = LaunchConfiguration('use_zed_vio', default='false')
    odom_topic = LaunchConfiguration('odom_topic', default='/odom')
    imu_topic = LaunchConfiguration('imu_topic', default='/imu/data')
    camera_image_topic = LaunchConfiguration('camera_image_topic', default='/camera/image_raw')
    camera_info_topic = LaunchConfiguration('camera_info_topic', default='/camera/camera_info')
    camera_frame = LaunchConfiguration('camera_frame', default='camera_optical_link')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true'
    )

    declare_use_zed_vio = DeclareLaunchArgument(
        'use_zed_vio',
        default_value='false',
        description='Use ZED 2i VIO EKF config (vx, vy, vyaw; no wheel encoders) when true'
    )

    declare_odom_topic = DeclareLaunchArgument(
        'odom_topic',
        default_value='/odom',
        description='Odometry topic fed to EKF odom0 (e.g. /odom in sim or /zed/zed_node/odom on real rover)'
    )

    declare_imu_topic = DeclareLaunchArgument(
        'imu_topic',
        default_value='/imu/data',
        description='6-DOF IMU topic fed to EKF imu0 (e.g. /imu/data or /zed/zed_node/imu/data)'
    )

    declare_camera_image_topic = DeclareLaunchArgument(
        'camera_image_topic',
        default_value='/camera/image_raw',
        description='RGB camera image topic for ArUco localizer'
    )

    declare_camera_info_topic = DeclareLaunchArgument(
        'camera_info_topic',
        default_value='/camera/camera_info',
        description='RGB camera info topic for ArUco localizer'
    )

    declare_camera_frame = DeclareLaunchArgument(
        'camera_frame',
        default_value='camera_optical_link',
        description='Optical frame ID of the RGB camera'
    )

    ekf_remappings = [
        ('/odometry/filtered', '/odometry/local'),
        ('/odom', odom_topic),
        ('/imu/data', imu_topic),
    ]

    # 1a. EKF Node (Simulation / Wheel-Encoder Mode: vx + IMU vyaw/ax)
    ekf_wheel_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        condition=UnlessCondition(use_zed_vio),
        parameters=[ekf_config_file, {'use_sim_time': use_sim_time}],
        remappings=ekf_remappings
    )

    # 1b. EKF Node (Real-Rover Encoderless ZED 2i VIO Mode: vx, vy, vyaw + IMU vyaw/ax)
    ekf_zed_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        condition=IfCondition(use_zed_vio),
        parameters=[ekf_zed_config_file, {'use_sim_time': use_sim_time}],
        remappings=ekf_remappings
    )

    # 2. ArUco Visual Localizer Node
    # Detects passive wall markers on Starting Zone perimeter.
    # Broadcasts map -> odom transform and locks initial pose.
    aruco_localizer_node = Node(
        package='caterpillar_challenge',
        executable='aruco_localizer.py',
        name='aruco_localizer',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'camera_image_topic': camera_image_topic,
            'camera_info_topic': camera_info_topic,
            'map_frame': 'map',
            'odom_frame': 'odom',
            'base_frame': 'base_footprint',
            'camera_frame': camera_frame,
            'marker_size': 0.192,
            'publish_debug_image': True,
            'tf_broadcast_rate': 30.0,
            'ema_alpha': 0.20,
            'lock_threshold_count': 3
        }]
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_use_zed_vio,
        declare_odom_topic,
        declare_imu_topic,
        declare_camera_image_topic,
        declare_camera_info_topic,
        declare_camera_frame,
        ekf_wheel_node,
        ekf_zed_node,
        aruco_localizer_node
    ])
