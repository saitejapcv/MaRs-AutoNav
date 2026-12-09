import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    """
    Real-Rover Competition Launch File (Encoderless ZED 2i VIO Mode)
    ================================================================
    Starts URDF TF publishers, EKF (ZED 2i VIO + IMU), ArUco localizer,
    Terrain Hazard Perception, Nav2, and optional RViz2 with use_sim_time:=false.

    Assumes hardware drivers are running separately:
    - Low-level motor controller subscribed to /cmd_vel (or /diff_drive_base_controller/cmd_vel_unstamped)
    - ZED 2i ROS 2 wrapper with publish_tf:=false so EKF owns odom -> base_footprint TF
    """
    pkg_path = get_package_share_directory('caterpillar_challenge')
    xacro_file = os.path.join(pkg_path, 'description', 'cat_rover.urdf.xacro')
    rviz_file = os.path.join(pkg_path, 'config', 'cat_rover.rviz')

    robot_description_raw = xacro.process_file(xacro_file).toxml()

    use_perception = LaunchConfiguration('use_perception', default='true')
    use_rviz = LaunchConfiguration('use_rviz', default='false')
    odom_topic = LaunchConfiguration('odom_topic', default='/zed/zed_node/odom')
    imu_topic = LaunchConfiguration('imu_topic', default='/zed/zed_node/imu/data')
    cloud_topic = LaunchConfiguration('cloud_topic', default='/zed/zed_node/point_cloud/cloud_registered')
    image_topic = LaunchConfiguration('image_topic', default='/zed/zed_node/rgb/image_rect_color')
    camera_info_topic = LaunchConfiguration('camera_info_topic', default='/zed/zed_node/rgb/camera_info')
    camera_frame = LaunchConfiguration('camera_frame', default='camera_optical_link')

    declare_args = [
        DeclareLaunchArgument('use_perception', default_value='true',
                              description='Launch ZED terrain_hazard_filter for craters/boulders'),
        DeclareLaunchArgument('use_rviz', default_value='false',
                              description='Launch RViz2 visualization'),
        DeclareLaunchArgument('odom_topic', default_value='/zed/zed_node/odom',
                              description='ZED 2i Visual-Inertial Odometry topic'),
        DeclareLaunchArgument('imu_topic', default_value='/zed/zed_node/imu/data',
                              description='6-DOF IMU topic'),
        DeclareLaunchArgument('cloud_topic', default_value='/zed/zed_node/point_cloud/cloud_registered',
                              description='ZED 2i 3D PointCloud2 topic'),
        DeclareLaunchArgument('image_topic', default_value='/zed/zed_node/rgb/image_rect_color',
                              description='RGB image topic for ArUco localizer'),
        DeclareLaunchArgument('camera_info_topic', default_value='/zed/zed_node/rgb/camera_info',
                              description='CameraInfo topic for ArUco localizer'),
        DeclareLaunchArgument('camera_frame', default_value='camera_optical_link',
                              description='Optical frame ID for ArUco PnP projection'),
    ]

    # 1. Rover URDF & Static Wheel Joint States
    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description_raw, 'use_sim_time': False}]
    )

    node_joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen',
        parameters=[{'use_sim_time': False}]
    )

    # 2. Localization (ZED 2i VIO EKF + ArUco Map Lock)
    localization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_path, 'launch', 'cat_localization.launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'false',
            'use_zed_vio': 'true',
            'odom_topic': odom_topic,
            'imu_topic': imu_topic,
            'camera_image_topic': image_topic,
            'camera_info_topic': camera_info_topic,
            'camera_frame': camera_frame,
        }.items()
    )

    # 3. Perception (ZED 2i Boulders, Craters, Virtual Keepout)
    perception_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_path, 'launch', 'cat_perception.launch.py')
        ),
        condition=IfCondition(use_perception),
        launch_arguments={
            'use_sim_time': 'false',
            'input_cloud_topic': cloud_topic,
            'imu_topic': imu_topic,
        }.items()
    )

    # 4. Nav2 Navigation Stack
    navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_path, 'launch', 'cat_navigation.launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'false',
        }.items()
    )

    # 5. Optional RViz2
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_file],
        parameters=[{'use_sim_time': False}],
        condition=IfCondition(use_rviz)
    )

    return LaunchDescription(declare_args + [
        node_robot_state_publisher,
        node_joint_state_publisher,
        localization_launch,
        perception_launch,
        navigation_launch,
        rviz_node,
    ])
