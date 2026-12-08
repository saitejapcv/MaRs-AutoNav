import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml

def generate_launch_description():
    pkg_path = get_package_share_directory('caterpillar_challenge')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    nav2_params_file = os.path.join(pkg_path, 'config', 'nav2_params.yaml')
    sand_bt_xml = os.path.join(pkg_path, 'behavior_trees', 'nav2_sand_bt.xml')

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true'
    )

    declare_params_file = DeclareLaunchArgument(
        'params_file',
        default_value=nav2_params_file,
        description='Full path to Nav2 parameter file'
    )

    configured_params = RewrittenYaml(
        source_file=LaunchConfiguration('params_file'),
        param_rewrites={'default_nav_to_pose_bt_xml': sand_bt_xml},
        convert_types=True
    )

    # Include Nav2 standard navigation bringup
    nav2_navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': configured_params,
            'autostart': 'true',
            'use_composition': 'False'
        }.items()
    )

    # Command Velocity Relay: ensures /cmd_vel from Nav2 reaches /diff_drive_base_controller/cmd_vel_unstamped
    cmd_vel_relay = Node(
        package='caterpillar_challenge',
        executable='cmd_vel_relay.py',
        name='cmd_vel_relay',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_params_file,
        cmd_vel_relay,
        nav2_navigation
    ])
