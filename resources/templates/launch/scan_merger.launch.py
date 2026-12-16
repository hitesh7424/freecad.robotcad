from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    available_topics = {scan_available_topics}
    return LaunchDescription([
        DeclareLaunchArgument(
            'scan_topics',
            default_value={scan_topics_default},
            description=(
                'Comma-separated lidar topics to include. Use none to disable merging. '
                f"Available topics: {{available_topics or 'none'}}."
            ),
        ),
        DeclareLaunchArgument('scan_target_frame', default_value={scan_target_frame}),
        DeclareLaunchArgument('scan_fixed_frame', default_value='odom'),
        DeclareLaunchArgument('scan_min_height', default_value='-0.2'),
        DeclareLaunchArgument('scan_max_height', default_value='0.5'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('gazebo_scan', default_value='false'),
        DeclareLaunchArgument('gazebo_scan_visual', default_value='false'),
        DeclareLaunchArgument('gazebo_model', default_value=''),
        DeclareLaunchArgument('gazebo_model_frame', default_value='base_footprint'),
        Node(
            package='{package_name}',
            executable='scan_merger.py',
            name='scan_merger',
            output='screen',
            parameters=[{{
                'scan_topics': ParameterValue(LaunchConfiguration('scan_topics'), value_type=str),
                'gazebo_scan': ParameterValue(LaunchConfiguration('gazebo_scan'), value_type=bool),
                'gazebo_scan_visual': ParameterValue(LaunchConfiguration('gazebo_scan_visual'), value_type=bool),
                'gazebo_model': ParameterValue(LaunchConfiguration('gazebo_model'), value_type=str),
                'gazebo_model_frame': LaunchConfiguration('gazebo_model_frame'),
                'available_scan_topics': available_topics,
                'pointcloud_topics': {scan_pointcloud_topics},
                'target_frame': LaunchConfiguration('scan_target_frame'),
                'fixed_frame': LaunchConfiguration('scan_fixed_frame'),
                'min_height': ParameterValue(LaunchConfiguration('scan_min_height'), value_type=float),
                'max_height': ParameterValue(LaunchConfiguration('scan_max_height'), value_type=float),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }}],
        ),
    ])
