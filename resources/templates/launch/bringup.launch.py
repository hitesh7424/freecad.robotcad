from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = Path(get_package_share_directory('{package_name}'))

    use_sim_time = LaunchConfiguration('use_sim_time')
    headless = LaunchConfiguration('headless')
    use_rviz = LaunchConfiguration('use_rviz')
    use_ekf = LaunchConfiguration('use_ekf')
    use_slam = LaunchConfiguration('use_slam')
    use_adrc = LaunchConfiguration('use_adrc')

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(pkg_share / 'launch' / 'gazebo.launch.py')),
        launch_arguments={{
            'use_sim_time': use_sim_time,
            'headless': headless,
            'use_rviz': use_rviz,
            'use_ekf': use_ekf,
        }}.items(),
    )

    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(pkg_share / 'launch' / 'nav2_slam.launch.py')),
        condition=IfCondition(use_slam),
        launch_arguments={{'use_sim_time': use_sim_time}}.items(),
    )

    adrc_node = Node(
        package='{package_name}',
        executable='adrc_controller.py',
        name='adrc_controller',
        condition=IfCondition(use_adrc),
        parameters=[{{'use_sim_time': use_sim_time}}],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('headless', default_value='{gazebo_headless}'),
        DeclareLaunchArgument('use_rviz', default_value='{use_rviz_default}'),
        DeclareLaunchArgument('use_ekf', default_value='{use_ekf_default}'),
        DeclareLaunchArgument('use_slam', default_value='false'),
        DeclareLaunchArgument('use_adrc', default_value='false'),
        gazebo_launch,
        slam_launch,
        adrc_node,
    ])
