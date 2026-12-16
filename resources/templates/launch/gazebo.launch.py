import os
from pathlib import Path
import shlex

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import ExecuteProcess
from launch.actions import IncludeLaunchDescription
from launch.actions import OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.substitutions import NotSubstitution
from launch.substitutions import PathJoinSubstitution
from launch.substitutions import PythonExpression

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    resources_package = '{package_name}'

    pkg_share = Path(get_package_share_directory(resources_package))
    for variable in ('GZ_SIM_RESOURCE_PATH', 'SDF_PATH'):
        paths = os.environ.get(variable, '').split(os.pathsep)
        for resource_dir in (
            str(pkg_share.parent),
            str(pkg_share / 'worlds'),
            str(pkg_share / 'worlds' / 'meshes'),
        ):
            if resource_dir not in paths:
                paths.insert(0, resource_dir)
        os.environ[variable] = os.pathsep.join(filter(None, paths))

    gazebo_world_launch_arg = DeclareLaunchArgument(
        'gazebo_world', default_value=str(pkg_share / 'worlds' / '{gazebo_world_file}')
    )
    use_ros2_control = LaunchConfiguration('use_ros2_control')
    use_ros2_control_arg = DeclareLaunchArgument(
        'use_ros2_control',
        default_value='false',
        description='Include ros2_control configuration in URDF'
    )

    def start_gazebo(context):
        world = LaunchConfiguration('gazebo_world').perform(context)
        if os.getenv('GZ_SIM_WORLD'):
            world = str(pkg_share / 'worlds' / (os.environ['GZ_SIM_WORLD'] + '.sdf'))
        gz_launch = Path(get_package_share_directory('ros_gz_sim')) / 'launch' / 'gz_sim.launch.py'
        server_only = IfCondition(LaunchConfiguration('headless')).evaluate(context)
        gz_args = ('-s --headless-rendering ' if server_only else '') + '-r ' + shlex.quote(world)
        return [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gz_launch)),
            launch_arguments={{'gz_args': gz_args}}.items(),
        )]

    # Spawn
    spawn = Node(
            package='ros_gz_sim',
            executable='create',
            arguments=[
                '-name', '{robot_name}',
                '-x', LaunchConfiguration('spawn_x'),
                '-y', LaunchConfiguration('spawn_y'),
                '-z', LaunchConfiguration('spawn_z'),
                '-Y', LaunchConfiguration('spawn_yaw'),
                '-topic', '/robot_description',
            ],
            output='screen',
    )

    use_sim_time = LaunchConfiguration('use_sim_time')
    use_sim_time_launch_arg = DeclareLaunchArgument('use_sim_time', default_value='true')
    use_rviz = LaunchConfiguration('use_rviz')
    use_rviz_arg = DeclareLaunchArgument('use_rviz', default_value='{use_rviz_default}')
    use_px4 = LaunchConfiguration('use_px4')
    use_px4_arg = DeclareLaunchArgument('use_px4', default_value='false')
    use_sverk = LaunchConfiguration('use_sverk')
    use_sverk_arg = DeclareLaunchArgument('use_sverk', default_value='false')
    use_ekf = LaunchConfiguration('use_ekf')
    use_ekf_arg = DeclareLaunchArgument('use_ekf', default_value='{use_ekf_default}')

    robot_state_publisher = IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare(resources_package),
                    'launch',
                    'description.launch.py',
                ]),
            ]),

            launch_arguments={{
                'use_sim_time': use_sim_time,
                'use_ros2_control': use_ros2_control,
            }}.items(),
    )

    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare(resources_package),
                'launch',
                'display.launch.py',
            ]),
        ]),

        condition=IfCondition(use_rviz),
        launch_arguments={{
            'use_sim_time': use_sim_time,
            'use_ros2_control': use_ros2_control,
            'start_description': 'false',
            'start_joint_publisher': str(not {simulated_joint_states}).lower(),
        }}.items(),
    )

    scan_merger = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(pkg_share / 'launch' / 'scan_merger.launch.py')),
        launch_arguments={{
            'use_sim_time': use_sim_time,
            'gazebo_scan': '{native_gazebo_scan}',
            'gazebo_scan_visual': NotSubstitution(LaunchConfiguration('headless')),
            'gazebo_model': '{robot_name}',
            'gazebo_model_frame': '{ekf_base_frame}',
        }}.items(),
        condition=IfCondition('{has_lidars}'),
    )

    gz_bridge_parameter = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[{gz_msgs_prefix}.Clock',{sensors_bridge_args}{motion_bridges}{scan_gazebo_bridge}
        ],
        output='screen',
        parameters=[{{
            'use_sim_time': use_sim_time,
        }}],
    )

    camera_topics = [{cameras_topics_comma_sep}]
    gz_bridge_camera = Node(
        package='ros_gz_image',
        executable='image_bridge',
        arguments=camera_topics,
        output='screen'
    )

    ekf_node = Node(
        package='{package_name}',
        executable='ekf_fusion_node.py',
        name='ekf_fusion_node',
        condition=IfCondition(use_ekf),
        parameters=[{{'use_sim_time': use_sim_time, 'base_frame': '{ekf_base_frame}'}}],
        output='screen',
    )

    # Sverk offboard_control
    offboard_control = Node(
        package='offboard_control',
        executable='offboard_control',
        name='offboard_control',
        condition=IfCondition(use_sverk),
        parameters=[
            {{'simulator': True}}
        ],
        output='screen'
    )

    px4_condition = PythonExpression(['"', use_px4, '" == "true" or "', use_sverk, '" == "true"'])
    px4 = ExecuteProcess(
        cmd=['px4'],
        name='px4',
        output='screen',
        shell=True,
        condition=IfCondition(px4_condition),
        env={{
            **os.environ,
            'PX4_GZ_STANDALONE': '1',
            'PX4_SYS_AUTOSTART': '{px4AirframeId}',
            'PX4_GZ_MODEL_NAME': '{robot_name}',
        }}
    )

    return LaunchDescription([
        use_sim_time_launch_arg,
        use_rviz_arg,
        use_px4_arg,
        use_sverk_arg,
        use_ekf_arg,
        gazebo_world_launch_arg,
        DeclareLaunchArgument('spawn_x', default_value='{spawn_x}'),
        DeclareLaunchArgument('spawn_y', default_value='{spawn_y}'),
        DeclareLaunchArgument('spawn_z', default_value='{spawn_z}'),
        DeclareLaunchArgument('spawn_yaw', default_value='{spawn_yaw}'),
        DeclareLaunchArgument('headless', default_value='{gazebo_headless}'),
        use_ros2_control_arg,
        robot_state_publisher,
        rviz,
        OpaqueFunction(function=start_gazebo),
        spawn,
        gz_bridge_parameter,
        scan_merger,
        *([gz_bridge_camera] if camera_topics else []),
        ekf_node,
        offboard_control,
        px4,
    ])
