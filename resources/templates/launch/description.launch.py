from pathlib import Path

import launch
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

import launch_ros
from launch_ros.parameter_descriptions import ParameterValue
import xacro


def publish_description(context):
    model = LaunchConfiguration('model').perform(context)
    use_control = LaunchConfiguration('use_ros2_control').perform(context)
    description = xacro.process_file(model, mappings={{'use_ros2_control': use_control}}).toxml()
    return [launch_ros.actions.Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[
            {{
                # ParameterValue is required to avoid being interpreted as YAML.
                'robot_description': ParameterValue(description, value_type=str),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }},
        ],
    )]


def generate_launch_description():
    pkg_share = Path(launch_ros.substitutions.FindPackageShare('{package_name}').find('{package_name}'))
    default_model_path = pkg_share / 'urdf/{xacro_wrapper_file}'

    use_sim_time_launch_arg = DeclareLaunchArgument('use_sim_time', default_value='true')
    use_ros2_control_arg = DeclareLaunchArgument(
        'use_ros2_control',
        default_value='false',
        description='Include ros2_control configuration in URDF'
    )

    return launch.LaunchDescription([
        launch.actions.DeclareLaunchArgument(
            name='model',
            default_value=str(default_model_path),
            description="Absolute path to the robot's URDF file",
        ),
        use_sim_time_launch_arg,
        use_ros2_control_arg,
        OpaqueFunction(function=publish_description),
    ])
