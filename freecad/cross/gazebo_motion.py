"""Translate supported controller descriptions into Gazebo Sim systems."""

from math import isfinite
from xml.etree import ElementTree as ET


def motion_systems(
    config,
    joints,
    base_link,
    msgs='gz.msgs',
    raw_odom_topic='/odom',
    raw_tf_topic='/tf',
    odom_base_frame=None,
):
    """Return model plugins and directional ROS bridge arguments."""
    gazebo = ET.Element('gazebo')
    bridges = []
    controllers = config.get('controller_manager', {}).get('ros__parameters', {})

    def plugin(filename, name, parameters):
        element = ET.SubElement(gazebo, 'plugin', filename='gz-sim-' + filename + '-system',
                                name='gz::sim::systems::' + name)
        for key, value in parameters:
            ET.SubElement(element, key).text = str(value)

    drives = [name for name, entry in controllers.items() if isinstance(entry, dict)
              and entry.get('type') == 'diff_drive_controller/DiffDriveController']
    for name, entry in controllers.items():
        if not isinstance(entry, dict):
            continue
        params = config.get(name, {}).get('ros__parameters', {})
        if name in drives and len(drives) == 1:
            left = params.get('left_wheel_names', [])
            right = params.get('right_wheel_names', [])
            radius = params.get('wheel_radius', 0)
            spacing = params.get('wheel_separation', 0)
            if not (left and right and set(left + right) <= joints.keys()
                    and all(isinstance(v, (float, int)) and isfinite(v) and v > 0
                            for v in (radius, spacing))):
                continue
            plugin('diff-drive', 'DiffDrive', [
                *(('left_joint', j) for j in left), *(('right_joint', j) for j in right),
                ('wheel_radius', radius), ('wheel_separation', spacing),
                ('topic', '/cmd_vel'), ('odom_topic', raw_odom_topic), ('tf_topic', raw_tf_topic),
                ('frame_id', params.get('odom_frame_id') or 'odom'),
                ('child_frame_id', odom_base_frame or params.get('base_frame_id') or base_link),
            ])
            bridges.extend(['/cmd_vel@geometry_msgs/msg/Twist]' + msgs + '.Twist',
                            f'{raw_odom_topic}@nav_msgs/msg/Odometry[' + msgs + '.Odometry',
                            f'{raw_tf_topic}@tf2_msgs/msg/TFMessage[' + msgs + '.Pose_V'])
        elif (entry.get('type') == 'forward_command_controller/ForwardCommandController'
              and params.get('interface_name') == 'position'):
            for joint in params.get('joints', []):
                if joint not in joints:
                    continue
                topic = '/' + name + '/' + joint + '/position'
                settings = joints[joint]
                parameters = [('joint_name', joint), ('topic', topic)]
                if settings.get('effort', 0) > 0:
                    p_gain = settings['stiffness'] if settings.get('stiffness', 0) > 0 else 30.0
                    d_gain = settings['damping'] if settings.get('damping', 0) > 0 else 15.0
                    parameters.extend([
                        ('p_gain', p_gain), ('d_gain', d_gain),
                        ('i_gain', 5.0), ('cmd_max', settings['effort']), ('cmd_min', -settings['effort']),
                    ])
                else:
                    parameters.append(('use_velocity_commands', 'true'))
                    if settings.get('velocity', 0) > 0:
                        parameters.append(('cmd_max', settings['velocity']))
                plugin('joint-position-controller', 'JointPositionController', parameters)
                bridges.append(topic + '@std_msgs/msg/Float64]' + msgs + '.Double')
        elif entry.get('type') == 'pid_controller/PidController':
            gains_map = params.get('gains', {})
            for joint in params.get('dof_names', []):
                if joint not in joints:
                    continue
                topic = '/' + name + '/' + joint + '/position'
                settings = joints[joint]
                joint_gains = gains_map.get(joint, {}) if isinstance(gains_map, dict) else {}
                p_raw = joint_gains.get('p', params.get(f'gains.{joint}.p', 0))
                i_raw = joint_gains.get('i', params.get(f'gains.{joint}.i', 0))
                d_raw = joint_gains.get('d', params.get(f'gains.{joint}.d', 0))
                p_gain = p_raw if p_raw > 0 else (settings['stiffness'] if settings.get('stiffness', 0) > 0 else 30.0)
                i_gain = i_raw if i_raw > 0 else 5.0
                d_gain = d_raw if d_raw > 0 else (settings['damping'] if settings.get('damping', 0) > 0 else 15.0)
                effort = settings.get('effort', 0) if settings.get('effort', 0) > 0 else 5000.0
                parameters = [
                    ('joint_name', joint), ('topic', topic),
                    ('p_gain', p_gain), ('i_gain', i_gain), ('d_gain', d_gain),
                    ('cmd_max', effort), ('cmd_min', -effort),
                ]
                plugin('joint-position-controller', 'JointPositionController', parameters)
                bridges.append(topic + '@std_msgs/msg/Float64]' + msgs + '.Double')
    if bridges:
        plugin('joint-state-publisher', 'JointStatePublisher', [('topic', '/joint_states')])
        bridges.append('/joint_states@sensor_msgs/msg/JointState[' + msgs + '.Model')
    ET.indent(gazebo, space='    ')
    return (ET.tostring(gazebo, encoding='unicode') if bridges else ''), bridges
