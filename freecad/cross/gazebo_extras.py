"""Helpers for Gazebo world/sensor overrides, base_footprint, Nav2/SLAM, and control scripts."""

from __future__ import annotations

from pathlib import Path
from xml.etree import ElementTree as ET
import yaml


DEFAULT_GAZEBO_GUI_PLUGINS = [
    'EntityContextMenuPlugin',
    'GzSceneManager',
    'InteractiveViewControl',
    'CameraTracking',
    'MarkerManager',
    'SelectEntities',
    'Spawn',
    'VisualizationCapabilities',
    'WorldControl',
    'WorldStats',
    'Shapes',
    'Lights',
    'TransformControl',
    'Screenshot',
    'ComponentInspector',
    'EntityTree',
    'VisualizeLidar',
    'ImageDisplay',
    'Teleop',
]

DEFAULT_RVIZ_ITEMS = [
    'Displays',
    'Views',
    'Grid',
    'RobotModel',
    'TF',
]

GAZEBO_PLUGIN_SNIPPETS = {
    'VisualizeLidar': '''<plugin filename="VisualizeLidar" name="Visualize Lidar">
        <gz-gui>
          <property key="state" type="string">docked</property>
        </gz-gui>
      </plugin>''',
    'ImageDisplay': '''<plugin filename="ImageDisplay" name="Image Display">
        <gz-gui>
          <property key="state" type="string">docked</property>
        </gz-gui>
      </plugin>''',
    'Teleop': '''<plugin filename="Teleop" name="Teleop">
        <gz-gui>
          <property key="state" type="string">docked</property>
        </gz-gui>
        <topic>/cmd_vel</topic>
      </plugin>''',
}


def inject_base_footprint(urdf_xml: ET.Element, root_link_name: str, z_offset: float = 0.0) -> ET.Element:
    """Prepend base_footprint link and fixed joint to base_link if not already present."""
    existing_links = {el.get('name') for el in urdf_xml.findall('link')}
    if 'base_footprint' in existing_links or root_link_name == 'base_footprint':
        return urdf_xml

    fp_link = ET.Element('link', name='base_footprint')
    fp_joint = ET.Element('joint', name='base_footprint_joint', type='fixed')
    ET.SubElement(fp_joint, 'parent', link='base_footprint')
    ET.SubElement(fp_joint, 'child', link=root_link_name)
    ET.SubElement(fp_joint, 'origin', rpy='0 0 0', xyz=f'0 0 {z_offset:.6g}')

    # Insert after optional <?xml?>/comment at top of <robot>.
    urdf_xml.insert(0, fp_link)
    urdf_xml.insert(1, fp_joint)
    return urdf_xml



def lidar_sensor_topics(sensors: dict) -> dict[str, tuple[str, str]]:
    """Return exported lidar names, topics, and types for selection and launch."""
    entries = {}
    for name, data in sensors.items():
        sensor = data['gazebo']['sensor']
        topic = sensor.get('topic')
        if topic and sensor['@type'] in {'gpu_lidar', 'gpu_ray', 'lidar', 'ray'}:
            entries[name] = ('/' + topic.strip('/'), sensor['@type'])
    return entries


def scan_merge_export_options(sensors: dict, selection: list[str]) -> tuple:
    """Resolve lidar inputs and reserve /scan for the merger on both transports."""
    lidar_topics = lidar_sensor_topics(sensors)
    occupied = set()
    for data in sensors.values():
        topic = data['gazebo']['sensor'].get('topic')
        if topic:
            topic = '/' + topic.strip('/')
            occupied.update((topic, topic + '/points'))

    raw_topic = '/scan/raw'
    while raw_topic in occupied or raw_topic + '/points' in occupied:
        raw_topic += '_raw'
    raw_aliases = {'/scan': raw_topic} if any(topic == '/scan' for topic, _ in lidar_topics.values()) else {}

    requested = set(selection)
    available = []
    sources = []
    pointcloud_sources = []
    for name, (topic, sensor_type) in lidar_topics.items():
        source = raw_aliases.get(topic, topic)
        available.append(source)
        if '*' in requested or {name, topic, topic.lstrip('/'), source} & requested:
            sources.append(source)
        sensor = sensors[name]['gazebo']['sensor']
        vertical_scan = sensor.get('lidar', sensor.get('ray', {})).get('scan', {}).get('vertical', {})
        # Gazebo can emit non-finite XYZ for a single vertical row.
        if sensor_type in {'gpu_lidar', 'gpu_ray'} and str(vertical_scan.get('samples', 1)) != '1':
            pointcloud_sources.append(source)
    return (
        ','.join(dict.fromkeys(available)), ','.join(dict.fromkeys(sources)),
        ','.join(dict.fromkeys(pointcloud_sources)), raw_aliases,
    )


def apply_sensor_overrides(
    sensors_urdf: str,
    rate_scale: float = 1.0,
    visualize: bool = False,
    imu_link_name: str = '',
    enable_imu: bool = True,
) -> tuple[str, list[str]]:
    """Scale sensor update_rate, set <visualize>, and optionally inject Gazebo IMU sensor."""
    extra_bridges: list[str] = []
    wrapped = f'<root>{sensors_urdf or ""}</root>'
    try:
        root = ET.fromstring(wrapped)
    except ET.ParseError:
        return sensors_urdf, extra_bridges

    vis_text = 'true' if visualize else 'false'
    for sensor in root.findall('.//sensor'):
        vis_el = sensor.find('visualize')
        if vis_el is None:
            vis_el = ET.SubElement(sensor, 'visualize')
        vis_el.text = vis_text

        if rate_scale > 0 and rate_scale != 1.0:
            rate_el = sensor.find('update_rate')
            if rate_el is not None and rate_el.text:
                try:
                    rate_el.text = f'{max(0.5, float(rate_el.text) * rate_scale):.3g}'
                except ValueError:
                    pass

    has_imu = any(s.get('type') == 'imu' for s in root.findall('.//sensor'))
    if enable_imu and imu_link_name and not has_imu:
        gz_el = ET.SubElement(root, 'gazebo', reference=imu_link_name)
        imu_sensor = ET.SubElement(gz_el, 'sensor', type='imu', name='imu_sensor')
        ET.SubElement(imu_sensor, 'always_on').text = 'true'
        ET.SubElement(imu_sensor, 'update_rate').text = f'{max(1.0, 50.0 * rate_scale):.3g}'
        ET.SubElement(imu_sensor, 'visualize').text = vis_text
        ET.SubElement(imu_sensor, 'topic').text = '/imu'
        ET.SubElement(imu_sensor, 'gz_frame_id').text = imu_link_name
        extra_bridges.append('/imu@sensor_msgs/msg/Imu[gz.msgs.IMU')
    elif has_imu:
        extra_bridges.append('/imu@sensor_msgs/msg/Imu[gz.msgs.IMU')

    ET.indent(root, space='  ')
    out = '\n'.join(ET.tostring(child, encoding='unicode') for child in root)
    return out, extra_bridges


def filter_world_gui_plugins(world_path: Path, selected_plugins: list[str]) -> None:
    """Filter <gui><plugin> entries in a Gazebo SDF world file."""
    if not world_path.is_file() or not selected_plugins:
        return
    try:
        tree = ET.parse(world_path)
    except ET.ParseError:
        return

    root = tree.getroot()
    world = root.find('world')
    if world is not None and not any(
        p.get('filename') == 'gz-sim-imu-system' for p in world.findall('plugin')
    ):
        ET.SubElement(world, 'plugin', filename='gz-sim-imu-system', name='gz::sim::systems::Imu')

    gui = root.find('.//gui')
    if gui is None:
        return

    keep = set(selected_plugins) | {'MinimalScene'}
    existing_filenames = set()
    for plugin in list(gui.findall('plugin')):
        fname = plugin.get('filename', '')
        existing_filenames.add(fname)
        if fname and fname not in keep:
            gui.remove(plugin)

    for fname, snippet in GAZEBO_PLUGIN_SNIPPETS.items():
        if fname in keep and fname not in existing_filenames:
            try:
                gui.append(ET.fromstring(snippet))
            except ET.ParseError:
                pass

    ET.indent(root, space='  ')
    tree.write(world_path, encoding='utf-8', xml_declaration=True)


def filter_rviz_config(rviz_path: Path, selected_items: list[str]) -> None:
    """Filter Panels and Displays in robot_description.rviz based on user selection."""
    if not rviz_path.is_file() or not selected_items:
        return
    try:
        data = yaml.safe_load(rviz_path.read_text(encoding='utf-8'))
    except Exception:  # noqa: BLE001
        return
    if not isinstance(data, dict):
        return

    keep = set(selected_items)
    if 'Panels' in data and isinstance(data['Panels'], list):
        data['Panels'] = [p for p in data['Panels'] if p.get('Name') in keep]

    vm = data.get('Visualization Manager', {})
    if isinstance(vm, dict) and isinstance(vm.get('Displays'), list):
        # Always keep sensor displays; filter standard ones by Name.
        core_names = {'Grid', 'RobotModel', 'TF'}
        vm['Displays'] = [
            d for d in vm['Displays']
            if d.get('Name') not in core_names or d.get('Name') in keep
        ]

    rviz_path.write_text(yaml.safe_dump(data, sort_keys=False), encoding='utf-8')


def export_nav2_slam_files(
    pkg_path: Path,
    package_name: str,
    robot_name: str,
    fixed_frame: str = 'odom',
    odom_base_frame: str = 'base_link',
) -> None:
    """Generate config/nav2_params.yaml, config/ekf.yaml, and launch/nav2_slam.launch.py."""
    config_dir = pkg_path / 'config'
    launch_dir = pkg_path / 'launch'
    config_dir.mkdir(parents=True, exist_ok=True)
    launch_dir.mkdir(parents=True, exist_ok=True)

    publish_ekf_tf = odom_base_frame != 'base_footprint'
    ekf_yaml = {
        'ekf_filter_node': {
            'ros__parameters': {
                'frequency': 30.0,
                'two_d_mode': True,
                'publish_tf': publish_ekf_tf,
                'map_frame': 'map',
                'odom_frame': fixed_frame or 'odom',
                'base_link_frame': odom_base_frame,
                'world_frame': fixed_frame or 'odom',
                'odom0': '/odom',
                'odom0_config': [
                    False, False, False,
                    False, False, False,
                    True, True, False,
                    False, False, True,
                    False, False, False,
                ],
                'imu0': '/imu',
                'imu0_config': [
                    False, False, False,
                    False, False, True,
                    False, False, False,
                    False, False, True,
                    True, False, False,
                ],
            },
        },
    }
    (config_dir / 'ekf.yaml').write_text(yaml.safe_dump(ekf_yaml, sort_keys=False), encoding='utf-8')

    nav2_yaml = {
        'amcl': {'ros__parameters': {'use_sim_time': True, 'base_frame_id': 'base_link', 'odom_frame_id': 'odom', 'scan_topic': 'scan'}},
        'bt_navigator': {'ros__parameters': {'use_sim_time': True, 'global_frame': 'map', 'robot_base_frame': 'base_link'}},
        'controller_server': {
            'ros__parameters': {
                'use_sim_time': True,
                'controller_frequency': 20.0,
                'FollowPath': {'plugin': 'dwb_core::DWBLocalPlanner', 'max_vel_x': 0.8, 'min_vel_x': -0.4, 'max_vel_theta': 1.0},
            },
        },
        'planner_server': {
            'ros__parameters': {
                'use_sim_time': True,
                'GridBased': {'plugin': 'nav2_navfn_planner::NavfnPlanner'},
            },
        },
        'slam_toolbox': {
            'ros__parameters': {
                'use_sim_time': True,
                'odom_frame': 'odom',
                'map_frame': 'map',
                'base_frame': 'base_link',
                'scan_topic': '/scan',
                'mode': 'mapping',
            },
        },
    }
    (config_dir / 'nav2_params.yaml').write_text(yaml.safe_dump(nav2_yaml, sort_keys=False), encoding='utf-8')

    nav2_launch = f'''from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = Path(get_package_share_directory('{package_name}'))
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[str(pkg_share / 'config' / 'ekf.yaml'), {{
            'use_sim_time': use_sim_time,
            'publish_tf': ParameterValue(LaunchConfiguration('publish_ekf_tf'), value_type=bool),
        }}],
    )

    slam_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[str(pkg_share / 'config' / 'nav2_params.yaml'), {{'use_sim_time': use_sim_time}}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('publish_ekf_tf', default_value='{str(publish_ekf_tf).lower()}'),
        ekf_node,
        slam_node,
    ])
'''
    (launch_dir / 'nav2_slam.launch.py').write_text(nav2_launch, encoding='utf-8')


def export_control_scripts(
    pkg_path: Path,
    motion_bridges: list[str],
    joints: list,
    joint_name_fn,
) -> str:
    """Write demo_joints.py, ekf_fusion_node.py, and adrc_controller.py, returning CMake install block."""
    scripts_dir = pkg_path / 'scripts'
    scripts_dir.mkdir(parents=True, exist_ok=True)

    joint_limits = {}
    for j in joints:
        jname = joint_name_fn(j)
        scale = 0.001 if j.Type == 'prismatic' else 3.141592653589793 / 180.0
        joint_limits[jname] = (j.LowerLimit * scale, j.UpperLimit * scale)

    joint_topics = []
    has_cmd_vel = any(b.startswith('/cmd_vel@') for b in motion_bridges)
    for b in motion_bridges:
        if '@std_msgs/msg/Float64]' in b:
            topic = b.split('@', 1)[0]
            parts = topic.strip('/').split('/')
            jname = parts[1] if len(parts) >= 2 else ''
            low, high = joint_limits.get(jname, (0.0, 0.5))
            if low == high:
                low, high = 0.0, 0.5
            joint_topics.append((topic, low, high))

    demo_path = scripts_dir / 'demo_joints.py'
    demo_path.write_text(f'''#!/usr/bin/env python3
"""Auto-generated demo script that cycles through all actuated joints."""

import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64


JOINT_TOPICS = {joint_topics!r}
HAS_CMD_VEL = {has_cmd_vel!r}


class DemoJointsNode(Node):
    def __init__(self):
        super().__init__('demo_joints')
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10) if HAS_CMD_VEL else None
        self.joint_pubs = [
            (self.create_publisher(Float64, topic, 10), low, high, topic)
            for topic, low, high in JOINT_TOPICS
        ]

    def run_demo(self):
        self.get_logger().info('Starting joint demo...')
        for pub, low, high, topic in self.joint_pubs:
            for target in (high, low):
                self.get_logger().info(f'Moving {{topic}} -> {{target:.3f}}')
                msg = Float64()
                msg.data = float(target)
                pub.publish(msg)
                time.sleep(2.0)

        if self.cmd_vel_pub is not None:
            twist = Twist()
            self.get_logger().info('Driving forward...')
            twist.linear.x = 0.4
            self.cmd_vel_pub.publish(twist)
            time.sleep(2.0)

            self.get_logger().info('Turning...')
            twist.linear.x = 0.0
            twist.angular.z = 0.5
            self.cmd_vel_pub.publish(twist)
            time.sleep(2.0)

            self.get_logger().info('Stopping.')
            self.cmd_vel_pub.publish(Twist())


def main():
    rclpy.init()
    node = DemoJointsNode()
    try:
        time.sleep(1.0)
        node.run_demo()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
''', encoding='utf-8')
    demo_path.chmod(0o755)

    ekf_path = scripts_dir / 'ekf_fusion_node.py'
    ekf_path.write_text('''#!/usr/bin/env python3
"""2D EKF node fusing raw wheel odometry (/wheel/odom) and /imu to reduce slip drift."""

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class EkfFusionNode(Node):
    def __init__(self):
        super().__init__('ekf_fusion_node')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('odom_frame', 'odom')
        self.base_frame = self.get_parameter('base_frame').value
        self.odom_frame = self.get_parameter('odom_frame').value

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.v = 0.0
        self.w = 0.0
        self.has_imu = False
        self.imu_yaw = 0.0
        self.imu_w = 0.0
        self.imu_ax = 0.0
        self.wall_blocked = False
        self.blocked_dir = 0.0
        self.last_t = None
        self.last_imu_t = None

        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.filt_pub = self.create_publisher(Odometry, '/odometry/filtered', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.create_subscription(Odometry, '/wheel/odom', self._on_wheel_odom, 10)
        self.create_subscription(Imu, '/imu', self._on_imu, 10)
        self.create_timer(0.04, self._publish)

    def _on_wheel_odom(self, msg: Odometry):
        now = self.get_clock().now().nanoseconds * 1e-9
        dt = 0.04 if self.last_t is None else max(1e-4, min(0.5, now - self.last_t))
        self.last_t = now

        wheel_v = msg.twist.twist.linear.x
        wheel_w = msg.twist.twist.angular.z

        # Release wall-block latch if commanded to stop, reverse, or turn
        if self.wall_blocked:
            if abs(wheel_v) < 0.03 or (wheel_v * self.blocked_dir < -0.02) or abs(self.imu_w) > 0.15:
                self.wall_blocked = False

        # Trust IMU gyro for angular velocity during turns without cutting linear velocity
        if self.has_imu and abs(wheel_w - self.imu_w) > 0.15:
            self.w = self.imu_w
        else:
            self.w = 0.7 * self.imu_w + 0.3 * wheel_w if self.has_imu else wheel_w

        self.v = 0.0 if self.wall_blocked else wheel_v

        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt
        self.yaw = math.atan2(math.sin(self.yaw + self.w * dt), math.cos(self.yaw + self.w * dt))

    def _on_imu(self, msg: Imu):
        now = self.get_clock().now().nanoseconds * 1e-9
        dt = 0.02 if self.last_imu_t is None else max(1e-4, min(0.5, now - self.last_imu_t))
        self.last_imu_t = now

        self.has_imu = True
        self.imu_yaw = yaw_from_quat(msg.orientation)
        self.imu_w = msg.angular_velocity.z
        self.imu_ax = msg.linear_acceleration.x

        # Detect sudden straight-line impact deceleration against a wall (ignore normal turns)
        if abs(self.imu_w) < 0.15 and abs(self.v) > 0.05 and (self.imu_ax * self.v) < -1.5:
            dv = self.imu_ax * dt
            if abs(dv) > 0.03:
                self.wall_blocked = True
                self.blocked_dir = 1.0 if self.v > 0 else -1.0
                self.v = 0.0

        err = math.atan2(math.sin(self.imu_yaw - self.yaw), math.cos(self.imu_yaw - self.yaw))
        self.yaw = math.atan2(math.sin(self.yaw + 0.65 * err), math.cos(self.yaw + 0.65 * err))

    def _publish(self):
        stamp = self.get_clock().now().to_msg()
        qz = math.sin(self.yaw * 0.5)
        qw = math.cos(self.yaw * 0.5)

        out = Odometry()
        out.header.stamp = stamp
        out.header.frame_id = self.odom_frame
        out.child_frame_id = self.base_frame
        out.pose.pose.position.x = self.x
        out.pose.pose.position.y = self.y
        out.pose.pose.orientation.z = qz
        out.pose.pose.orientation.w = qw
        out.twist.twist.linear.x = self.v
        out.twist.twist.angular.z = self.w
        self.odom_pub.publish(out)
        self.filt_pub.publish(out)

        tf_msg = TransformStamped()
        tf_msg.header.stamp = stamp
        tf_msg.header.frame_id = self.odom_frame
        tf_msg.child_frame_id = self.base_frame
        tf_msg.transform.translation.x = self.x
        tf_msg.transform.translation.y = self.y
        tf_msg.transform.rotation.z = qz
        tf_msg.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(tf_msg)


def main():
    rclpy.init()
    node = EkfFusionNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
''', encoding='utf-8')
    ekf_path.chmod(0o755)

    adrc_path = scripts_dir / 'adrc_controller.py'
    adrc_path.write_text('''#!/usr/bin/env python3
"""First-order Active Disturbance Rejection Controller (ADRC) for /cmd_vel velocity tracking."""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class AdrcController(Node):
    def __init__(self):
        super().__init__('adrc_controller')
        self.b0 = 2.5
        self.wc = 4.0
        self.wo = 12.0
        self.z1 = 0.0
        self.z2 = 0.0
        self.ref_v = 0.0
        self.ref_w = 0.0
        self.meas_v = 0.0

        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Twist, '/cmd_vel_ref', self._on_ref, 10)
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_timer(0.02, self._step)

    def _on_ref(self, msg: Twist):
        self.ref_v = msg.linear.x
        self.ref_w = msg.angular.z

    def _on_odom(self, msg: Odometry):
        self.meas_v = msg.twist.twist.linear.x

    def _step(self):
        dt = 0.02
        e = self.z1 - self.meas_v
        u0 = self.wc * (self.ref_v - self.z1)
        u = (u0 - self.z2) / self.b0
        self.z1 += dt * (self.z2 + self.b0 * u - 2.0 * self.wo * e)
        self.z2 += dt * (-(self.wo ** 2) * e)

        cmd = Twist()
        cmd.linear.x = max(-1.5, min(1.5, u))
        cmd.angular.z = self.ref_w
        self.pub.publish(cmd)


def main():
    rclpy.init()
    node = AdrcController()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
''', encoding='utf-8')
    adrc_path.chmod(0o755)

    return (
        '\ninstall(PROGRAMS\n'
        '  scripts/demo_joints.py\n'
        '  scripts/ekf_fusion_node.py\n'
        '  scripts/adrc_controller.py\n'
        '  DESTINATION lib/${PROJECT_NAME}\n'
        ')\n'
    )
