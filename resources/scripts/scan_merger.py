#!/usr/bin/env python3
"""Merge selected lidar returns and publish planar and 3D views."""

from collections import deque
from importlib import import_module
import math

import numpy as np
import rclpy
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32, read_points_numpy
from tf2_ros import Buffer, TransformException, TransformListener


class GazeboScanPublisher:
    """Publish the same bins on Gazebo Transport without angle-based truncation."""

    def __init__(self):
        for transport_module, message_module in (
            ('gz.transport', 'gz.msgs'),
            ('gz.transport15', 'gz.msgs12'),
            ('gz.transport14', 'gz.msgs11'),
            ('gz.transport13', 'gz.msgs10'),
        ):
            try:
                node_type = import_module(transport_module).Node
                self.message_type = import_module(f'{message_module}.laserscan_pb2').LaserScan
                self.message_module = message_module
                break
            except ImportError:
                continue
        else:
            raise ImportError('Gazebo Transport and Messages Python bindings are unavailable')

        self.node = node_type()
        self.publisher = self.node.advertise('/scan', self.message_type)
        if hasattr(self.publisher, 'valid') and not self.publisher.valid():
            raise RuntimeError('Could not advertise Gazebo /scan')

    def publish(self, scan):
        message = self.message_type(
            frame=scan.header.frame_id,
            angle_min=scan.angle_min,
            angle_max=scan.angle_max,
            angle_step=scan.angle_increment,
            range_min=scan.range_min,
            range_max=scan.range_max,
            count=len(scan.ranges),
            vertical_count=1,
            ranges=scan.ranges,
            intensities=scan.intensities,
        )
        message.header.stamp.sec = scan.header.stamp.sec
        message.header.stamp.nsec = scan.header.stamp.nanosec
        message.header.data.add(key='frame_id', value=[scan.header.frame_id])
        if hasattr(self.publisher, 'publish_raw'):
            return self.publisher.publish_raw(message.SerializeToString(), message.DESCRIPTOR.full_name)
        return self.publisher.publish(message)


class GazeboScanVisual:
    """Draw measured lidar endpoints on a marker parented to the Gazebo model."""

    def __init__(self, transport, model):
        self.node = transport.node
        self.model = model
        bindings = transport.message_module
        marker_bindings = import_module(f'{bindings}.marker_pb2')
        self.marker_array = import_module(f'{bindings}.marker_v_pb2').Marker_V
        self.marker_type = marker_bindings.Marker
        self.reply_type = import_module(f'{bindings}.boolean_pb2').Boolean
        self.last_publish_ns = None

    def draw(self, points, model_to_scan, now_ns):
        if self.last_publish_ns is not None and 0 <= now_ns - self.last_publish_ns < 100_000_000:
            return
        self.last_publish_ns = now_ns

        request = self.marker_array()
        marker = request.marker.add(ns=f'{self.model}/merged_scan', id=1, parent=self.model)
        marker.type = self.marker_type.POINTS
        marker.visibility = self.marker_type.GUI
        marker.lifetime.nsec = 300_000_000
        marker.pose.orientation.w = 1.0
        if model_to_scan is not None:
            translation = model_to_scan.translation
            rotation = model_to_scan.rotation
            marker.pose.position.x = translation.x
            marker.pose.position.y = translation.y
            marker.pose.position.z = translation.z
            marker.pose.orientation.x = rotation.x
            marker.pose.orientation.y = rotation.y
            marker.pose.orientation.z = rotation.z
            marker.pose.orientation.w = rotation.w
        for x, y, z in points:
            marker.point.add(x=x, y=y, z=z)
        if marker.point:
            marker.material.diffuse.r = 1.0
            marker.material.diffuse.g = 0.45
            marker.material.diffuse.a = 1.0
            self.node.request('/marker_array', request, self.marker_array, self.reply_type, 10)


class ScanMerger(Node):
    def __init__(self):
        super().__init__('scan_merger')
        read_only = ParameterDescriptor(read_only=True)
        self.declare_parameter(
            'scan_topics', '',
            ParameterDescriptor(description='Comma-separated raw lidar topics included in /scan.'),
        )
        self.declare_parameter('gazebo_scan', False, read_only)
        self.declare_parameter('gazebo_scan_visual', False, read_only)
        self.declare_parameter('gazebo_model', '', read_only)
        self.declare_parameter('gazebo_model_frame', 'base_footprint', read_only)
        self.declare_parameter('available_scan_topics', '', read_only)
        self.declare_parameter('pointcloud_topics', '', read_only)
        self.declare_parameter('target_frame', 'base_link', read_only)
        self.declare_parameter('fixed_frame', 'odom', read_only)
        self.declare_parameter('min_height', -0.2, read_only)
        self.declare_parameter('max_height', 0.5, read_only)
        self.declare_parameter('range_min', 0.05, read_only)
        self.declare_parameter('range_max', 10.0, read_only)
        self.declare_parameter('bins', 1440, read_only)
        self.declare_parameter('max_skew', 0.1, read_only)
        self.declare_parameter('max_age', 0.3, read_only)
        self.target_frame = self.get_parameter('target_frame').value
        self.fixed_frame = self.get_parameter('fixed_frame').value
        self.min_height = self.get_parameter('min_height').value
        self.max_height = self.get_parameter('max_height').value
        self.range_min = self.get_parameter('range_min').value
        self.range_max = self.get_parameter('range_max').value
        self.bins = self.get_parameter('bins').value
        self.max_skew = Duration(seconds=self.get_parameter('max_skew').value)
        self.max_age = Duration(seconds=self.get_parameter('max_age').value)
        if not (
            self.bins >= 2 and 0 <= self.range_min < self.range_max
            and self.min_height < self.max_height
            and 0 < self.max_skew.nanoseconds <= self.max_age.nanoseconds
        ):
            raise ValueError('Invalid merged scan bounds, bins, or timestamp limits')
        self.angle_increment = math.tau / self.bins
        self.publisher = self.create_publisher(LaserScan, '/scan', 10)
        self.gazebo_scan = None
        self.gazebo_visual = None
        self.gazebo_model_frame = self.get_parameter('gazebo_model_frame').value
        if self.get_parameter('gazebo_scan').value:
            try:
                self.gazebo_scan = GazeboScanPublisher()
            except (ImportError, RuntimeError) as error:
                self.get_logger().error(f'Gazebo /scan is unavailable: {error}')
            else:
                model = self.get_parameter('gazebo_model').value
                if model and self.get_parameter('gazebo_scan_visual').value:
                    try:
                        self.gazebo_visual = GazeboScanVisual(self.gazebo_scan, model)
                    except (ImportError, AttributeError) as error:
                        self.get_logger().warn(f'Gazebo scan visualization is unavailable: {error}')
        self.cloud_publisher = self.create_publisher(PointCloud2, '/scan/points', qos_profile_sensor_data)
        self.tf_buffer = Buffer(node=self)
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.samples = {}
        self.inputs = {}
        self.last_stamp = None
        self.last_clock = None
        self.pointcloud_topics = self.parse_topics(self.get_parameter('pointcloud_topics').value)
        self.available = self.parse_topics(self.get_parameter('available_scan_topics').value)
        self.add_on_set_parameters_callback(self.check_selection)
        error = self.check_selection([self.get_parameter('scan_topics')])
        if not error.successful:
            raise ValueError(error.reason)
        self.create_timer(0.025, self.merge)

    @staticmethod
    def parse_topics(value):
        if value.strip().lower() == 'none':
            return {}
        return dict.fromkeys(topic.strip() for topic in value.split(',') if topic.strip())

    def check_selection(self, parameters):
        for parameter in parameters:
            if parameter.name != 'scan_topics':
                continue
            selected = self.parse_topics(parameter.value)
            unknown = selected.keys() - self.available.keys() if self.available else set()
            if {'scan', '/scan'} & selected.keys() or unknown:
                return SetParametersResult(
                    successful=False,
                    reason=f'Select raw lidar topics from available_scan_topics: {", ".join(self.available)}',
                )
        return SetParametersResult(successful=True)

    def update_inputs(self):
        selected = self.parse_topics(self.get_parameter('scan_topics').value)
        if selected.keys() == self.inputs.keys():
            return
        for topic in self.inputs.keys() - selected.keys():
            self.destroy_subscription(self.inputs.pop(topic))
            self.samples.pop(topic, None)
        for topic in selected.keys() - self.inputs.keys():
            self.samples[topic] = deque(maxlen=20)
            use_cloud = topic in self.pointcloud_topics
            self.inputs[topic] = self.create_subscription(
                PointCloud2 if use_cloud else LaserScan,
                topic + '/points' if use_cloud else topic,
                lambda message, source=topic: self.receive(source, message),
                qos_profile_sensor_data,
            )
        self.last_stamp = None

    def receive(self, topic, message):
        stamp = Time.from_msg(message.header.stamp)
        samples = self.samples.get(topic)
        if samples is not None and (not samples or stamp > samples[-1][0]):
            samples.append((stamp, message))

    @staticmethod
    def points(message):
        if isinstance(message, PointCloud2):
            if not message.width or not message.height:
                return np.empty((0, 3))
            return read_points_numpy(message, field_names=('x', 'y', 'z'), skip_nans=True)
        ranges = np.asarray(message.ranges)
        valid = (
            np.isfinite(ranges) & (ranges >= message.range_min) & (ranges <= message.range_max)
        )
        angles = message.angle_min + np.flatnonzero(valid) * message.angle_increment
        distances = ranges[valid]
        return np.column_stack(
            (distances * np.cos(angles), distances * np.sin(angles), np.zeros_like(distances))
        )

    def project(self, message, stamp, reference_stamp):
        if stamp == reference_stamp:
            tf = self.tf_buffer.lookup_transform(
                self.target_frame, message.header.frame_id, stamp
            ).transform
        else:
            tf = self.tf_buffer.lookup_transform_full(
                self.target_frame, reference_stamp, message.header.frame_id, stamp,
                self.fixed_frame,
            ).transform

        points = self.points(message)
        points = points[np.all(np.isfinite(points), axis=1)]
        # Rotate Cartesian returns by the TF quaternion, then translate the sensor origin.
        rotation = np.asarray((tf.rotation.x, tf.rotation.y, tf.rotation.z))
        cross = 2 * np.cross(rotation, points)
        points = points + tf.rotation.w * cross + np.cross(rotation, cross)
        points += (tf.translation.x, tf.translation.y, tf.translation.z)
        distances = np.hypot(points[:, 0], points[:, 1])
        valid = (
            (points[:, 2] >= self.min_height) & (points[:, 2] <= self.max_height)
            & (distances >= self.range_min) & (distances <= self.range_max)
        )
        angles = np.arctan2(points[valid, 1], points[valid, 0])
        bins = np.rint((angles + math.pi) / self.angle_increment).astype(np.intp) % self.bins
        return bins, distances[valid], points[valid]

    def merge(self):
        self.update_inputs()
        now = self.get_clock().now()
        if self.last_clock is not None and now < self.last_clock:
            for samples in self.samples.values():
                samples.clear()
            self.last_stamp = None
        self.last_clock = now
        if now.nanoseconds < 50_000_000 or not self.samples or not all(self.samples.values()):
            return
        # Select a recent common epoch and allow TF time to catch up with sensor data.
        cutoff = min(
            min(samples[-1][0] for samples in self.samples.values()),
            now - Duration(seconds=0.05),
        )
        batch = [
            next((entry for entry in reversed(samples) if entry[0] <= cutoff), None)
            for samples in self.samples.values()
        ]
        if any(entry is None for entry in batch):
            return
        newest = max(stamp for stamp, _ in batch)
        oldest = min(stamp for stamp, _ in batch)
        if (
            (self.last_stamp is not None and newest <= self.last_stamp)
            or newest.nanoseconds == 0 or newest - oldest > self.max_skew
            or now - oldest > self.max_age
        ):
            return
        reference_stamp = newest

        ranges = np.full(self.bins, np.inf, dtype=np.float32)
        clouds = []
        try:
            for stamp, message in batch:
                bins, distances, points = self.project(message, stamp, reference_stamp)
                np.minimum.at(ranges, bins, distances)
                clouds.append(points)
        except TransformException as error:
            self.get_logger().warn(f'Waiting for lidar transforms: {error}', throttle_duration_sec=5)
            return
        except (AssertionError, ValueError) as error:
            self.get_logger().warn(f'Invalid lidar points: {error}', throttle_duration_sec=5)
            return

        scan = LaserScan()
        scan.header.stamp = reference_stamp.to_msg()
        scan.header.frame_id = self.target_frame
        scan.angle_min = -math.pi
        scan.angle_max = scan.angle_min + self.angle_increment * (self.bins - 1)
        scan.angle_increment = self.angle_increment
        scan.range_min = self.range_min
        scan.range_max = self.range_max
        if self.last_stamp is not None:
            scan.scan_time = (reference_stamp - self.last_stamp).nanoseconds / 1e9
        scan.ranges = ranges.tolist()
        self.publisher.publish(scan)
        if self.gazebo_scan and self.gazebo_scan.publish(scan) is False:
            self.get_logger().warn('Could not publish Gazebo /scan', throttle_duration_sec=5)
        publish_cloud = self.cloud_publisher.get_subscription_count()
        if publish_cloud or self.gazebo_visual:
            points = np.concatenate(clouds).astype(np.float32, copy=False)
            if publish_cloud:
                self.cloud_publisher.publish(create_cloud_xyz32(scan.header, points))
            if self.gazebo_visual:
                try:
                    transform = None
                    if self.gazebo_model_frame != self.target_frame:
                        transform = self.tf_buffer.lookup_transform(
                            self.gazebo_model_frame, self.target_frame, reference_stamp,
                        ).transform
                    self.gazebo_visual.draw(points, transform, reference_stamp.nanoseconds)
                except TransformException as error:
                    self.get_logger().warn(
                        f'Waiting for the Gazebo scan display transform: {error}', throttle_duration_sec=5,
                    )
        self.last_stamp = reference_stamp


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = ScanMerger()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
