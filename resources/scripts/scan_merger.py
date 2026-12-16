#!/usr/bin/env python3
"""Project selected lidar returns into one planar ROS LaserScan."""

from collections import deque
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
from sensor_msgs_py.point_cloud2 import read_points_numpy
from tf2_ros import Buffer, TransformException, TransformListener


class ScanMerger(Node):
    def __init__(self):
        super().__init__('scan_merger')
        read_only = ParameterDescriptor(read_only=True)
        self.declare_parameter(
            'scan_topics', '',
            ParameterDescriptor(description='Comma-separated raw lidar topics included in /scan.'),
        )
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
        return bins, distances[valid]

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
        try:
            for stamp, message in batch:
                bins, distances = self.project(message, stamp, reference_stamp)
                np.minimum.at(ranges, bins, distances)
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
