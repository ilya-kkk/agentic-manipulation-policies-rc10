#!/usr/bin/env python3
"""Gazebo Harmonic RGBD packs XYZ in camera-body axes (forward, left, up)."""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import dtype_from_fields


CAMERAS = (
    ('/camera/body_points', '/camera/points', 'camera_optical_frame'),
    ('/wrist_camera/body_points', '/wrist_camera/points', 'wrist_camera_optical_frame'),
    ('/j1_camera/body_points', '/j1_camera/points', 'j1_camera_optical_frame'),
)


class OpticalCloud(Node):
    def __init__(self):
        super().__init__('optical_cloud')
        for source, target, frame in CAMERAS:
            publisher = self.create_publisher(PointCloud2, target, 5)
            self.create_subscription(
                PointCloud2, source,
                lambda cloud, pub=publisher, optical=frame: self.convert(cloud, pub, optical),
                qos_profile_sensor_data)

    def convert(self, cloud, publisher, frame):
        dtype = dtype_from_fields(cloud.fields,point_step=cloud.point_step)
        pts = np.ndarray((cloud.height,cloud.width), dtype=dtype, buffer=cloud.data,
                         strides=(cloud.row_step,cloud.point_step))
        forward = pts['x'].copy()
        pts['x'] = -pts['y']
        pts['y'] = -pts['z']
        pts['z'] = forward
        cloud.header.frame_id = frame
        publisher.publish(cloud)


if __name__ == '__main__':
    rclpy.init()
    node = OpticalCloud()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
