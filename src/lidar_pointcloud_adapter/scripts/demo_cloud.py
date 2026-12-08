#!/usr/bin/env python3
"""Publish a generated PointCloud2 scene so the adapter can be tried without a LiDAR."""
import math
import struct

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField


class DemoCloud(Node):
    def __init__(self):
        super().__init__("lidar_adapter_demo")
        self.publisher = self.create_publisher(PointCloud2, "/demo/points", qos_profile_sensor_data)

        # Deliberately use Z, X, Y order and two different numeric types.
        self.cloud = PointCloud2()
        self.cloud.header.frame_id = "demo_lidar"
        self.cloud.height = 1
        self.cloud.fields = [
            PointField(name="z", offset=0, datatype=PointField.FLOAT64, count=1),
            PointField(name="x", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=12, datatype=PointField.FLOAT32, count=1),
        ]
        record = struct.Struct("<dff")
        data = bytearray()
        for ring in range(1, 13):
            radius = ring * 0.35
            for degree in range(0, 360, 2):
                theta = math.radians(degree)
                data.extend(record.pack(
                    0.28 * radius * math.sin(3 * theta),
                    radius * math.cos(theta),
                    radius * math.sin(theta),
                ))
        self.cloud.point_step = record.size
        self.cloud.row_step = len(data)
        self.cloud.width = len(data) // record.size
        self.cloud.data = bytes(data)
        self.cloud.is_dense = True
        self.timer = self.create_timer(0.1, self.publish_cloud)

    def publish_cloud(self):
        self.cloud.header.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(self.cloud)


def main():
    rclpy.init()
    node = DemoCloud()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
