#!/usr/bin/env python3
"""Flatten the 3D LiDAR point cloud into a 2D LaserScan for SLAM / AMCL.

Why: slam_toolbox and AMCL work on LaserScan. The 3D LiDAR sits on a 0.55 m mast
and has 16 beams spanning +-15 deg. Taking, for each azimuth bin, the *closest*
return inside a height band (default 0.30 to 2.0 m above the ground) gives a
"virtual 2D LiDAR" that:
  - sees rack faces, walls and pillars over their full height,
  - ignores the floor (below the band) and the ceiling (above it),
  - is mounted above most transient clutter, which gives cleaner maps than
    the low 2D safety LiDAR alone.

The same idea as the pointcloud_to_laserscan package, in ~60 lines with numpy.

Subscribes  lidar3d/points  (sensor_msgs/PointCloud2, in the LiDAR frame)
Publishes   scan_3d         (sensor_msgs/LaserScan, same frame, 360 deg)
"""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2


class CloudToScan(Node):

    def __init__(self):
        super().__init__('cloud_to_scan')
        # Heights are relative to the LiDAR frame (level, 0.55 m above ground).
        self.min_z = self.declare_parameter('min_height', -0.25).value
        self.max_z = self.declare_parameter('max_height', 1.45).value
        self.range_min = self.declare_parameter('range_min', 0.3).value
        self.range_max = self.declare_parameter('range_max', 30.0).value
        self.n_bins = int(self.declare_parameter('bins', 900).value)

        self.pub = self.create_publisher(LaserScan, 'scan_3d', 10)
        self.create_subscription(PointCloud2, 'lidar3d/points', self.on_cloud,
                                 qos_profile_sensor_data)

    def on_cloud(self, msg: PointCloud2):
        # The Gazebo cloud mixes float32 x/y/z with other field types, so read a
        # structured array and stack the three coordinates.
        cloud = point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        pts = np.stack([cloud['x'], cloud['y'], cloud['z']], axis=1).astype(np.float32)
        pts = pts[np.isfinite(pts).all(axis=1)]
        band = (pts[:, 2] >= self.min_z) & (pts[:, 2] <= self.max_z)
        x, y = pts[band, 0], pts[band, 1]
        r = np.hypot(x, y)
        keep = (r >= self.range_min) & (r <= self.range_max)
        r, ang = r[keep], np.arctan2(y[keep], x[keep])

        inc = 2.0 * math.pi / self.n_bins
        idx = np.clip(((ang + math.pi) / inc).astype(np.int64), 0, self.n_bins - 1)
        ranges = np.full(self.n_bins, np.inf, dtype=np.float32)
        np.minimum.at(ranges, idx, r.astype(np.float32))   # closest return per bin

        scan = LaserScan()
        scan.header = msg.header
        scan.angle_min = -math.pi
        scan.angle_max = math.pi - inc
        scan.angle_increment = inc
        scan.scan_time = 0.1
        scan.range_min = float(self.range_min)
        scan.range_max = float(self.range_max)
        scan.ranges = ranges.tolist()
        self.pub.publish(scan)


def main():
    rclpy.init()
    node = CloudToScan()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
