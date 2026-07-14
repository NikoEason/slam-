#!/usr/bin/env python3
import math
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, LaserScan
from sensor_msgs_py import point_cloud2
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
import tf2_ros
from rclpy.duration import Duration
from geometry_msgs.msg import TransformStamped

class PointCloud2ToLaserScan(Node):
    def __init__(self):
        super().__init__('pointcloud2_to_laserscan')

        self.declare_parameter('cloud_topic',   '/livox/lidar')
        self.declare_parameter('scan_topic',    '/scan')
        self.declare_parameter('angle_min',     -math.pi)
        self.declare_parameter('angle_max',      math.pi)
        self.declare_parameter('angle_increment', math.radians(0.1))
        self.declare_parameter('range_min',      0.05)
        self.declare_parameter('range_max',     200.0)
        self.declare_parameter('min_height',     0.0)
        self.declare_parameter('max_height',     0.5)

        cloud_topic    = self.get_parameter('cloud_topic').get_parameter_value().string_value
        scan_topic     = self.get_parameter('scan_topic').get_parameter_value().string_value
        self.angle_min = self.get_parameter('angle_min').get_parameter_value().double_value
        self.angle_max = self.get_parameter('angle_max').get_parameter_value().double_value
        self.angle_inc = self.get_parameter('angle_increment').get_parameter_value().double_value
        self.range_min = self.get_parameter('range_min').get_parameter_value().double_value
        self.range_max = self.get_parameter('range_max').get_parameter_value().double_value
        self.min_h     = self.get_parameter('min_height').get_parameter_value().double_value
        self.max_h     = self.get_parameter('max_height').get_parameter_value().double_value

        qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10000)
        self.pub = self.create_publisher(LaserScan, scan_topic, qos)
        self.sub = self.create_subscription(
        PointCloud2, cloud_topic, self.cloud_callback, qos)

    
        self.num_readings = int(math.floor((self.angle_max - self.angle_min) / self.angle_inc)) + 1

    def cloud_callback(self, cloud: PointCloud2):

        scan = LaserScan()
        scan.header = cloud.header
        scan.header.frame_id = cloud.header.frame_id
        scan.header.stamp = cloud.header.stamp
        scan.angle_min = float(self.angle_min)
        scan.angle_max = float(self.angle_max)
        scan.angle_increment = float(self.angle_inc)
        scan.time_increment = 0.0
        scan.scan_time = 0.0
        scan.range_min = float(self.range_min)
        scan.range_max = float(self.range_max)
        scan.ranges = [float('inf')] * self.num_readings
        scan.intensities = []

        for x, y, z in point_cloud2.read_points(cloud,
                                                field_names=('x','y','z'),
                                                skip_nans=True):
            if z < self.min_h or z > self.max_h:
                continue

            r = math.hypot(x, y)
            if r < self.range_min or r > self.range_max:
                continue
            theta = math.atan2(y, x)

            if theta < self.angle_min or theta > self.angle_max:
                continue

            idx = int((theta - self.angle_min) / self.angle_inc)
            if r < scan.ranges[idx]:
                scan.ranges[idx] = r

        self.pub.publish(scan)


def main(args=None):
    rclpy.init(args=args)
    node = PointCloud2ToLaserScan()
    rclpy.spin(node)
    rclpy.shutdown()
