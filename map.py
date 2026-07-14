import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
import sensor_msgs_py.point_cloud2 as pc2
import numpy as np
import open3d as o3d
import time

class PointCloudSaver(Node):
    def __init__(self):
        super().__init__('point_cloud_saver')
        # Create subscription to /cloud_registered topic
        self.subscription = self.create_subscription(
            PointCloud2,
            '/cloud_registered',
            self.listener_callback,
            10000)
        # Create timer to stop node after 30 seconds
        self.timer = self.create_timer(30.0, self.timer_callback)
        self.all_points = []
        self.start_time = time.time()
        self.get_logger().info('Point cloud saver node started, subscribing to /cloud_registered')
        self.shutdown_flag = False

    def listener_callback(self, msg):
        # Check if 30 seconds have not yet passed
        if time.time() - self.start_time < 30:
            try:
                # Read points with x, y, z fields, skipping NaNs
                points = pc2.read_points_numpy(msg, field_names=("x", "y", "z"), skip_nans=True)
                self.all_points.append(points)
                # self.get_logger().info(f'Received point cloud with {len(points)} points')
            except Exception as e:
                self.get_logger().error(f'Failed to process point cloud: {str(e)}')
        else:
            self.get_logger().info('30 seconds elapsed, ignoring new points')

    def timer_callback(self):
        self.get_logger().info('30 seconds elapsed, saving point cloud and shutting down')
        self.save_point_cloud()
        self.shutdown_flag = True
        self.timer.cancel()
        # self.destroy_node()
        # rclpy.shutdown()

    def save_point_cloud(self):
        if not self.all_points:
            self.get_logger().info('No points to save')
            return
        try:
            # Merge all point clouds into a single numpy array
            points_array = np.vstack(self.all_points)
            self.get_logger().info(f'Merged {len(self.all_points)} frames with {points_array.shape[0]} points')
            # Create Open3D PointCloud
            pcd = o3d.geometry.PointCloud()
            pcd.points = o3d.utility.Vector3dVector(points_array)
            # Save to PCD file
            save_path = '/home/jetson/pole_detect/map.pcd'
            o3d.io.write_point_cloud(save_path, pcd)
            self.get_logger().info(f'Point cloud saved to {save_path}')
        except Exception as e:
            self.get_logger().error(f'Failed to save point cloud: {str(e)}')

def main(args=None):
    rclpy.init(args=args)
    node = PointCloudSaver()
    try:
        while not node.shutdown_flag:
            rclpy.spin_once(node)
    except KeyboardInterrupt:
        node.get_logger().info('Node interrupted by user')
    except Exception as e:
        node.get_logger().error(f'Node failed: {str(e)}')
    finally:
        if rclpy.ok():
            node.save_point_cloud()  # Ensure points are saved on unexpected exit
            node.destroy_node()
            rclpy.shutdown()

if __name__ == '__main__':
    main()