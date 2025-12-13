import os
import numpy as np
import open3d as o3d

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header

INPUT_PCD_PATH = "/app/data/lidar_scan.pcd"
SHARED_NPY_PATH = "/app/shared/raw_pointcloud.npy"


class PointCloudPublisher(Node):
    def __init__(self):
        super().__init__("pointcloud_publisher_node")

        self.publisher_ = self.create_publisher(PointCloud2, "/raw_pointcloud", 10)

        self.points_xyz = None

        if not os.path.exists(INPUT_PCD_PATH):
            self.get_logger().error(f"PCD file not found: {INPUT_PCD_PATH}")
        else:
            pcd = o3d.io.read_point_cloud(INPUT_PCD_PATH)
            self.points_xyz = np.asarray(pcd.points, dtype=np.float32)
            self.get_logger().info(f"Loaded PCD with {self.points_xyz.shape[0]} points.")

            os.makedirs(os.path.dirname(SHARED_NPY_PATH), exist_ok=True)
            np.save(SHARED_NPY_PATH, self.points_xyz)

        self.published_once = False

        self.timer = self.create_timer(1.0, self.timer_callback)

    def numpy_to_pc2(self, points_xyz: np.ndarray, frame_id: str) -> PointCloud2:
        msg = PointCloud2()

        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = frame_id
        msg.header = header

        if points_xyz is None or len(points_xyz) == 0:
            msg.height = 1
            msg.width = 0
            msg.is_dense = False
            msg.is_bigendian = False
            msg.point_step = 12
            msg.row_step = 0
            msg.fields = [
                PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
                PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
                PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            ]
            msg.data = b""
            return msg

        msg.height = 1
        msg.width = len(points_xyz)
        msg.is_dense = True
        msg.is_bigendian = False

        msg.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]

        msg.point_step = 12
        msg.row_step = msg.point_step * msg.width
        msg.data = points_xyz.astype(np.float32).tobytes()

        return msg

    def timer_callback(self):
        if self.published_once:
            return

        if self.points_xyz is None:
            return

        if self.count_subscribers("/raw_pointcloud") == 0:
            self.get_logger().info("Waiting for subscriber on /raw_pointcloud...")
            return

        msg = self.numpy_to_pc2(self.points_xyz, "lidar_frame")
        self.publisher_.publish(msg)
        self.get_logger().info("Published /raw_pointcloud (once). Shutting down publisher.")

        self.published_once = True
        rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = PointCloudPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()



if __name__ == "__main__":
    main()
