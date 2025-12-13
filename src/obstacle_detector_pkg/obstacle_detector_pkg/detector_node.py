import os
import numpy as np
import open3d as o3d

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header

SHARED_NPY_PATH = "/app/shared/raw_pointcloud.npy"
RESULT_FILE_PATH = "/app/results/segmentation_result.png"


class ObstacleDetector(Node):
    def __init__(self):
        super().__init__("obstacle_detector_node")

        self.processed_once = False
        self.latest_points = None  

        self.ground_publisher = self.create_publisher(PointCloud2, "/ground_pointcloud", 10)
        self.obstacle_publisher = self.create_publisher(PointCloud2, "/obstacle_pointcloud", 10)

        self.sub = self.create_subscription(
            PointCloud2,
            "/raw_pointcloud",
            self.raw_callback,
            10
        )

        os.makedirs(os.path.dirname(RESULT_FILE_PATH), exist_ok=True)

        self.process_timer = self.create_timer(1.0, self.check_and_process)
        self.start_time = self.get_clock().now()
        self.ros_grace_sec = 3.0



    def raw_callback(self, msg: PointCloud2):
        if self.processed_once:
            return

        pts = self.pc2_to_numpy(msg)
        if pts is None or len(pts) == 0:
            return

        self.latest_points = pts
        self.get_logger().info(f"Received /raw_pointcloud via ROS with {pts.shape[0]} points.")

    def pc2_to_numpy(self, msg: PointCloud2) -> np.ndarray:
        if msg.width == 0:
            return np.empty((0, 3), dtype=np.float32)

        point_step = msg.point_step
        if point_step < 12:
            self.get_logger().warn(f"Unexpected point_step={point_step}.")
            return np.empty((0, 3), dtype=np.float32)

        data = np.frombuffer(msg.data, dtype=np.uint8)
        if len(data) < msg.width * point_step:
            self.get_logger().warn("PointCloud2 data size is smaller than expected.")
            return np.empty((0, 3), dtype=np.float32)

        data = data.reshape((msg.width, point_step))
        xyz = data[:, :12].copy().view(np.float32).reshape((msg.width, 3))
        return xyz

    def numpy_to_pc2(self, points_xyz: np.ndarray, frame_id: str) -> PointCloud2:
        msg = PointCloud2()

        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = frame_id
        msg.header = header

        msg.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        msg.is_bigendian = False
        msg.point_step = 12
        msg.height = 1

        if points_xyz is None or len(points_xyz) == 0:
            msg.width = 0
            msg.is_dense = False
            msg.row_step = 0
            msg.data = b""
            return msg

        points_xyz = np.asarray(points_xyz, dtype=np.float32)
        msg.width = len(points_xyz)
        msg.is_dense = True
        msg.row_step = msg.point_step * msg.width
        msg.data = points_xyz.tobytes()

        return msg

    def process_pointcloud(self, points_xyz: np.ndarray):
        if points_xyz is None or len(points_xyz) == 0:
            return np.empty((0, 3)), np.empty((0, 3))

        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(points_xyz)

        distance_threshold = 0.03
        ransac_n = 3
        num_iterations = 1000

        _, inliers = pcd.segment_plane(
            distance_threshold=distance_threshold,
            ransac_n=ransac_n,
            num_iterations=num_iterations,
        )

        inlier_cloud = pcd.select_by_index(inliers)
        outlier_cloud = pcd.select_by_index(inliers, invert=True)

        inlier_pts = np.asarray(inlier_cloud.points)
        outlier_pts = np.asarray(outlier_cloud.points)

        self.get_logger().info(f"RANSAC found: {len(inlier_pts)} ground pts, {len(outlier_pts)} obstacle pts")
        return inlier_pts, outlier_pts

    def visualize_and_save(self, ground_points, obstacle_points):
        if ((ground_points is None or len(ground_points) == 0) and
                (obstacle_points is None or len(obstacle_points) == 0)):
            return

        def clean(arr):
            if arr is None or len(arr) == 0:
                return None
            arr = np.asarray(arr, dtype=float)
            mask = np.isfinite(arr).all(axis=1)
            arr = arr[mask]
            return arr if len(arr) > 0 else None

        ground_points = clean(ground_points)
        obstacle_points = clean(obstacle_points)

        def down(arr, limit):
            if arr is None:
                return None
            if len(arr) > limit:
                idx = np.random.choice(len(arr), limit, replace=False)
                return arr[idx]
            return arr

        gnd = down(ground_points, 6000)
        obs = down(obstacle_points, 8000)

        fig = plt.figure(figsize=(10, 9))
        fig.patch.set_facecolor("black")
        ax = fig.add_subplot(111, projection="3d")
        ax.set_facecolor("black")

        pane_gray = (0.45, 0.45, 0.45, 1.0)
        for axis in (ax.xaxis, ax.yaxis, ax.zaxis):
            axis.pane.set_facecolor(pane_gray)
            axis.pane.set_edgecolor((1, 1, 1, 0.2))

        ax.tick_params(colors="white", labelsize=8)
        ax.xaxis.label.set_color("white")
        ax.yaxis.label.set_color("white")
        ax.zaxis.label.set_color("white")
        ax.grid(False)
        def glow(points, color, base_size, label=None, strong=False):
            if points is None:
                return

            if strong:
                ax.scatter(points[:,0], points[:,1], points[:,2],
                        s=base_size*8, c=color, alpha=0.06, edgecolors="none", depthshade=False)
                ax.scatter(points[:,0], points[:,1], points[:,2],
                        s=base_size*3, c=color, alpha=0.20, edgecolors="none", depthshade=False)
                ax.scatter(points[:,0], points[:,1], points[:,2],
                        s=base_size,   c=color, alpha=0.95, edgecolors="none", depthshade=False, label=label)
            else:
                ax.scatter(points[:,0], points[:,1], points[:,2],
                        s=base_size, c=color, alpha=0.45, edgecolors="none", depthshade=False, label=label)

        gnd = down(ground_points, 4000)     
        obs = down(obstacle_points, 12000) 

        glow(gnd, "#00ffc3", 6,  "Ground", strong=False)
        glow(obs, "#ff4b4b", 10, "Obstacles", strong=True)


        allpts = []
        if gnd is not None:
            allpts.append(gnd)
        if obs is not None:
            allpts.append(obs)
        allpts = np.vstack(allpts)

        mins = np.nanmin(allpts, axis=0)
        maxs = np.nanmax(allpts, axis=0)
        ctr = (mins + maxs) / 2
        rng = (maxs - mins).max() * 0.6

        ax.set_xlim(ctr[0] - rng, ctr[0] + rng)
        ax.set_ylim(ctr[1] - rng, ctr[1] + rng)
        ax.set_zlim(ctr[2] - rng, ctr[2] + rng)

        try:
            ax.set_box_aspect((1, 1, 1))
        except Exception:
            pass

        ax.set_title("LiDAR Segmentation Result", color="white", fontsize=15, pad=14)
        ax.view_init(elev=22, azim=34)

        leg = ax.legend(loc="upper right")
        for t in leg.get_texts():
            t.set_color("white")
        leg.get_frame().set_facecolor("black")
        leg.get_frame().set_edgecolor("white")

        plt.tight_layout()
        plt.savefig(RESULT_FILE_PATH, dpi=260, facecolor="black")
        plt.close(fig)

        self.get_logger().info(f"Saved visualization → {RESULT_FILE_PATH}")

    def check_and_process(self):
        elapsed = (self.get_clock().now() - self.start_time).nanoseconds / 1e9
        if (self.latest_points is None or len(self.latest_points) == 0) and elapsed < self.ros_grace_sec:
            return

        if self.processed_once:
            return

        points_xyz = None
        source = None

        if self.latest_points is not None and len(self.latest_points) > 0:
            points_xyz = self.latest_points
            source = "ROS topic /raw_pointcloud"
        elif os.path.exists(SHARED_NPY_PATH):
            try:
                points_xyz = np.load(SHARED_NPY_PATH)
                source = "shared NPY fallback"
            except Exception as e:
                self.get_logger().warn(f"Failed loading NPY fallback: {e}")
                return
        else:
            return

        self.get_logger().info(f"Processing pointcloud from: {source}")

        ground, obstacles = self.process_pointcloud(points_xyz)

        self.ground_publisher.publish(self.numpy_to_pc2(ground, "lidar_frame"))
        self.obstacle_publisher.publish(self.numpy_to_pc2(obstacles, "lidar_frame"))

        self.visualize_and_save(ground, obstacles)

        self.processed_once = True
        self.get_logger().info("Processing complete. Shutting down detector.")
        rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleDetector()
    try:
        rclpy.spin(node)
    except rclpy.executors.ExternalShutdownException:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

