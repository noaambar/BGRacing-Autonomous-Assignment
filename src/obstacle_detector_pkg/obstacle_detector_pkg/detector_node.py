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

        self.ground_publisher = self.create_publisher(
            PointCloud2, "/ground_pointcloud", 10
        )
        self.obstacle_publisher = self.create_publisher(
            PointCloud2, "/obstacle_pointcloud", 10
        )

        os.makedirs(os.path.dirname(RESULT_FILE_PATH), exist_ok=True)

        self.debug_timer = self.create_timer(2.0, self.debug_status)

        self.file_timer = self.create_timer(1.0, self.check_and_process_file)

        self.get_logger().info("Obstacle Detector Node initialized.")

    def debug_status(self):
        publishers = self.count_publishers("/raw_pointcloud")
        self.get_logger().info(
            f"[DEBUG] Publishers on /raw_pointcloud: {publishers}, processed_once={self.processed_once}"
        )

    def numpy_to_pc2(self, points_xyz: np.ndarray, frame_id: str) -> PointCloud2:
        """
        ממיר Nx3 numpy array להודעת PointCloud2 (x,y,z כ־float32).
        אם המערך ריק → תחזיר הודעה ריקה עם width=0.
        """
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

        points_xyz = np.asarray(points_xyz, dtype=np.float32)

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
        msg.data = points_xyz.tobytes()

        return msg

    def process_pointcloud(self, points_xyz: np.ndarray):
        """
        מקבל Nx3 array, מבצע RANSAC לזיהוי מישור (ground),
        מחזיר שני מערכים: ground_points, obstacle_points.
        """
        if points_xyz is None or len(points_xyz) == 0:
            self.get_logger().warn("process_pointcloud called with empty cloud.")
            return np.empty((0, 3)), np.empty((0, 3))

        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(points_xyz)

        distance_threshold = 0.05
        ransac_n = 3
        num_iterations = 1000

        plane_model, inliers = pcd.segment_plane(
            distance_threshold=distance_threshold,
            ransac_n=ransac_n,
            num_iterations=num_iterations,
        )

        inlier_cloud = pcd.select_by_index(inliers)           
        outlier_cloud = pcd.select_by_index(inliers, invert=True)  

        inlier_pts = np.asarray(inlier_cloud.points)
        outlier_pts = np.asarray(outlier_cloud.points)

        self.get_logger().info(
            f"RANSAC found: {len(inlier_pts)} ground pts, {len(outlier_pts)} obstacle pts"
        )

        return inlier_pts, outlier_pts

    def visualize_and_save(self, ground_points, obstacle_points):
        """
        Ultra-clean LiDAR neon rendering:
        - רקע שחור אמיתי
        - בלי פאנלים אפורים בכלל
        - נקודות ניאון עם glow
        - downsampling חכם
        """

        import matplotlib.pyplot as plt
        from mpl_toolkits.mplot3d import Axes3D

        if ((ground_points is None or len(ground_points) == 0) and
            (obstacle_points is None or len(obstacle_points) == 0)):
            self.get_logger().warn("No ground or obstacle points to visualize.")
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

        panels = [ax.w_xaxis, ax.w_yaxis, ax.w_zaxis]
        for p in panels:
            p.set_pane_color((0, 0, 0, 0))     
            p.gridlines.set_color((1, 1, 1, 0.15))

        ax.tick_params(colors="white", labelsize=8)
        ax.xaxis.label.set_color("white")
        ax.yaxis.label.set_color("white")
        ax.zaxis.label.set_color("white")
        ax.grid(False)

        def glow(points, color, size, label=None):
            if points is None:
                return
            ax.scatter(points[:,0], points[:,1], points[:,2],
                       s=size*6, c=color, alpha=0.05, edgecolors="none")
            ax.scatter(points[:,0], points[:,1], points[:,2],
                       s=size*3, c=color, alpha=0.22, edgecolors="none")
            ax.scatter(points[:,0], points[:,1], points[:,2],
                       s=size, c=color, alpha=1.0, edgecolors="none", label=label)

        glow(gnd, "#00ff99", 10, "Ground")

        glow(obs, "#ff4b9b", 13, "Obstacles")
        if obs is not None:
            ax.scatter(obs[:,0], obs[:,1], obs[:,2],
                       s=10, facecolors="none", edgecolors="white", linewidths=0.25, alpha=0.6)

        allpts = []
        if gnd is not None: allpts.append(gnd)
        if obs is not None: allpts.append(obs)
        allpts = np.vstack(allpts)

        if len(allpts) > 0:
            mins = np.nanmin(allpts, axis=0)
            maxs = np.nanmax(allpts, axis=0)
            ctr  = (mins + maxs) / 2
            rng  = (maxs - mins).max() * 0.6

            ax.set_xlim(ctr[0] - rng, ctr[0] + rng)
            ax.set_ylim(ctr[1] - rng, ctr[1] + rng)
            ax.set_zlim(ctr[2] - rng, ctr[2] + rng)

            try:
                ax.set_box_aspect((1,1,1))
            except:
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

        self.get_logger().info(
            f"SUCCESS: Ultra-dark neon LiDAR visualization saved → {RESULT_FILE_PATH}"
        )

    def check_and_process_file(self):
        """בודק אם קיים קובץ ה-NPY המשותף, וכשיש – מעבד פעם אחת."""
        if self.processed_once:
            return

        if not os.path.exists(SHARED_NPY_PATH):
            self.get_logger().info(
                f"Waiting for shared file: {SHARED_NPY_PATH}"
            )
            return

        try:
            self.get_logger().info(
                f"Found shared file, loading: {SHARED_NPY_PATH}"
            )
            points_xyz = np.load(SHARED_NPY_PATH)
            self.get_logger().info(
                f"Loaded shared numpy cloud with shape {points_xyz.shape}"
            )
        except Exception as e:
            self.get_logger().error(f"Failed to load NPY: {e}")
            return

        ground, obstacles = self.process_pointcloud(points_xyz)

        self.ground_publisher.publish(self.numpy_to_pc2(ground, "lidar_frame"))
        self.obstacle_publisher.publish(self.numpy_to_pc2(obstacles, "lidar_frame"))

        self.visualize_and_save(ground, obstacles)

        self.get_logger().info("Processing complete from shared file.")
        self.processed_once = True
        self.get_logger().info("Shutting down node automatically.")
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



if __name__ == "__main__":
    main()
