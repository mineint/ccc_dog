"""
MID360 雷达节点

流程:
1. 区域裁剪: 保留前方ROI点云
2. 体素降采样: 减少计算量
3. RANSAC平面拟合: 提取最大平面（方块的一个面）
4. 法向量过滤: 只保留朝向雷达的平面
5. 平面内聚类 + 250x250mm尺寸校验
6. 计算中心坐标并发布

使用方式:
    ros2 run go_topic lidar_node
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray
from sensor_msgs.msg import PointCloud2
import sensor_msgs_py.point_cloud2 as pc2
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
import numpy as np
import time
import os
from datetime import datetime


class CubePlaneDetector:
    """250mm立方体平面检测"""

    ROI_X = (0.0, 3.0)
    ROI_Y = (-1.2, 1.2)
    ROI_Z = (0.0, 0.45)  # 倒置: 上限<地面高度,避免RANSAC优先拟合地面

    VOXEL_SIZE = 0.03
    RANSAC_DIST_THRESH = 0.03
    RANSAC_ITERS = 200
    MIN_POINTS = 15

    CUBE_SIZE = 0.25
    SIZE_TOLERANCE = 0.08
    CLUSTER_EPS = 0.06

    def __init__(self):
        pass

    @staticmethod
    def crop_roi(points: np.ndarray) -> np.ndarray:
        mask = (
            (points[:, 0] >= CubePlaneDetector.ROI_X[0]) & (points[:, 0] <= CubePlaneDetector.ROI_X[1]) &
            (points[:, 1] >= CubePlaneDetector.ROI_Y[0]) & (points[:, 1] <= CubePlaneDetector.ROI_Y[1]) &
            (points[:, 2] >= CubePlaneDetector.ROI_Z[0]) & (points[:, 2] <= CubePlaneDetector.ROI_Z[1])
        )
        return points[mask]

    @staticmethod
    def voxel_downsample(points: np.ndarray, size: float) -> np.ndarray:
        if len(points) == 0:
            return points
        indices = np.floor(points / size).astype(np.int32)
        voxel_map = {}
        for i, idx in enumerate(map(tuple, indices)):
            voxel_map.setdefault(idx, []).append(points[i])
        centroids = np.array([np.mean(pts, axis=0) for pts in voxel_map.values()])
        return centroids[~np.isnan(centroids).any(axis=1)]

    def ransac_fit_plane(self, points: np.ndarray):
        n = len(points)
        if n < 10:
            return points[:0].copy(), None, None

        best_inliers = np.array([], dtype=int)
        best_normal = None
        best_center = None

        for _ in range(self.RANSAC_ITERS):
            idx = np.random.choice(n, 3, replace=False)
            p = points[idx]
            v1 = p[1] - p[0]
            v2 = p[2] - p[0]
            normal = np.cross(v1, v2)
            nlen = np.linalg.norm(normal)
            if nlen < 1e-9:
                continue
            normal = normal / nlen
            dists = np.abs(np.dot(points - p[0], normal))
            inliers = np.where(dists < self.RANSAC_DIST_THRESH)[0]
            if len(inliers) > len(best_inliers):
                best_inliers = inliers
                best_normal = normal
                best_center = p[0]

        if len(best_inliers) < self.MIN_POINTS:
            return points[:0].copy(), None, None

        inlier_pts = points[best_inliers]
        refined_normal, refined_center = self.refine_plane(inlier_pts)
        return inlier_pts, refined_normal, refined_center

    @staticmethod
    def refine_plane(inliers: np.ndarray):
        mean = np.mean(inliers, axis=0)
        centered = inliers - mean
        cov = np.cov(centered.T)
        eigvals, eigvecs = np.linalg.eigh(cov)
        normal = eigvecs[:, 0]
        return normal, mean

    @staticmethod
    def filter_facing_plane(inliers: np.ndarray, normal: np.ndarray, center: np.ndarray) -> np.ndarray:
        if normal is None or len(inliers) == 0:
            return inliers[:0].copy()
        to_sensor = -center / (np.linalg.norm(center) + 1e-9)
        if np.dot(normal, to_sensor) < 0:
            normal = -normal
        if normal[0] > -0.2:
            return inliers[:0].copy()
        return inliers

    @staticmethod
    def euclidean_cluster(points_2d: np.ndarray, eps: float) -> list:
        if len(points_2d) == 0:
            return []
        n = len(points_2d)
        visited = np.zeros(n, dtype=bool)
        clusters = []

        for i in range(n):
            if visited[i]:
                continue
            cluster = []
            stack = [i]
            visited[i] = True
            while stack:
                idx = stack.pop()
                cluster.append(idx)
                diff = points_2d - points_2d[idx]
                dists = np.sqrt(np.sum(diff ** 2, axis=1))
                neighbors = np.where((dists < eps) & (~visited))[0]
                for nb in neighbors:
                    visited[nb] = True
                    stack.append(nb)
            if len(cluster) >= 5:
                clusters.append(cluster)

        return clusters

    def detect(self, points: np.ndarray):
        if len(points) < self.MIN_POINTS:
            return None, None

        pts = self.crop_roi(points)
        if len(pts) < self.MIN_POINTS:
            return None, None

        pts = self.voxel_downsample(pts, self.VOXEL_SIZE)
        if len(pts) < self.MIN_POINTS:
            return None, None

        inliers, normal, center = self.ransac_fit_plane(pts)
        if normal is None or len(inliers) < self.MIN_POINTS:
            return None, None

        if normal is None or center is None:
            return None, None
        inliers = self.filter_facing_plane(inliers, normal, center)
        if len(inliers) < self.MIN_POINTS:
            return None, None

        z_axis = np.array([0.0, 0.0, 1.0])
        u = np.cross(normal, z_axis)
        unorm = np.linalg.norm(u)
        if unorm < 1e-6:
            return None, None
        u = u / unorm
        v = np.cross(normal, u)

        projected = inliers - center
        u_coords = projected @ u
        v_coords = projected @ v
        local_2d = np.column_stack([u_coords, v_coords])

        clusters = self.euclidean_cluster(local_2d, self.CLUSTER_EPS)
        best_center_3d = None
        best_cloud = None
        best_score = float('inf')

        for cluster_idx in clusters:
            cluster_2d = local_2d[cluster_idx]
            min_uv = cluster_2d.min(axis=0)
            max_uv = cluster_2d.max(axis=0)
            w = max_uv[0] - min_uv[0]
            h = max_uv[1] - min_uv[1]
            size_w = min(w, h)
            size_h = max(w, h)

            tol = self.SIZE_TOLERANCE
            target = self.CUBE_SIZE
            if not (target - tol <= size_w <= target + tol and
                    size_h <= target + tol * 2):
                continue

            ratio = size_h / (size_w + 1e-9)
            if ratio > 2.0:
                continue

            score = abs(w - target) + abs(h - target)
            if score < best_score:
                best_score = score
                cu = (min_uv[0] + max_uv[0]) / 2.0
                cv_val = (min_uv[1] + max_uv[1]) / 2.0
                best_center_3d = center + cu * u + cv_val * v
                best_cloud = inliers[cluster_idx]

        return best_center_3d, best_cloud


class LidarNode(Node):
    def __init__(self):
        super().__init__('lidar_node')

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            depth=5,
        )
        self.sub = self.create_subscription(
            PointCloud2, '/livox/lidar', self.cloud_callback, qos
        )
        self.center_pub = self.create_publisher(Float32MultiArray, '/kfs_center', 10)

        self.detector = CubePlaneDetector()
        self.frame_count = 0
        self.last_pub_time = time.time()
        self.pub_interval = 0.2
        self.last_save_time = 0.0
        self.save_dir = os.path.expanduser("~/kfs_pcd")
        os.makedirs(self.save_dir, exist_ok=True)

        self.get_logger().info("雷达节点已启动 - 250mm方块平面检测模式")

    def cloud_callback(self, msg: PointCloud2):
        self.frame_count += 1

        points = self.pointcloud2_to_numpy(msg)
        if points is None:
            return

        if self.frame_count % 20 == 0:
            self.get_logger().info(f"收到点云: {len(points)} 点")

        now = time.time()
        if now - self.last_pub_time < self.pub_interval:
            return

        center, cloud = self.detector.detect(points)
        if center is not None and cloud is not None:
            self.get_logger().info(
                f"方块中心: ({center[0]*1000:.0f}, {center[1]*1000:.0f}, {center[2]*1000:.0f}) mm"
            )
            msg_out = Float32MultiArray()
            msg_out.data = [float(center[0]), float(center[1]), float(center[2])]
            self.center_pub.publish(msg_out)
            self._save_pcd(cloud, center)
        else:
            self.get_logger().info("未检测到方块")
        self.last_pub_time = now

    def _save_pcd(self, points: np.ndarray, center: np.ndarray):
        now = time.time()
        if now - self.last_save_time < 2.0:
            return
        self.last_save_time = now
        ts = datetime.now().strftime("%H%M%S")
        cx = int(center[0] * 1000)
        cy = int(center[1] * 1000)
        cz = int(center[2] * 1000)
        path = os.path.join(self.save_dir, f"cube_{ts}_{cx}_{cy}_{cz}.pcd")
        n = len(points)
        with open(path, "w") as f:
            f.write(f"# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA ascii\n")
            for i in range(n):
                f.write(f"{points[i,0]:.4f} {points[i,1]:.4f} {points[i,2]:.4f}\n")
        self.get_logger().info(f"点云已保存: {path}")

    def pointcloud2_to_numpy(self, msg: PointCloud2) -> np.ndarray | None:
        try:
            points = []
            for p in pc2.read_points(msg, field_names=["x", "y", "z"], skip_nans=True):
                points.append([float(p[0]), float(p[1]), float(p[2])])
            if not points:
                return None
            return np.array(points, dtype=np.float64)
        except Exception as e:
            self.get_logger().error(f"点云转换失败: {e}")
            return None


def main(args=None):
    rclpy.init(args=args)
    node = LidarNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
