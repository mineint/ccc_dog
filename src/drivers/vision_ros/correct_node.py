"""
里程计纠正节点

订阅：
  - /aruco_detections  (Float32MultiArray)  ArUco相对坐标 [ts, id1, x, y, yaw, ...]
  - /r1/odometry_pose  (PoseStamped)            里程计位姿
  - /stage/step        (Int32)                  当前步骤号

发布：
  - /r1/odometry_corrected (Float32MultiArray)  纠正后里程计 [x, y, yaw] (米, 度)

逻辑：
   只要检测到 ArUco:由相对测量 + 已知世界坐标 → 算出自身真实位置 → 累积漂移补偿
   未检测到时：直接透传里程计 + 保持已有漂移补偿
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float32MultiArray, Int32
import math


class CorrectNode(Node):
    def __init__(self):
        super().__init__('correct_node')

        # ArUco 世界坐标 (mm, 度), 格式: {id: (x, y, z, yaw)}
        # 用户在此指定
        self.aruco_world = {
            11: (4000.0, -425.0, -125.0, 0.0),
            22: (3925.0, 4400.0, -125.0, 90.0),
            33: (-3500.0, 4475.0, -125.0, 180.0),
            44: (-5500.0, 4475.0, -125.0, 180.0),
            55: (-9000.0, 4325.0, -125.0, 180.0),
            66: (-8575.0, 1000.0, -125.0, 90.0),
            77: (-6500.0, 175.0, -125.0, 0.0),
            88: (-3500, -475, -125, 0.0),
            99: (-1400, -575, -125, 0.0)
        }

        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_z = 0.0
        self.odom_yaw = 0.0

        self.drift_x = 0.0
        self.drift_y = 0.0
        self.drift_z = 0.0
        self.is_corrected = False
        self.current_aruco_id = -1  # -1表示不使用任何ArUco纠正

        self.aruco_sub = self.create_subscription(Float32MultiArray, '/aruco_detections', self.aruco_callback, 10)
        self.odom_sub = self.create_subscription(PoseStamped, '/r1/odometry_pose', self.odom_callback, 10)
        self.step_sub = self.create_subscription(Int32, '/stage/step', self.step_callback, 10)
        self.aruco_id_sub = self.create_subscription(Int32, '/stage/aruco_id', self.aruco_id_callback, 10)

        self.corrected_pub = self.create_publisher(Float32MultiArray, '/r1/odometry_corrected', 10)

        for aid, (wx, wy, wz, wyaw) in self.aruco_world.items():
            self.get_logger().info(f"ArUco {aid}: world=({wx:.0f}, {wy:.0f}, {wz:.0f})mm yaw={wyaw:.0f}°")

    def step_callback(self, msg):
        self.current_step = msg.data

    def aruco_id_callback(self, msg):
        """接收当前应使用的ArUco ID"""
        self.current_aruco_id = msg.data
        if self.current_aruco_id == -1:
            self.get_logger().info('ArUco纠正已禁用')
        else:
            self.get_logger().info(f'当前使用ArUco ID: {self.current_aruco_id}')

    def aruco_callback(self, msg):
        data = msg.data
        if len(data) < 6:  # timestamp + id + x + y + z + yaw
            return

        marker_id = int(data[1])
        if marker_id not in self.aruco_world:
            return
        
        # 检查是否应该使用此ID进行纠正
        if self.current_aruco_id == -1 or marker_id != self.current_aruco_id:
            return

        # 相对测量: marker 在相机坐标系下的位置 (米)
        rel_x = data[2]  # 前
        rel_y = data[3]  # 左
        rel_z = data[4]  # 上

        # 已知世界坐标 (mm → 米)
        world_x, world_y, world_z, world_yaw = self.aruco_world[marker_id]
        wx, wy, wz = world_x / 1000.0, world_y / 1000.0, world_z / 1000.0

        yaw_rad = math.radians(self.odom_yaw)

        # 相机世界坐标 = 标记世界坐标 - R(yaw) * 相对测量
        cam_x = wx - (rel_x * math.cos(yaw_rad) - rel_y * math.sin(yaw_rad))
        cam_y = wy - (rel_x * math.sin(yaw_rad) + rel_y * math.cos(yaw_rad))
        cam_z = wz - rel_z  # 假设Z方向没有旋转

        # 漂移 = 真实位置 - 里程计位置
        new_drift_x = cam_x - self.odom_x
        new_drift_y = cam_y - self.odom_y
        new_drift_z = cam_z - self.odom_z

        if not self.is_corrected:
            self.drift_x = new_drift_x
            self.drift_y = new_drift_y
            self.drift_z = new_drift_z
            self.is_corrected = True
            self.get_logger().info(
                f"首次纠正 ID:{marker_id} "
                f"漂移=({self.drift_x*1000:.0f}, {self.drift_y*1000:.0f}, {self.drift_z*1000:.0f})mm")
        else:
            alpha = 0.3
            self.drift_x = (1 - alpha) * self.drift_x + alpha * new_drift_x
            self.drift_y = (1 - alpha) * self.drift_y + alpha * new_drift_y
            self.drift_z = (1 - alpha) * self.drift_z + alpha * new_drift_z

    def odom_callback(self, msg):
        self.odom_x = msg.pose.position.x
        self.odom_y = msg.pose.position.y
        self.odom_z = msg.pose.position.z
        self.odom_yaw = self.quat_to_yaw(msg.pose.orientation)

        corrected = Float32MultiArray()
        if self.is_corrected:
            corrected.data = [
                self.odom_x + self.drift_x,
                self.odom_y + self.drift_y,
                self.odom_z + self.drift_z,
                self.odom_yaw,
            ]
        else:
            corrected.data = [self.odom_x, self.odom_y, self.odom_z, self.odom_yaw]

        self.corrected_pub.publish(corrected)
        self.get_logger().info(
            f"纠正后 X:{corrected.data[0]*1000:.1f}mm Y:{corrected.data[1]*1000:.1f}mm Z:{corrected.data[2]*1000:.1f}mm Yaw:{corrected.data[3]:.2f}°")

    @staticmethod
    def quat_to_yaw(q):
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.degrees(math.atan2(siny, cosy))


def main(args=None):
    rclpy.init(args=args)
    node = CorrectNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
