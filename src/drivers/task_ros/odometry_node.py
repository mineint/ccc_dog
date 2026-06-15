"""
定位节点 - 订阅 FAST-LIO 里程计 + SC-PGO 修正偏移，输出修正后坐标

订阅：
  - /Odometry (nav_msgs/Odometry) - FAST-LIO 发布的里程计数据
  - /sc_pgo/correction_delta (geometry_msgs/TransformStamped) - SC-PGO 修正偏移

发布：
  - /r1/odometry (std_msgs/String) - 修正后坐标 (JSON, m)
  - /r1/odometry_pose (geometry_msgs/PoseStamped) - 修正后位姿

输出：
  - 终端打印修正后的 x, y (m) 和 yaw (rad)
  - 收到修正偏移时打印偏移量
"""
import json
import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped, TransformStamped
from std_msgs.msg import String


class 定位节点(Node):
    """定位节点 - 读取里程计 + 回环修正，输出修正后的坐标"""

    def __init__(self):
        super().__init__('odometry_node')

        # 雷达外参（毫米波雷达相对于机器人中心的位置，单位：米）
        self.declare_parameter('lidar_x_offset', 0.266)
        self.declare_parameter('lidar_y_offset', 0.0)
        self.declare_parameter('lidar_z_offset', -0.0131)

        self.雷达偏移_x = self.get_parameter('lidar_x_offset').value
        self.雷达偏移_y = self.get_parameter('lidar_y_offset').value
        self.雷达偏移_z = self.get_parameter('lidar_z_offset').value

        self.话题里程计 = '/Odometry'
        self.create_subscription(Odometry, self.话题里程计, self.里程计回调, 10)
        self.create_subscription(TransformStamped, '/sc_pgo/correction_delta',
                                 self.修正回调, 10)

        self.修正偏移_x = 0.0
        self.修正偏移_y = 0.0
        self.修正偏移_yaw = 0.0
        self.有修正 = False
        self.初始位姿 = None

        # 创建发布者
        self.json发布者 = self.create_publisher(String, '/r1/odometry', 10)
        self.pose发布者 = self.create_publisher(PoseStamped, '/r1/odometry_pose', 10)

        # 日志频率控制（每秒1次）
        self.上次日志时间 = 0.0
        self.日志间隔 = 1.0

        self.get_logger().info('定位节点已启动 (支持SC-PGO回环修正)')
        self.get_logger().info(
            f'雷达偏移: x={self.雷达偏移_x*1000:.0f}mm '
            f'y={self.雷达偏移_y*1000:.0f}mm '
            f'z={self.雷达偏移_z*1000:.0f}mm'
        )

    def _雷达到车中心(self, lidar_x, lidar_y, lidar_z, yaw_rad):
        robot_x = lidar_x + math.cos(yaw_rad) * (-self.雷达偏移_x) \
                           - math.sin(yaw_rad) * (-self.雷达偏移_y)
        robot_y = lidar_y + math.sin(yaw_rad) * (-self.雷达偏移_x) \
                           + math.cos(yaw_rad) * (-self.雷达偏移_y)
        robot_z = lidar_z + (-self.雷达偏移_z)
        return robot_x, robot_y, robot_z

    def 修正回调(self, msg: TransformStamped):
        """收到SC-PGO修正偏移量"""
        dx = msg.transform.translation.x
        dy = msg.transform.translation.y
        dz = msg.transform.translation.z

        # 从四元数提取偏航角
        q = msg.transform.rotation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        dyaw = math.atan2(siny_cosp, cosy_cosp)

        self.修正偏移_x = dx
        self.修正偏移_y = dy
        self.修正偏移_yaw = dyaw
        self.有修正 = True

        self.get_logger().info(
            f'← 收到回环修正: dx={dx*1000:.0f} dy={dy*1000:.0f} dyaw={dyaw:.3f}rad'
        )

    def 里程计回调(self, msg: Odometry):
        """里程计回调 - 应用修正后发布到话题"""
        import time

        # 原始位姿
        raw_x = msg.pose.pose.position.x
        raw_y = msg.pose.pose.position.y
        raw_z = msg.pose.pose.position.z

        四元数 = msg.pose.pose.orientation
        raw_yaw = self.四元数转yaw弧度(四元数.w, 四元数.x, 四元数.y, 四元数.z)

        # 应用修正偏移
        if self.有修正:
            x = raw_x + self.修正偏移_x
            y = raw_y + self.修正偏移_y
            yaw = raw_yaw + self.修正偏移_yaw
        else:
            x = raw_x
            y = raw_y
            yaw = raw_yaw

        # 雷达坐标系 → 车中心坐标系
        x, y, z = self._雷达到车中心(x, y, raw_z, yaw)

        # 首次位姿归零（后续输出相对坐标）
        if self.初始位姿 is None:
            self.初始位姿 = (x, y, z, yaw)
            self.get_logger().info(
                f'首次位姿已记录 x={x:.3f}m y={y:.3f}m '
                f'z={z:.3f}m yaw={yaw:.3f}rad'
            )

        rel_x = x - self.初始位姿[0]
        rel_y = y - self.初始位姿[1]
        rel_z = z - self.初始位姿[2]
        rel_yaw = yaw - self.初始位姿[3]

        # 输出单位统一为米和弧度
        x_m = rel_x
        y_m = rel_y
        yaw_rad = rel_yaw

        # 控制日志频率
        当前时间 = time.time()
        if 当前时间 - self.上次日志时间 >= self.日志间隔:
            if self.有修正:
                self.get_logger().info(
                    f'x={x_m:.3f}m y={y_m:.3f}m yaw={yaw_rad:.3f}rad [已修正]'
                )
            else:
                self.get_logger().info(
                    f'x={x_m:.3f}m y={y_m:.3f}m yaw={yaw_rad:.3f}rad'
                )
            self.上次日志时间 = 当前时间

        # 发布JSON格式数据
        json消息 = String()
        json消息.data = json.dumps({
            'x': x_m,
            'y': y_m,
            'yaw': yaw_rad,
            'corrected': self.有修正,
            'timestamp': msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        }, ensure_ascii=False)
        self.json发布者.publish(json消息)

        # 发布PoseStamped消息（修正后）
        pose消息 = PoseStamped()
        pose消息.header = msg.header
        pose消息.header.frame_id = 'map'
        修正后四元数 = self.yaw弧度转四元数(rel_yaw)
        pose消息.pose.position.x = rel_x
        pose消息.pose.position.y = rel_y
        pose消息.pose.position.z = rel_z
        pose消息.pose.orientation.w = 修正后四元数[0]
        pose消息.pose.orientation.x = 修正后四元数[1]
        pose消息.pose.orientation.y = 修正后四元数[2]
        pose消息.pose.orientation.z = 修正后四元数[3]
        self.pose发布者.publish(pose消息)

    @staticmethod
    def 四元数转yaw弧度(w: float, x: float, y: float, z: float) -> float:
        """四元数转 yaw 角（弧度）"""
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        return math.atan2(siny_cosp, cosy_cosp)

    @staticmethod
    def yaw弧度转四元数(yaw: float):
        """yaw 角转四元数 (w, x, y, z)"""
        half = yaw / 2.0
        return (math.cos(half), 0.0, 0.0, math.sin(half))


def main(args=None):
    rclpy.init(args=args)
    节点 = 定位节点()
    try:
        rclpy.spin(节点)
    except KeyboardInterrupt:
        pass
    finally:
        节点.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
