"""
定位节点 - 订阅 FAST-LIO 里程计，输出自身坐标到终端

订阅：
  - /Odometry (nav_msgs/Odometry) - FAST-LIO 发布的里程计数据

发布：
  - /r1/odometry (std_msgs/String) - 里程计数据JSON格式
  - /r1/odometry_pose (geometry_msgs/PoseStamped) - 里程计位姿

输出：
  - 终端打印 x, y, z (米) 和 yaw (度数)
"""
import json
import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String


class 定位节点(Node):
    """定位节点 - 读取里程计并输出坐标"""

    def __init__(self):
        super().__init__('odometry_node')

        self.话题里程计 = '/Odometry'
        self.create_subscription(Odometry, self.话题里程计, self.里程计回调, 10)

        # 创建发布者
        self.json发布者 = self.create_publisher(String, '/r1/odometry', 10)
        self.pose发布者 = self.create_publisher(PoseStamped, '/r1/odometry_pose', 10)

        self.get_logger().info('定位节点已启动，等待里程计数据...')

    def 里程计回调(self, msg: Odometry):
        """里程计回调 - 发布到话题"""
        x = msg.pose.pose.position.x * 1000.0
        y = msg.pose.pose.position.y * 1000.0

        四元数 = msg.pose.pose.orientation
        yaw = self.四元数转yaw度数(四元数.w, 四元数.x, 四元数.y, 四元数.z)

       # self.get_logger().info(f'x={x:.1f}mm y={y:.1f}mm yaw={yaw:.2f}°')

        # 发布JSON格式数据
        json消息 = String()
        json消息.data = json.dumps({
            'x': x,
            'y': y,
            'yaw': yaw,
            'timestamp': msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        }, ensure_ascii=False)
        self.json发布者.publish(json消息)

        # 发布PoseStamped消息
        pose消息 = PoseStamped()
        pose消息.header = msg.header
        pose消息.pose = msg.pose.pose
        self.pose发布者.publish(pose消息)

    @staticmethod
    def 四元数转yaw度数(w: float, x: float, y: float, z: float) -> float:
        """四元数转 yaw 角（度数）"""
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        return math.degrees(yaw)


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
