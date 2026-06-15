"""
步骤节点 - 按顺序执行跑点步骤

订阅：
    - /r1/odometry_corrected (Float32MultiArray) - 纠正后的坐标 [x, y, z, yaw]

发布：
    - /stage/target (Float32MultiArray) - 当前目标点 [x, y, yaw]
    - /stage/status (std_msgs/String) - 当前状态信息
    - /stage/step (std_msgs/Int32) - 当前步骤号(从1开始)
    - /stage/aruco_id (std_msgs/Int32) - 当前应使用的ArUco ID(-1表示禁用)

功能：
    1. 每个步骤定义为一个函数，返回目标点 (x, y, z, yaw)
    2. 按步骤顺序执行，到达当前目标后切换到下一步
    3. 到达判断基于距离和角度阈值
    4. 特定步骤启用ArUco识别纠正(步骤3→ID11,步骤4→ID22,步骤5→ID33,步骤6→ID44,
       步骤7,8→ID55,步骤9,10→ID66,步骤15→ID77,步骤19→ID88,步骤20,21→ID99)

使用方式：
    ros2 run robocon_go障碍赛 stage_node
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, String, Int32
import math


class StageNode(Node):
    """步骤节点 - 管理跑点步骤"""

    def __init__(self):
        super().__init__('stage_node')

        # ==================== 参数声明 ====================
        self.declare_parameter('arrive_threshold', 30.0)  # mm
        self.declare_parameter('yaw_threshold', 5.0)      # 度

        self.arrive_threshold: float = self.get_parameter('arrive_threshold').value  # type: ignore
        self.yaw_threshold: float = self.get_parameter('yaw_threshold').value  # type: ignore

        # ==================== 步骤函数注册 ====================
        self.stages = [
            self.stage_1,
            self.stage_2,
            self.stage_3,
            self.stage_4,
            self.stage_5,
            self.stage_6,
            self.stage_7,
            self.stage_8,
            self.stage_9,
            self.stage_10,
            self.stage_11,
            self.stage_12,
            self.stage_13,
            self.stage_14,
            self.stage_15,
            self.stage_16,
            self.stage_17,
            self.stage_18,
            self.stage_19,
            self.stage_20,
            self.stage_21,
            self.stage_22,
        ]

        # ==================== 状态变量 ====================
        self.current_stage: int = 0
        self.current_x: float = 0.0
        self.current_y: float = 0.0
        self.current_z: float = 0.0
        self.current_yaw: float = 0.0
        self.has_position: bool = False
        self.is_running: bool = True
        
        # ArUco ID映射：步骤号 -> ArUco ID
        self.aruco_id_map = {
            3: 11,
            4: 22,
            5: 33,
            6: 44,
            7: 55,
            8: 55,
            9: 66,
            10: 66,
            15: 77,
            19: 88,
            20: 99,
            21: 99,
        }

        # ==================== 订阅者 ====================
        self.corrected_sub = self.create_subscription(
            Float32MultiArray,
            '/r1/odometry_corrected',
            self.corrected_callback,
            10
        )

        # ==================== 发布者 ====================
        self.target_pub = self.create_publisher(Float32MultiArray, '/stage/target', 10)
        self.status_pub = self.create_publisher(String, '/stage/status', 10)
        self.step_pub = self.create_publisher(Int32, '/stage/step', 10)
        self.aruco_id_pub = self.create_publisher(Int32, '/stage/aruco_id', 10)

        # ==================== 定时器 ====================
        self.timer = self.create_timer(0.1, self.main_loop)

        self.get_logger().info('步骤节点已启动')
        self.get_logger().info(f'共 {len(self.stages)} 个步骤')
        self.get_logger().info(f'到达阈值: 距离={self.arrive_threshold}mm, 角度={self.yaw_threshold}°')
        self.publish_current_target()

    # ==================== 步骤函数定义 ====================
    # 每个函数返回 (x, y, z, yaw)，单位：mm, 度

    def stage_1(self):
        """起点: (0, 0, 0, 0)"""
        self.get_logger().info(f'步骤1: 前往起点 (0, 0, 0, 0)')
        return (0.0, 0.0, 0.0, 0.0)

    def stage_2(self):
        """斜坡下点: (1900, 0, -400, 0)"""
        self.get_logger().info(f'步骤2: 前往斜坡下点 (1900, 0, -400, 0)')
        return (1900.0, 0.0, -400.0, 0.0)

    def stage_3(self):
        """小斜坡点: (3500, 0, -200, 0)"""
        self.get_logger().info(f'步骤3: 前往小斜坡点 (3500, 0, -200, 0)')
        return (3500.0, 0.0, -200.0, 0.0)

    def stage_4(self):
        """木桥B点: (3500, 3900, -200, 90)"""
        self.get_logger().info(f'步骤4: 前往木桥B点 (3500, 3900, -200, 90)')
        return (3500.0, 3900.0, -200.0, 90.0)

    def stage_5(self):
        """大斜坡点: (-3000, 3900, -200, 90)"""
        self.get_logger().info(f'步骤5: 前往大斜坡点 (-3000, 3900, -200, 90)')
        return (-3000.0, 3900.0, -200.0, 90.0)

    def stage_6(self):
        """限高杆前点: (-5000, 3900, -400, 90)"""
        self.get_logger().info(f'步骤6: 前往限高杆前点 (-5000, 3900, -400, 90)')
        return (-5000.0, 3900.0, -400.0, 90.0)

    def stage_7(self):
        """限高杆后点: (-6000, 3900, -400, 90)"""
        self.get_logger().info(f'步骤7: 前往限高杆后点 (-6000, 3900, -400, 90)')
        return (-6000.0, 3900.0, -400.0, 90.0)

    def stage_8(self):
        """沙砾点: (-8300, 3900, -400, 135)"""
        self.get_logger().info(f'步骤8: 前往沙砾点 (-8300, 3900, -400, 135)')
        return (-8300.0, 3900.0, -400.0, 135.0)

    def stage_9(self):
        """碎木坑点: (-8500, 3400, -400, -90)"""
        self.get_logger().info(f'步骤9: 前往碎木坑点 (-8500, 3400, -400, -90)')
        return (-8500.0, 3400.0, -400.0, -90.0)

    def stage_10(self):
        """绕杆点1: (-8500, 1400, -400, -90)"""
        self.get_logger().info(f'步骤10: 前往绕杆点1 (-8500, 1400, -400, -90)')
        return (-8500.0, 1400.0, -400.0, -90.0)

    def stage_11(self):
        """绕杆点2: (-8000, 1000, -400, -45)"""
        self.get_logger().info(f'步骤11: 前往绕杆点2 (-8000, 1000, -400, -45)')
        return (-8000.0, 1000.0, -400.0, -45.0)

    def stage_12(self):
        """绕杆点3: (-8800, 500, -400, -135)"""
        self.get_logger().info(f'步骤12: 前往绕杆点3 (-8800, 500, -400, -135)')
        return (-8800.0, 500.0, -400.0, -135.0)

    def stage_13(self):
        """绕杆点4: (-8800, -300, -400, -90)"""
        self.get_logger().info(f'步骤13: 前往绕杆点4 (-8800, -300, -400, -90)')
        return (-8800.0, -300.0, -400.0, -90.0)

    def stage_14(self):
        """绕杆点5: (-8000, -300, -400, 0)"""
        self.get_logger().info(f'步骤14: 前往绕杆点5 (-8000, -300, -400, 0)')
        return (-8000.0, -300.0, -400.0, 0.0)

    def stage_15(self):
        """绕杆点6: (-7500, 500, -400, 45)"""
        self.get_logger().info(f'步骤15: 前往绕杆点6 (-7500, 500, -400, 45)')
        return (-7500.0, 500.0, -400.0, 45.0)

    def stage_16(self):
        """绕杆点7: (-7000, -300, -400, -45)"""
        self.get_logger().info(f'步骤16: 前往绕杆点7 (-7000, -300, -400, -45)')
        return (-7000.0, -300.0, -400.0, -45.0)

    def stage_17(self):
        """绕杆点8: (-6100, -300, -400, 0)"""
        self.get_logger().info(f'步骤17: 前往绕杆点8 (-6100, -300, -400, 0)')
        return (-6100.0, -300.0, -400.0, 0.0)

    def stage_18(self):
        """绕杆点9: (-6100, 100, -400, 0)"""
        self.get_logger().info(f'步骤18: 前往绕杆点9 (-6100, 100, -400, 0)')
        return (-6100.0, 100.0, -400.0, 0.0)

    def stage_19(self):
        """高墙前点: (-4500, 100, -400, 0)"""
        self.get_logger().info(f'步骤19: 前往高墙前点 (-4500, 100, -400, 0)')
        return (-4500.0, 100.0, -400.0, 0.0)

    def stage_20(self):
        """高墙侧点: (-3500, 1100, -400, 45)"""
        self.get_logger().info(f'步骤20: 前往高墙侧点 (-3500, 1100, -400, 45)')
        return (-3500.0, 1100.0, -400.0, 45.0)

    def stage_21(self):
        """高墙后点: (-2500, 100, -400, -45)"""
        self.get_logger().info(f'步骤21: 前往高墙后点 (-2500, 100, -400, -45)')
        return (-2500.0, 100.0, -400.0, -45.0)

    def stage_22(self):
        """回起点: (0, 0, 0, 0)"""
        self.get_logger().info(f'步骤22: 返回起点 (0, 0, 0, 0)')
        return (0.0, 0.0, 0.0, 0.0)

    # ==================== 核心逻辑 ====================

    def corrected_callback(self, msg: Float32MultiArray):
        """纠正后坐标回调"""
        if len(msg.data) < 4:  # x, y, z, yaw
            return
        self.current_x = msg.data[0] * 1000.0
        self.current_y = msg.data[1] * 1000.0
        self.current_z = msg.data[2] * 1000.0
        self.current_yaw = msg.data[3]
        self.has_position = True

    def main_loop(self):
        """主循环 - 检查是否到达目标点"""
        if not self.is_running or not self.has_position:
            return
        if self.current_stage >= len(self.stages):
            return

        target_x, target_y, target_z, target_yaw = self.stages[self.current_stage]()

        dx = target_x - self.current_x
        dy = target_y - self.current_y
        distance = math.sqrt(dx * dx + dy * dy)
        yaw_error = abs(self.normalize_angle(target_yaw - self.current_yaw))

        if distance < self.arrive_threshold and yaw_error < self.yaw_threshold:
            self.get_logger().info(f'步骤 {self.current_stage + 1} 到达！')
            self.get_logger().info(f'  位置: ({self.current_x:.1f}, {self.current_y:.1f}, {self.current_z:.1f}) mm')
            self.get_logger().info(f'  角度: {self.current_yaw:.1f}°')

            self.current_stage += 1

            if self.current_stage >= len(self.stages):
                self.get_logger().info('所有步骤已完成！')
                self.is_running = False
                self.publish_status('完成')
            else:
                self.publish_current_target()

    def publish_current_target(self):
        """发布当前目标点"""
        if self.current_stage >= len(self.stages):
            return

        target_x, target_y, target_z, target_yaw = self.stages[self.current_stage]()

        target_msg = Float32MultiArray()
        target_msg.data = [target_x / 1000.0, target_y / 1000.0, target_z / 1000.0, target_yaw]
        self.target_pub.publish(target_msg)

        # 发布当前步骤号（从1开始）
        step_msg = Int32()
        step_msg.data = self.current_stage + 1
        self.step_pub.publish(step_msg)
        
        # 发布当前应使用的ArUco ID
        aruco_id_msg = Int32()
        aruco_id_msg.data = self.aruco_id_map.get(self.current_stage + 1, -1)
        self.aruco_id_pub.publish(aruco_id_msg)

        self.publish_status(f'步骤 {self.current_stage + 1}/{len(self.stages)}')
        self.get_logger().info(f'当前步骤 {self.current_stage + 1}: '
                              f'目标 ({target_x:.1f}, {target_y:.1f}, {target_yaw:.1f})')

    def publish_status(self, status_text: str):
        """发布状态信息"""
        status_msg = String()
        status_msg.data = status_text
        self.status_pub.publish(status_msg)

    @staticmethod
    def normalize_angle(angle: float) -> float:
        """角度归一化到 [-180, 180]"""
        while angle > 180:
            angle -= 360
        while angle < -180:
            angle += 360
        return angle


def main(args=None):
    rclpy.init(args=args)
    node = StageNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
