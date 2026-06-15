"""
任务节点 - 状态机控制机器人执行抓取放置任务

状态流程：
  导航测试模式：
    GO_TO_PICK -> GO_TO_NEXT

  抓取模式：
    GO_TO_PICK -> RECOGNIZE -> ADJUST_POSITION -> GRAB -> SHIFT_RIGHT -> GO_TO_PLACE -> PLACE -> GO_TO_NEXT

坐标系:X前 Y左 Z不需要

抓取点序列(8个):
  1. (1.825, 1.275)
  2. (1.825, 0.425)
  3. (1.825, -0.425)
  4. (1.825, -1.275)
  5. (2.675, 1.275)
  6. (2.675, 0.425)
  7. (2.675, -0.425)
  8. (2.375, -1.275)

放置点（根据识别结果）：
  food       -> (5.700, 1.275)
  tool       -> (5.700, 0.425)
  instrument -> (5.700, -0.425)
  medicine   -> (5.700, -1.275)

发布话题：
  /task/command (std_msgs/String) - JSON格式控制命令
  /task/status  (std_msgs/String) - JSON格式状态信息

订阅话题：
  /r1/odometry       (std_msgs/String) - 自身坐标
  /yolo_detections   (std_msgs/String) - 视觉检测结果
"""

import json
import time
import math
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from enum import Enum


class State(Enum):
    """状态机状态"""
    IDLE = 0
    GO_TO_PICK = 1
    RECOGNIZE = 2
    ADJUST_POSITION = 8  # 新增：位姿调整状态
    GRAB = 3
    SHIFT_RIGHT = 4
    GO_TO_PLACE = 5
    PLACE = 6
    DONE = 7


PI = math.pi


PICK_POINTS = {
    1: (1.825, -0.425, 0.0),   #2
    2: (2.925, -0.425, PI),    #6
    3: (2.925, 0.425, PI),     #7
    4: (2.925, -1.275, PI),    #5
    5: (2.925, 1.275, PI),     #8
    6: (2.075, 0.425, PI),     #3
    7: (2.075, 1.275, PI),     #4
    8: (2.075, -1.275, PI),    #1
}

AVOID_POINTS = {
    1: (1.825, 0.0, 0.0),
    2: (2.925, 0.0, PI),
    3: (2.925, 0.850, PI),
    4: (2.925, -0.850, PI),
    5: (2.925, 1.700, PI),
    6: (2.075, 0.850, PI),
    7: (2.075, 1.700, PI),
    8: (2.075, -0.850, PI),
}

OBSERVE_POINTS = {
    1: (4.700, 0.0, 0.0),
    2: (4.700, 0.0, PI),
    3: (4.700, 0.850, PI),
    4: (4.700, -0.850, PI),
    5: (4.700, 1.700, PI),
    6: (4.700, 0.850, PI),
    7: (4.700, 1.700, PI),
    8: (4.700, -0.850, PI),
}

PLACE_POINTS = {
    'food': (5.700, -1.275, PI),
    'tool': (5.700, -0.425, PI),
    'instrument': (5.700, 0.425, PI),
    'medicine': (5.700, 1.275, PI),
}

POSITION_TOLERANCE = 0.05


class TaskNode(Node):

    def __init__(self):
        super().__init__('task_node')

        self.declare_parameter('odom_topic', '/r1/odometry')
        self.declare_parameter('vision_topic', '/yolo_detections')
        self.declare_parameter('finish_topic', '/arrive')
        self.declare_parameter('task_command_topic', '/task_command')
        self.declare_parameter('task_status_topic', '/task_status')
        self.declare_parameter('enable_grab_flow', False)

        odom_topic = self.get_parameter('odom_topic').value
        vision_topic = self.get_parameter('vision_topic').value
        finish_topic = self.get_parameter('finish_topic').value
        task_command_topic = self.get_parameter('task_command_topic').value
        task_status_topic = self.get_parameter('task_status_topic').value
        self.enable_grab_flow = self.get_parameter('enable_grab_flow').value

        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0

        self.target_x = 0.0
        self.target_y = 0.0
        self.target_yaw = 0.0

        self.state = State.IDLE
        self.pick_index = 1
        self.recognized_class = None
        self.recognition_received = False
        self.grab_state = 0  # 0:无抓取 1:抓取中 2:放置中
        self.heading_to_observe = True  # True:前往观察点 False:前往放置点
        self.finish_received = False  # 下位机finish信号
        self.placed_types = set()  # 已放置的类型集合
        self.used_indices = set()  # 已成功抓取的抓取点序号
        self.skipped_indices = set()  # 因类型重复而跳过的抓取点序号
        self.round = 1  # 第几轮: 1=收集4种, 2=补抓剩余

        # ========== 位姿调整参数 ==========
        self.declare_parameter('adjust_pixel_ratio', 0.0005)  # m/像素
        self.declare_parameter('adjust_threshold', 20.0)    # 像素阈值
        self.declare_parameter('max_adjust_time', 10.0)     # 最大调整时间(秒)

        self.adjust_pixel_ratio = self.get_parameter('adjust_pixel_ratio').value
        self.adjust_threshold = self.get_parameter('adjust_threshold').value
        self.max_adjust_time = self.get_parameter('max_adjust_time').value

        # 位姿调整状态变量
        self.adjust_offset_y = 0.0  # 像素偏移Y（向左为正）
        self.adjust_offset_z = 0.0  # 像素偏移Z（向上为正）
        self.adjust_start_time = 0.0  # 调整开始时间

        self.odom_sub = self.create_subscription(
            String, odom_topic, self.odom_callback, 10)
        self.vision_sub = self.create_subscription(
            String, vision_topic, self.vision_callback, 10)
        self.finish_sub = self.create_subscription(
            String, finish_topic, self.finish_callback, 10)

        self.cmd_pub = self.create_publisher(String, task_command_topic, 10)
        self.status_pub = self.create_publisher(String, task_status_topic, 10)

        self.timer = self.create_timer(0.1, self.main_loop)

        # 日志频率控制（每秒1次）
        self.last_log_time = 0.0
        self.log_interval = 1.0

        self.get_logger().info(
            f'任务节点已启动 odom_topic={odom_topic} vision_topic={vision_topic} '
            f'finish_topic={finish_topic} task_command_topic={task_command_topic} '
            f'enable_grab_flow={self.enable_grab_flow}'
        )

    # ========== 步骤函数 ==========

    def step_go_to_pick(self):
        """步骤1:前往抓取点"""
        self.publish_command(self.target_x, self.target_y, self.target_yaw, grab=self.grab_state)
        if self.is_at_target():
            if not self.enable_grab_flow:
                self.get_logger().info('已到达抓取点，当前为导航测试模式，跳过抓取流程并前往下一个点')
                self.pick_index += 1
                self._advance_pick_index()
                return

            self.get_logger().info('已到达抓取点，开始识别')
            self.state = State.RECOGNIZE
            self.recognition_received = False
            self.recognized_class = None

    def step_recognize(self):
        """步骤2-1:识别目标,第1轮跳过已放置过的类型,第2轮全抓"""
        if not self.enable_grab_flow:
            return

        if self.recognition_received and self.recognized_class:
            if self.round == 1 and self.recognized_class in self.placed_types:
                self.get_logger().info(f'{self.recognized_class} 已放置过，前往下一个抓取点')
                self.skipped_indices.add(self.pick_index)
                self.pick_index += 1
                self._advance_pick_index()
            else:
                self.get_logger().info(f'识别完成: {self.recognized_class}')
                self.adjust_start_time = time.time()
                self.state = State.ADJUST_POSITION
        else:
            self.publish_command(self.current_x, self.current_y, self.current_yaw, grab=self.grab_state)

    def step_adjust_position(self):
        """步骤2-2:调整位姿，使方块中心接近图像中心"""
        if not self.enable_grab_flow:
            return

        # 检查完成条件：YZ偏移都在阈值范围内
        if abs(self.adjust_offset_y) < self.adjust_threshold and \
           abs(self.adjust_offset_z) < self.adjust_threshold:
            self.get_logger().info('位姿调整完成，进入抓取')
            self.state = State.GRAB
            return

        # 检查超时
        elapsed_time = time.time() - self.adjust_start_time
        if elapsed_time > self.max_adjust_time:
            self.get_logger().warn(f'调整超时({elapsed_time:.1f}s)，强制进入抓取')
            self.state = State.GRAB
            return

        # 像素偏移转米（使用比例系数）
        delta_y_m = self.adjust_offset_y * self.adjust_pixel_ratio  # 向左为正
        delta_z_m = self.adjust_offset_z * self.adjust_pixel_ratio  # 向前为正

        # 结合yaw角度（弧度），将调整量从机器人坐标系旋转到世界坐标系
        dx_world = delta_z_m * math.cos(self.current_yaw) - delta_y_m * math.sin(self.current_yaw)
        dy_world = delta_z_m * math.sin(self.current_yaw) + delta_y_m * math.cos(self.current_yaw)

        # 计算目标坐标（当前位置 + 调整量）
        target_x = self.current_x + dx_world
        target_y = self.current_y + dy_world

        # 发送调整命令
        self.publish_command(target_x, target_y, self.current_yaw, grab=0)

    def step_grab(self):
        """步骤2-3:抓取方块"""
        if not self.enable_grab_flow:
            return

        if not self.finish_received:
            self.grab_state = 1  # 抓取中
            self.publish_command(
                self.current_x, self.current_y, self.current_yaw,
                grab=self.grab_state)
            self.get_logger().info('执行抓取,等待finish信号...')
        else:
            self.get_logger().info('抓取完成')
            self.finish_received = False  # 重置标志位
            self.state = State.SHIFT_RIGHT

    def step_shift_right(self):
        """步骤2-3:前往避障点"""
        if not self.enable_grab_flow:
            return

        if self.pick_index in AVOID_POINTS:
            x, y, yaw = AVOID_POINTS[self.pick_index]
            self.publish_command(x, y, yaw, grab=self.grab_state)
            dx = self.current_x - x
            dy = self.current_y - y
            if (dx ** 2 + dy ** 2) ** 0.5 < POSITION_TOLERANCE:
                self.get_logger().info('已到达避障点，前往观察点')
                self.heading_to_observe = True
                self.state = State.GO_TO_PLACE
        else:
            self.get_logger().warn(f'未找到第{self.pick_index}个避障点')
            self.state = State.GO_TO_PLACE

    def step_go_to_place(self):
        """步骤3-1:前往观察点，然后前往放置点"""
        if not self.enable_grab_flow:
            return

        if self.heading_to_observe:
            # 前往观察点
            if self.pick_index in OBSERVE_POINTS:
                x, y, yaw = OBSERVE_POINTS[self.pick_index]
                self.publish_command(x, y, yaw, grab=self.grab_state)
                dx = self.current_x - x
                dy = self.current_y - y
                if (dx ** 2 + dy ** 2) ** 0.5 < POSITION_TOLERANCE:
                    self.get_logger().info('已到达观察点，前往放置点')
                    self.heading_to_observe = False
                    self.load_place_point()
            else:
                self.get_logger().warn(f'未找到第{self.pick_index}个观察点')
                self.heading_to_observe = False
                self.load_place_point()
        else:
            # 前往放置点
            self.publish_command(self.target_x, self.target_y, self.target_yaw, grab=self.grab_state)
            if self.is_at_target():
                self.get_logger().info('已到达放置点，执行放置')
                self.state = State.PLACE

    def step_place(self):
        """步骤3-2:放置方块"""
        if not self.enable_grab_flow:
            return

        if not self.finish_received:
            self.grab_state = 2  # 放置中
            self.publish_command(
                self.current_x, self.current_y, self.current_yaw,
                grab=self.grab_state)
            self.get_logger().info('执行放置,等待finish信号...')
        else:
            self.get_logger().info('放置完成')
            self.placed_types.add(self.recognized_class)
            self.used_indices.add(self.pick_index)
            self.finish_received = False
            self.grab_state = 0
            self.heading_to_observe = True
            self.get_logger().info(
                f'已收集: {self.placed_types} ({len(self.placed_types)}/4) [第{self.round}轮]'
            )

            if len(self.placed_types) >= 4 and self.round == 1:
                if self.skipped_indices:
                    self.get_logger().info(
                        f'第1轮完成，开始第2轮补抓剩余点: {sorted(self.skipped_indices)}'
                    )
                    self.round = 2
                    self.pick_index = 1
                    self._advance_pick_index()
                else:
                    self.state = State.DONE
            else:
                self.pick_index += 1
                self._advance_pick_index()

    # ========== 回调函数 ==========

    def finish_callback(self, msg: String):
        """下位机finish信号回调"""
        if not self.enable_grab_flow:
            return

        if msg.data == 'finish':
            self.finish_received = True
            self.get_logger().info('收到下位机finish信号')

    def odom_callback(self, msg: String):
        try:
            data = json.loads(msg.data)
            self.current_x = data['x']
            self.current_y = data['y']
            self.current_yaw = data['yaw']
        except (json.JSONDecodeError, KeyError) as e:
            self.get_logger().warn(f'里程计解析失败: {e}')

    def vision_callback(self, msg: String):
        if not self.enable_grab_flow:
            return

        try:
            data = json.loads(msg.data)
            detections = data.get('detections', [])
            if detections:
                det = detections[0]
                self.recognized_class = det['class_name']
                # 获取像素偏移量
                self.adjust_offset_y = det.get('offset_y', 0.0)
                self.adjust_offset_z = det.get('offset_z', 0.0)
                self.recognition_received = True
        except (json.JSONDecodeError, KeyError) as e:
            self.get_logger().warn(f'视觉数据解析失败: {e}')

    # ========== 工具函数 ==========

    def publish_command(self, target_x, target_y, target_yaw, grab=0):
        if not self.enable_grab_flow:
            grab = 0

        cmd = {
            'current_x': self.current_x,
            'current_y': self.current_y,
            'current_yaw': self.current_yaw,
            'target_x': target_x,
            'target_y': target_y,
            'target_yaw': target_yaw,
            'grab': grab,
        }
        msg = String()
        msg.data = json.dumps(cmd, ensure_ascii=False)
        self.cmd_pub.publish(msg)

    def publish_status(self):
        status = {
            'state': self.state.name,
            'enable_grab_flow': self.enable_grab_flow,
            'round': self.round,
            'pick_index': self.pick_index,
            'current_x': self.current_x,
            'current_y': self.current_y,
            'current_yaw': self.current_yaw,
            'target_x': self.target_x,
            'target_y': self.target_y,
            'target_yaw': self.target_yaw,
            'recognized_class': self.recognized_class,
            'placed_types': list(self.placed_types),
            'used_indices': sorted(self.used_indices),
            'skipped_indices': sorted(self.skipped_indices),
            'adjust_offset_y': self.adjust_offset_y,
            'adjust_offset_z': self.adjust_offset_z,
        }
        msg = String()
        msg.data = json.dumps(status, ensure_ascii=False)
        self.status_pub.publish(msg)

    def _advance_pick_index(self):
        """推进到下一个需要去的抓取点（第2轮跳过已抓取点）"""
        if self.round == 2:
            while self.pick_index in PICK_POINTS and self.pick_index in self.used_indices:
                self.pick_index += 1

        if self.pick_index in PICK_POINTS:
            self.load_pick_point()
            self.recognition_received = False
            self.recognized_class = None
            self.state = State.GO_TO_PICK
        else:
            self.state = State.DONE

    def is_at_target(self):
        dx = self.current_x - self.target_x
        dy = self.current_y - self.target_y
        return (dx ** 2 + dy ** 2) ** 0.5 < POSITION_TOLERANCE

    def load_pick_point(self):
        if self.pick_index in PICK_POINTS:
            x, y, yaw = PICK_POINTS[self.pick_index]
            self.target_x = x
            self.target_y = y
            self.target_yaw = yaw
            self.get_logger().info(f'[第{self.round}轮] 前往第{self.pick_index}个抓取点: ({x:.3f}, {y:.3f})')
        else:
            self.state = State.DONE
            self.get_logger().info('所有抓取点已完成')

    def load_place_point(self):
        if self.recognized_class in PLACE_POINTS:
            x, y, yaw = PLACE_POINTS[self.recognized_class]
        else:
            self.get_logger().warn(f'未知类别: {self.recognized_class}，使用默认放置点')
            x, y, yaw = PLACE_POINTS['food']
        self.target_x = x
        self.target_y = y
        self.target_yaw = yaw

    # ========== 主循环 ==========

    def main_loop(self):
        self.publish_status()

        # 控制日志频率
        current_time = time.time()
        should_log = (current_time - self.last_log_time) >= self.log_interval

        if self.state == State.IDLE:
            self.pick_index = 1
            self.load_pick_point()
            self.state = State.GO_TO_PICK
            self.get_logger().info('任务开始')

        elif self.state == State.GO_TO_PICK:
            if should_log:
                self.get_logger().info(
                    f'[步骤1] 前往第{self.pick_index}个抓取点 目标:({self.target_x:.3f}, {self.target_y:.3f}, {self.target_yaw:.3f}rad)'
                )
                self.last_log_time = current_time
            self.step_go_to_pick()

        elif self.state == State.RECOGNIZE:
            if should_log:
                self.get_logger().info('[步骤2] 识别目标')
                self.last_log_time = current_time
            self.step_recognize()

        elif self.state == State.ADJUST_POSITION:
            if should_log:
                self.get_logger().info(
                    f'[步骤2.5] 调整位姿 Y偏移={self.adjust_offset_y:.1f}px Z偏移={self.adjust_offset_z:.1f}px'
                )
                self.last_log_time = current_time
            self.step_adjust_position()

        elif self.state == State.GRAB:
            if should_log:
                self.get_logger().info('[步骤3] 抓取方块')
                self.last_log_time = current_time
            self.step_grab()

        elif self.state == State.SHIFT_RIGHT:
            if should_log:
                self.get_logger().info(f'[步骤4] 前往避障点')
                self.last_log_time = current_time
            self.step_shift_right()

        elif self.state == State.GO_TO_PLACE:
            if should_log:
                if self.heading_to_observe:
                    self.get_logger().info(f'[步骤5] 前往观察点')
                else:
                    self.get_logger().info(
                        f'[步骤5] 前往放置点 目标:({self.target_x:.3f}, {self.target_y:.3f}, {self.target_yaw:.3f}rad)'
                    )
                self.last_log_time = current_time
            self.step_go_to_place()

        elif self.state == State.PLACE:
            if should_log:
                self.get_logger().info('[步骤6] 放置方块')
                self.last_log_time = current_time
            self.step_place()

        elif self.state == State.DONE:
            if should_log:
                self.get_logger().info(
                    f'[完成] 第{self.round}轮结束 '
                    f'已收集 {len(self.placed_types)}/4 种: {self.placed_types} '
                    f'已用抓取点: {sorted(self.used_indices)}'
                )
                self.last_log_time = current_time
            self.publish_command(self.current_x, self.current_y, self.current_yaw, grab=self.grab_state)


def main(args=None):
    rclpy.init(args=args)
    node = TaskNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
