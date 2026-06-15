"""
视觉检测节点

功能：
1. 从摄像头读取图像(相机编号2)
2. 使用YOLO模型进行目标检测
# 3. 颜色方块检测（绿、灰、蓝、红）
3. 在窗口中显示检测结果
4. 发布检测结果到ROS话题

使用方式：
    ros2 run go_topic vision_basic_node
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import cv2
import numpy as np
import time
import os
import threading
from ultralytics import YOLO


# # ========== 颜色检测配置（已注释）==========
# # 定义颜色 (RGB)
# COLORS_RGB = {
#     'blue': (0, 30, 136),
#     'green': (1, 132, 39),
#     'red': (37, 5, 30),
#     'gray': (0, 101, 135),
# }
#
# # 显示用的颜色 (BGR)
# COLORS_BGR = {
#     'blue': (136, 30, 0),
#     'green': (39, 132, 1),
#     'red': (30, 5, 37),
#     'gray': (135, 101, 0),
# }
#
# # 名称映射
# COLOR_NAMES = {
#     'green': 'Green',
#     'gray': 'Gray',
#     'blue': 'Blue',
#     'red': 'Red',
# }
#
# # 每种颜色的HSV范围参数 (h_range, s_range, v_range)
# COLOR_RANGE_PARAMS = {
#     'blue': (10, 50, 50),
#     'green': (15, 60, 60),
#     'red': (15, 70, 70),
#     'gray': (10, 40, 40),
# }
#
# # 测距参数
# REAL_SIZE_MM = 77.0  # 方块实际尺寸(mm)
# FOCAL_LENGTH = 1182.0  # 焦距(像素)
#
#
# def rgb_to_hsv(rgb):
#     """RGB转HSV (OpenCV格式: H:0-180, S:0-255, V:0-255)"""
#     r, g, b = rgb[0] / 255.0, rgb[1] / 255.0, rgb[2] / 255.0
#     cmax = max(r, g, b)
#     cmin = min(r, g, b)
#     diff = cmax - cmin
#
#     if cmax == cmin:
#         h = 0
#     elif cmax == r:
#         h = (60 * ((g - b) / diff) + 360) % 360
#     elif cmax == g:
#         h = (60 * ((b - r) / diff) + 120) % 360
#     else:
#         h = (60 * ((r - g) / diff) + 240) % 360
#
#     if cmax == 0:
#         s = 0
#     else:
#         s = (diff / cmax) * 255
#
#     v = cmax * 255
#
#     return int(h / 2), int(s), int(v)
#
#
# def get_hsv_range(hsv_val, h_range=15, s_range=60, v_range=60):
#     """根据HSV值生成上下限范围"""
#     h, s, v = hsv_val
#     lower = np.array([
#         max(0, h - h_range),
#         max(0, s - s_range),
#         max(0, v - v_range)
#     ])
#     upper = np.array([
#         min(180, h + h_range),
#         min(255, s + s_range),
#         min(255, v + v_range)
#     ])
#     return lower, upper
#
#
# # 计算每种颜色的HSV阈值
# COLOR_THRESHOLDS = {}
# for name, rgb in COLORS_RGB.items():
#     hsv_val = rgb_to_hsv(rgb)
#     h_range, s_range, v_range = COLOR_RANGE_PARAMS.get(name, (15, 60, 60))
#     lower, upper = get_hsv_range(hsv_val, h_range, s_range, v_range)
#     COLOR_THRESHOLDS[name] = (lower, upper, hsv_val)


class VisionNodeBasic(Node):
    """YOLO视觉检测节点（基础版）"""

    def __init__(self):
        super().__init__('vision_basic_node')

        # 基础参数
        self.declare_parameter('camera_id', 0)
        self.declare_parameter('model_path', '/home/c/best.go.pt')
        self.declare_parameter('confidence', 0.8)
        self.declare_parameter('img_size', 640)
        self.declare_parameter('display_window', True)

        # 获取参数
        self.camera_id = self.get_parameter('camera_id').value
        self.model_path = self.get_parameter('model_path').value
        self.confidence = self.get_parameter('confidence').value
        self.img_size = self.get_parameter('img_size').value
        self.display_window = self.get_parameter('display_window').value

        # 相机外参（相对于机器人中心，单位：米/弧度）
        self.declare_parameter('camera_x', 0.0)
        self.declare_parameter('camera_y', 0.0)
        self.declare_parameter('camera_z', 0.0)
        self.declare_parameter('camera_roll', 0.0)
        self.declare_parameter('camera_pitch', 0.0)
        self.declare_parameter('camera_yaw', 0.0)

        self.camera_x = self.get_parameter('camera_x').value
        self.camera_y = self.get_parameter('camera_y').value
        self.camera_z = self.get_parameter('camera_z').value
        self.camera_roll = self.get_parameter('camera_roll').value
        self.camera_pitch = self.get_parameter('camera_pitch').value
        self.camera_yaw = self.get_parameter('camera_yaw').value

        # self._compute_extrinsic_transform()

        # 相机状态
        self.cap = None
        self.camera_connected = False
        self.running = True

        # 帧缓冲区（线程安全）
        self.latest_frame = None
        self.frame_lock = threading.Lock()

        # 检测结果（线程安全）
        self.detections = []
        self.detections_lock = threading.Lock()

        # 显示窗口
        self._has_display = os.environ.get('DISPLAY', '') != ''
        if self._has_display and self.display_window:
            self.window_name = "YOLO Detection Basic"
            cv2.namedWindow(self.window_name, cv2.WINDOW_NORMAL)
            cv2.resizeWindow(self.window_name, 640, 480)

        # FPS统计
        self.frame_count = 0
        self.fps_time = time.time()
        self.fps = 0

        # 加载YOLO模型
        self.get_logger().info(f"正在加载YOLO模型: {self.model_path}")
        try:
            self.model = YOLO(self.model_path)
            self.get_logger().info(f"YOLO模型加载成功,类别: {self.model.names}")
        except Exception as e:
            self.get_logger().error(f"YOLO模型加载失败: {e}")
            return

        # 初始化相机
        self.init_camera()

        # ROS2发布器
        self.result_pub = self.create_publisher(String, '/yolo_detections_basic', 10)

        # 日志输出频率控制（0.5s一次）
        self.last_log_time = 0.0
        self.log_interval = 0.5

        # 启动相机读取线程
        self.camera_thread = threading.Thread(target=self._camera_loop, daemon=True)
        self.camera_thread.start()

        # 主循环定时器
        self.timer = self.create_timer(1.0 / 60.0, self._main_loop)

        self.get_logger().info("YOLO视觉检测节点(基础版)已启动")
        self.get_logger().info(f"相机ID: {self.camera_id}, 置信度: {self.confidence}")

    def init_camera(self):
        """初始化USB相机"""
        try:
            self.cap = cv2.VideoCapture(self.camera_id)
            if not self.cap.isOpened():
                self.get_logger().error(f"无法打开相机 {self.camera_id}")
                return False

            # 设置相机参数
            fourcc = cv2.VideoWriter_fourcc(*'MJPG')
            self.cap.set(cv2.CAP_PROP_FOURCC, fourcc)
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
            self.cap.set(cv2.CAP_PROP_FPS, 30)
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

            # 丢弃前几帧（相机预热）
            for _ in range(5):
                self.cap.read()

            # 测试读取
            ret, test_frame = self.cap.read()
            if not ret or test_frame is None:
                self.get_logger().error("无法读取图像")
                return False

            self.camera_connected = True
            self.get_logger().info(f"相机 {self.camera_id} 初始化成功")
            return True
        except Exception as e:
            self.get_logger().error(f"相机初始化失败: {e}")
            return False

    def _camera_loop(self):
        """相机读取线程 - 持续读取最新帧"""
        while self.running and self.camera_connected:
            try:
                if self.cap.grab():
                    ret, frame = self.cap.retrieve()
                    if ret and frame is not None:
                        with self.frame_lock:
                            self.latest_frame = frame
                        self.frame_count += 1
                else:
                    time.sleep(0.001)
            except Exception as e:
                self.get_logger().error(f"相机读取错误: {e}")
                time.sleep(0.01)

    def detect_yolo(self, frame):
        """使用YOLO进行目标检测

        返回:
            detections: 检测结果列表，每个元素包含:
                - class_id: 类别ID
                - class_name: 类别名称
                - confidence: 置信度
                - bbox: 边界框 (x1, y1, x2, y2)
                - center: 中心点 (cx, cy)
        """
        results = self.model(frame, imgsz=self.img_size, conf=self.confidence, verbose=False)

        detections = []
        if results[0].boxes is not None:
            boxes = results[0].boxes.data.cpu().numpy()

            for det in boxes:
                x1, y1, x2, y2, conf, cls_id = det[:6]
                x1, y1, x2, y2 = int(x1), int(y1), int(x2), int(y2)
                conf = float(conf)
                cls_id = int(cls_id)

                cx = (x1 + x2) / 2.0
                cy = (y1 + y2) / 2.0

                class_name = self.model.names[cls_id]

                detections.append({
                    'class_id': cls_id,
                    'class_name': class_name,
                    'confidence': conf,
                    'bbox': (x1, y1, x2, y2),
                    'center': (cx, cy),
                })

        return detections

    # def detect_color(self, frame):
    #     """检测图像中的纯色方块
    #
    #     返回:
    #         detections: 检测结果列表，每个元素包含:
    #             - type: 'color'
    #             - class_name: 颜色名称
    #             - bbox: 边界框 (x1, y1, x2, y2)
    #             - center: 中心点 (cx, cy)
    #             - pixel_size: 像素尺寸
    #             - distance_m: 距离(米)
    #             - color_bgr: 显示颜色
    #     """
    #     hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    #     detections = []
    #
    #     kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (7, 7))
    #
    #     for name, (lower, upper, hsv_val) in COLOR_THRESHOLDS.items():
    #         mask = cv2.inRange(hsv, lower, upper)
    #         mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    #         mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    #
    #         contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    #
    #         for cnt in contours:
    #             area = cv2.contourArea(cnt)
    #             if area < 500:
    #                 continue
    #
    #             peri = cv2.arcLength(cnt, True)
    #             approx = cv2.approxPolyDP(cnt, 0.04 * peri, True)
    #
    #             if len(approx) >= 4 and len(approx) <= 6:
    #                 x, y, w, h = cv2.boundingRect(approx)
    #                 aspect_ratio = w / float(h)
    #
    #                 if 0.5 < aspect_ratio < 2.0:
    #                     cx = x + w // 2
    #                     cy = y + h // 2
    #                     pixel_size = (w + h) / 2.0
    #
    #                     if pixel_size > 0:
    #                         distance_mm = (REAL_SIZE_MM * FOCAL_LENGTH) / pixel_size
    #                         distance_m = distance_mm / 1000.0
    #                     else:
    #                         distance_m = 0
    #
    #                     detections.append({
    #                         'type': 'color',
    #                         'class_name': COLOR_NAMES[name],
    #                         'bbox': (x, y, x + w, y + h),
    #                         'center': (cx, cy),
    #                         'pixel_size': pixel_size,
    #                         'distance_m': distance_m,
    #                         'color_bgr': COLORS_BGR[name],
    #                         'area': area,
    #                     })
    #
    #     detections.sort(key=lambda d: d['area'], reverse=True)
    #
    #     filtered = []
    #     for det in detections:
    #         x1, y1, x2, y2 = det['bbox']
    #         is_contained = False
    #
    #         for larger_det in filtered:
    #             lx1, ly1, lx2, ly2 = larger_det['bbox']
    #             if (x1 >= lx1 and y1 >= ly1 and
    #                 x2 <= lx2 and y2 <= ly2):
    #                 is_contained = True
    #                 break
    #
    #         if not is_contained:
    #             filtered.append(det)
    #
    #     return filtered

    def draw_detections(self, frame, yolo_dets):  # 移除 color_dets 参数
        """在图像上绘制检测结果（可视化）"""
        display = frame.copy()

        h, w = display.shape[:2]
        image_center_x = w / 2.0
        image_center_y = h / 2.0

        # 绘制YOLO检测结果
        for det in yolo_dets:
            x1, y1, x2, y2 = det['bbox']
            cx, cy = det['center']
            class_name = det['class_name']
            conf = det['confidence']

            offset_y = cx - image_center_x
            offset_z = image_center_y - cy

            cv2.rectangle(display, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.circle(display, (int(cx), int(cy)), 5, (0, 0, 255), -1)

            label = f"{class_name} {conf:.2f}"
            cv2.putText(display, label, (x1, y1 - 10),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)

            coord_text = f"({offset_y:.1f}, {offset_z:.1f})"
            cv2.putText(display, coord_text, (x1, y2 + 20),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

        # # 绘制颜色检测结果（坐标已通过相机外参转换到机器人基坐标系）
        # for det in color_dets:
        #     x1, y1, x2, y2 = det['bbox']
        #     cx, cy = det['center']
        #     class_name = det['class_name']
        #     color = det['color_bgr']
        #     distance_m = det['distance_m']
        #
        #     x_cam = distance_m
        #     y_cam = -(cx - image_center_x) / 100.0
        #     z_cam = (image_center_y - cy) / 100.0
        #     x_robot, y_robot, z_robot = self._camera_to_robot(x_cam, y_cam, z_cam)
        #
        #     cv2.rectangle(display, (x1, y1), (x2, y2), color, 3)
        #     cv2.circle(display, (int(cx), int(cy)), 5, (0, 0, 255), -1)
        #
        #     label = f"{class_name} {distance_m:.2f}m"
        #     cv2.putText(display, label, (x1, y1 - 30),
        #                cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, 2)
        #
        #     coord_text = f"X:{x_robot:.2f} Y:{y_robot:.2f} Z:{z_robot:.2f}"
        #     cv2.putText(display, coord_text, (x1, y1 - 10),
        #                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

        # 画面中心十字线
        cx, cy = int(image_center_x), int(image_center_y)
        cv2.drawMarker(display, (cx, cy), (0, 0, 255), cv2.MARKER_CROSS, 20, 2)
        cv2.putText(display, "(0,0)", (cx + 10, cy - 10),
                   cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)

        total = len(yolo_dets)  # + len(color_dets)
        cv2.putText(display, f"FPS: {self.fps} | YOLO: {len(yolo_dets)}",
                   (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)

        return display

    # def _log_detections(self, yolo_dets, color_dets):
    def _log_detections(self, yolo_dets):
        """记录检测结果到ROS日志"""
        # if not yolo_dets and not color_dets:
        if not yolo_dets:
            self.get_logger().info("未检测到目标")
            return

        image_center_x = 640.0 / 2.0
        image_center_y = 480.0 / 2.0

        for det in yolo_dets:
            cx, cy = det['center']
            offset_y = cx - image_center_x
            offset_z = image_center_y - cy

            self.get_logger().info(
                f"YOLO: {det['class_name']} | "
                f"置信度: {det['confidence']:.2f} | "
                f"偏移: ({offset_y:.1f}, {offset_z:.1f})"
            )

        # for det in color_dets:
        #     cx, cy = det['center']
        #     distance_m = det['distance_m']
        #     x_cam = distance_m
        #     y_cam = -(cx - image_center_x) / 100.0
        #     z_cam = (image_center_y - cy) / 100.0
        #     x_robot, y_robot, z_robot = self._camera_to_robot(x_cam, y_cam, z_cam)
        #
        #     self.get_logger().info(
        #         f"颜色: {det['class_name']} | "
        #         f"距离: {distance_m:.2f}m | "
        #         f"XYZ: ({x_robot:.2f}, {y_robot:.2f}, {z_robot:.2f})"
        #     )

    # def _publish_results(self, yolo_dets, color_dets):
    def _publish_results(self, yolo_dets):
        """发布检测结果到话题

        数据格式 (String):
        JSON格式的YOLO检测结果
        """
        import json

        detections_list = []

        image_center_x = 640 / 2.0
        image_center_y = 480 / 2.0

        for det in yolo_dets:
            x1, y1, x2, y2 = det['bbox']
            cx, cy = det['center']

            offset_y = cx - image_center_x
            offset_z = image_center_y - cy

            detections_list.append({
                'type': 'yolo',
                'class_id': det['class_id'],
                'class_name': det['class_name'],
                'confidence': det['confidence'],
                'center_x': cx,
                'center_y': cy,
                'offset_y': offset_y,
                'offset_z': offset_z,
                'bbox': [x1, y1, x2, y2],
            })

        # for det in color_dets:
        #     x1, y1, x2, y2 = det['bbox']
        #     cx, cy = det['center']
        #     distance_m = det['distance_m']
        #
        #     x_cam = distance_m
        #     y_cam = -(cx - image_center_x) / 100.0
        #     z_cam = (image_center_y - cy) / 100.0
        #     x_robot, y_robot, z_robot = self._camera_to_robot(x_cam, y_cam, z_cam)
        #
        #     detections_list.append({
        #         'type': 'color',
        #         'class_name': det['class_name'],
        #         'center_x': cx,
        #         'center_y': cy,
        #         'distance_m': distance_m,
        #         'x_coord': x_robot,
        #         'y_coord': y_robot,
        #         'z_coord': z_robot,
        #         'bbox': [x1, y1, x2, y2],
        #     })

        msg = String()
        msg.data = json.dumps({
            'timestamp': self.get_clock().now().nanoseconds / 1e9,
            'num_yolo': len(yolo_dets),
            # 'num_color': len(color_dets),
            'detections': detections_list,
        }, ensure_ascii=False)
        self.result_pub.publish(msg)

    def _main_loop(self):
        """主循环 - 30Hz定时执行：检测、发布、显示"""
        if not self.running or not self.camera_connected:
            return

        frame = None
        with self.frame_lock:
            if self.latest_frame is not None:
                frame = self.latest_frame.copy()

        if frame is None:
            return

        yolo_dets = self.detect_yolo(frame)
        # color_dets = self.detect_color(frame)

        with self.detections_lock:
            self.detections = yolo_dets

        # self._publish_results(yolo_dets, color_dets)
        self._publish_results(yolo_dets)

        current_time = time.time()
        if current_time - self.last_log_time >= self.log_interval:
            # self._log_detections(yolo_dets, color_dets)
            self._log_detections(yolo_dets)
            self.last_log_time = current_time

        if self._has_display and self.display_window:
            # display_frame = self.draw_detections(frame, yolo_dets, color_dets)
            display_frame = self.draw_detections(frame, yolo_dets)

            cv2.imshow(self.window_name, display_frame)

            key = cv2.waitKey(1)
            if key == 27:
                self.running = False
            elif key == ord('s'):
                save_path = f'/tmp/yolo_frame_{int(time.time())}.jpg'
                cv2.imwrite(save_path, display_frame)
                self.get_logger().info(f"保存图像: {save_path}")

        current_time = time.time()
        if current_time - self.fps_time > 1.0:
            self.fps = self.frame_count
            self.frame_count = 0
            self.fps_time = current_time

    # def _compute_extrinsic_transform(self):
    #     cr = np.cos(self.camera_roll)
    #     sr = np.sin(self.camera_roll)
    #     cp = np.cos(self.camera_pitch)
    #     sp = np.sin(self.camera_pitch)
    #     cy = np.cos(self.camera_yaw)
    #     sy = np.sin(self.camera_yaw)
    #
    #     self._R_cam = np.array([
    #         [cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
    #         [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
    #         [-sp,   cp*sr,            cp*cr]
    #     ])
    #     self._T_cam = np.array([self.camera_x, self.camera_y, self.camera_z])
    #
    #     if np.any(self._T_cam != 0) or not np.allclose(self._R_cam, np.eye(3)):
    #         self.get_logger().info(
    #             f"相机外参: T=({self.camera_x:.3f}, {self.camera_y:.3f}, {self.camera_z:.3f}) "
    #             f"R=({self.camera_roll:.2f}, {self.camera_pitch:.2f}, {self.camera_yaw:.2f})"
    #         )
    #
    # def _camera_to_robot(self, x, y, z):
    #     pts = self._R_cam @ np.array([x, y, z]) + self._T_cam
    #     return float(pts[0]), float(pts[1]), float(pts[2])

    def cleanup(self):
        """清理资源"""
        self.running = False
        time.sleep(0.5)
        if self.cap:
            self.cap.release()
        cv2.destroyAllWindows()


def main(args=None):
    rclpy.init(args=args)
    node = VisionNodeBasic()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cleanup()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
