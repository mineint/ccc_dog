import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray
import cv2
import numpy as np


class ArucoNode(Node):
    def __init__(self):
        super().__init__('aruco_node')
        self.declare_parameter('camera_id', 2)
        self.declare_parameter('marker_length', 0.125)

        camera_id = self.get_parameter('camera_id').value
        marker_length = self.get_parameter('marker_length').value

        self.cap = cv2.VideoCapture(camera_id)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)

        aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_7X7_1000)
        self.detector = cv2.aruco.ArucoDetector(aruco_dict, cv2.aruco.DetectorParameters())

        self.camera_matrix = np.array([[1230.7747, 0, 629.6961],
                                        [0, 1232.5856, 370.3187],
                                        [0, 0, 1]], dtype=np.float32)
        self.dist_coeffs = np.array([0.119265, -0.393952, 0.001221, 0.000984, 1.733799], dtype=np.float32)
        self.marker_length = marker_length

        self.pub = self.create_publisher(Float32MultiArray, '/aruco_detections', 10)

        cv2.namedWindow('ArUco', cv2.WINDOW_NORMAL)
        cv2.resizeWindow('ArUco', 1280, 720)
        self.get_logger().info("ArUco node started")

    def run(self):
        while rclpy.ok():
            ret, frame = self.cap.read()
            if not ret:
                continue

            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            corners, ids, _ = self.detector.detectMarkers(gray)

            if ids is not None:
                cv2.aruco.drawDetectedMarkers(frame, corners, ids)
                msg_data = [float(self.get_clock().now().nanoseconds / 1e9)]
                for i, corner in enumerate(corners):
                    pts = corner[0]
                    half = self.marker_length / 2.0
                    obj_pts = np.array([[-half, half, 0], [half, half, 0],
                                        [half, -half, 0], [-half, -half, 0]], dtype=np.float32)
                    success, rvec, tvec = cv2.solvePnP(obj_pts, pts, self.camera_matrix, self.dist_coeffs)
                    if success:
                        cv2.drawFrameAxes(frame, self.camera_matrix, self.dist_coeffs, rvec, tvec, self.marker_length * 0.5)
                        tvec = tvec.flatten()
                        tvec_ros = np.array([tvec[2], -tvec[0], -tvec[1]])
                        yaw = np.degrees(np.arctan2(tvec_ros[1], tvec_ros[0]))
                        msg_data.extend([float(ids[i][0]), float(tvec_ros[0]), float(tvec_ros[1]), float(tvec_ros[2]), float(yaw)])
                        self.get_logger().info(f"ID:{ids[i][0]} X:{tvec_ros[0]*1000:.0f}mm Y:{tvec_ros[1]*1000:.0f}mm Z:{tvec_ros[2]*1000:.0f}mm Yaw:{yaw:.1f}°")

                msg = Float32MultiArray()
                msg.data = msg_data
                self.pub.publish(msg)

            cv2.imshow('ArUco', frame)
            if cv2.waitKey(1) == 27:
                break

            rclpy.spin_once(self, timeout_sec=0)

        self.cap.release()
        cv2.destroyAllWindows()

    def cleanup(self):
        self.cap.release()
        cv2.destroyAllWindows()


def main(args=None):
    rclpy.init(args=args)
    node = ArucoNode()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.cleanup()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
