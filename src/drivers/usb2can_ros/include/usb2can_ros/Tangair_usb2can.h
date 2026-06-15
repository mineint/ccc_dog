#ifndef USB2CAN_ROS_TANGAIR_USB2CAN_H_
#define USB2CAN_ROS_TANGAIR_USB2CAN_H_

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "usb2can_ros/msg/motor_command.hpp"
#include "usb2can_ros/msg/motor_state.hpp"

extern "C" {
#include "usb_can.h"
}

namespace usb2can_ros
{

// 电机控制协议允许的数值范围，用于浮点量与 CAN 报文整数编码之间的转换。
struct MotorProtocolLimits
{
  float position_min;
  float position_max;
  float velocity_min;
  float velocity_max;
  float kp_min;
  float kp_max;
  float kd_min;
  float kd_max;
  float torque_min;
  float torque_max;
};

// 发送给单个电机的期望控制量，仍然保留硬件坐标系下的含义。
struct MotorCanSend
{
  uint8_t id = 0;
  float position = 0.0f;
  float speed = 0.0f;
  float kp = 0.0f;
  float kd = 0.0f;
  float torque = 0.0f;
  float min_position = -2.0f;
  float max_position = 2.0f;
};

// 从单个电机反馈报文中解析出的状态，既保存原始整数也保存换算后的浮点值。
struct MotorCanReceive
{
  uint8_t master_id = 0;
  uint8_t motor_id = 0;
  uint8_t fault_message = 0;
  uint8_t motor_state = 0;
  uint8_t mode = 0;

  uint16_t current_position = 0;
  uint16_t current_speed = 0;
  uint16_t current_torque = 0;
  uint16_t current_temp = 0;

  float current_position_f = 0.0f;
  float current_speed_f = 0.0f;
  float current_torque_f = 0.0f;
  float current_temp_f = 0.0f;
};

// 一台电机在 USB2CAN 多设备系统中的物理位置映射。
struct MotorHardwareMap
{
  size_t device_index = 0;
  uint8_t channel = 1;
  uint8_t motor_id = 1;
  const char * label = "";
};

class TangairUsb2CanNode : public rclcpp::Node
{
public:
  static constexpr size_t kMotorCount = 12;
  static constexpr size_t kDeviceCount = 2;

  explicit TangairUsb2CanNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~TangairUsb2CanNode() override;

private:
  // 启动阶段：读取参数、建立电机布局、打开设备并拉起后台线程。
  void declareAndLoadParameters();
  void initializeMotorLayout();
  void openDevices();
  void startThreads();
  void stopThreads();

  // ROS 回调和后台线程分别负责接命令、收状态、定时发控制。
  void commandCallback(const usb2can_ros::msg::MotorCommand::SharedPtr msg);
  void readLoop(size_t device_index);
  void controlLoop();
  void publishMotorState();

  // 这些辅助函数要求调用方已经持有 motor_mutex_，避免命令状态竞争。
  void applyCommandLocked(const usb2can_ros::msg::MotorCommand & msg);
  void applyPassiveCommandLocked();
  std::array<MotorCanSend, kMotorCount> snapshotCommands();

  // 对外暴露为服务的整机控制操作。
  bool enableAllMotors();
  bool disableAllMotors();
  bool zeroAllMotors();
  bool setPassiveMode();

  // CAN 报文发送与解析细节集中在这里，外部逻辑只处理关节量。
  void sendEnableFrame(size_t motor_index);
  void sendDisableFrame(size_t motor_index);
  void sendZeroFrame(size_t motor_index);
  void sendControlFrame(size_t motor_index, const MotorCanSend & command);
  void sendAllMotorCommands(const std::array<MotorCanSend, kMotorCount> & commands);
  void decodeFrame(size_t device_index, uint8_t channel, const FrameInfo & info, const uint8_t data[8]);

  // ROS 2 Trigger 服务适合做简单的启停、回零、被动模式切换。
  void handleEnable(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);
  void handleDisable(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);
  void handleZero(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);
  void handlePassive(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);

  // 协议数值编码与硬件/关节坐标换算。
  static int floatToUint(float value, float min_value, float max_value, int bits);
  static float uintToFloat(int value, float min_value, float max_value, int bits);
  static uint32_t makeCanId(uint8_t motor_id, uint16_t ex_data, uint8_t mode);
  static float clampValue(float value, float min_value, float max_value);
  static std::vector<double> defaultPositionSigns();
  static std::vector<double> defaultPositionOffsets();
  static std::vector<double> defaultJointReductionRatios();
  static std::vector<double> sanitizeArrayParameter(
    const std::vector<double> & values, double fallback, size_t expected_size);
  static std::vector<double> sanitizeArrayParameter(
    const std::vector<double> & values,
    const std::vector<double> & fallback,
    size_t expected_size);
  static std::vector<double> sanitizeSignParameter(
    const std::vector<double> & values,
    const std::vector<double> & fallback,
    size_t expected_size);
  static std::vector<double> sanitizePositiveParameter(
    const std::vector<double> & values,
    const std::vector<double> & fallback,
    size_t expected_size);
  float hardwareToJointPosition(size_t motor_index, float raw_position) const;
  float jointToHardwarePosition(size_t motor_index, float joint_position) const;
  float hardwareToJointVelocity(size_t motor_index, float raw_velocity) const;
  float jointToHardwareVelocity(size_t motor_index, float joint_velocity) const;
  float hardwareToJointTorque(size_t motor_index, float raw_torque) const;
  float jointToHardwareTorque(size_t motor_index, float joint_torque) const;
  float jointToHardwareKp(size_t motor_index, float joint_kp) const;
  float jointToHardwareKd(size_t motor_index, float joint_kd) const;

  // 设备句柄、接线拓扑、命令缓存、状态缓存共同描述当前硬件系统。
  std::array<int32_t, kDeviceCount> device_handles_;
  std::array<std::string, kDeviceCount> device_names_;
  std::array<bool, kDeviceCount> use_devices_;
  std::array<MotorHardwareMap, kMotorCount> motor_map_;
  std::array<MotorCanSend, kMotorCount> motor_commands_;
  std::array<MotorCanReceive, kMotorCount> motor_states_;

  std::vector<double> position_min_limits_;
  std::vector<double> position_max_limits_;
  std::vector<double> position_signs_;
  std::vector<double> position_offsets_;
  std::vector<double> joint_reduction_ratios_;
  MotorProtocolLimits protocol_limits_;

  // 运行频率、超时和自动使能等行为都通过 ROS 参数配置。
  double control_frequency_hz_;
  double state_publish_frequency_hz_;
  int64_t read_timeout_us_;
  int64_t command_spacing_us_;
  int64_t command_timeout_ms_;
  bool auto_enable_;
  bool allow_command_without_enable_;
  bool passive_on_timeout_;
  bool print_motor_positions_;

  std::atomic<bool> running_;
  std::atomic<bool> motors_enabled_;

  bool command_received_;
  bool passive_mode_;
  std::chrono::steady_clock::time_point last_command_time_;

  // motor_mutex_ 保护命令/状态缓存，io_mutex_ 串行化底层 USB2CAN 访问。
  std::mutex motor_mutex_;
  std::mutex io_mutex_;

  // 两个读线程分别监听两块 USB2CAN 设备，控制线程负责统一发命令和发状态。
  std::array<std::thread, kDeviceCount> reader_threads_;
  std::thread control_thread_;

  rclcpp::Subscription<usb2can_ros::msg::MotorCommand>::SharedPtr command_sub_;
  rclcpp::Publisher<usb2can_ros::msg::MotorState>::SharedPtr state_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr enable_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr disable_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr zero_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr passive_service_;
};

}  // namespace usb2can_ros

#endif  // USB2CAN_ROS_TANGAIR_USB2CAN_H_
