#include "usb2can_ros/Tangair_usb2can.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <iomanip>
#include <sstream>
#include <utility>

namespace usb2can_ros
{

namespace
{

// 发送顺序按现场接线和驱动期望排列，避免多个电机同时发包造成总线抖动。
constexpr std::array<size_t, TangairUsb2CanNode::kMotorCount> kSendOrder = {
  0, 6, 3, 9,
  1, 7, 4, 10,
  2, 8, 5, 11};

// 驱动层顺序是 LF、RF、LH、RH，每条腿内部依次是 [abad, hip, knee]。
constexpr std::array<double, TangairUsb2CanNode::kMotorCount> kDefaultPositionSigns = {
  -1.0, -1.0, -1.0,
  -1.0, 1.0, 1.0,
  1.0, -1.0, -1.0,
  1.0, 1.0, 1.0};

constexpr std::array<double, TangairUsb2CanNode::kMotorCount> kDefaultPositionOffsets = {
  0.4857, 0.9565, -2.5144,
  -0.4857, 0.9565, -2.5144,
  0.4857, 0.9565, -2.5144,
  -0.4857, 0.9565, -2.5144};

constexpr std::array<double, TangairUsb2CanNode::kMotorCount> kDefaultJointReductionRatios = {
  1.0, 1.0, 1.0,
  1.0, 1.0, 1.0,
  1.0, 1.0, 1.0,
  1.0, 1.0, 1.0};

}  // namespace

TangairUsb2CanNode::TangairUsb2CanNode(const rclcpp::NodeOptions & options)
: Node("quadruped_motor_node", options),
  device_handles_{-1, -1},
  control_frequency_hz_(1000.0),
  state_publish_frequency_hz_(500.0),
  read_timeout_us_(1000),
  command_spacing_us_(75),
  command_timeout_ms_(100),
  auto_enable_(true),
  allow_command_without_enable_(false),
  passive_on_timeout_(true),
  running_(true),
  motors_enabled_(false),
  command_received_(false),
  passive_mode_(true),
  last_command_time_(std::chrono::steady_clock::now())
{
  // 启动顺序固定为：参数 -> 电机布局 -> 设备打开 -> ROS 接口 -> 后台线程。
  declareAndLoadParameters();
  initializeMotorLayout();
  openDevices();

  command_sub_ = create_subscription<usb2can_ros::msg::MotorCommand>(
    "motor_command",
    rclcpp::SystemDefaultsQoS(),
    std::bind(&TangairUsb2CanNode::commandCallback, this, std::placeholders::_1));

  state_pub_ = create_publisher<usb2can_ros::msg::MotorState>(
    "motor_state", rclcpp::SystemDefaultsQoS());

  enable_service_ = create_service<std_srvs::srv::Trigger>(
    "enable_motors",
    std::bind(
      &TangairUsb2CanNode::handleEnable, this,
      std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));
  disable_service_ = create_service<std_srvs::srv::Trigger>(
    "disable_motors",
    std::bind(
      &TangairUsb2CanNode::handleDisable, this,
      std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));
  zero_service_ = create_service<std_srvs::srv::Trigger>(
    "zero_motors",
    std::bind(
      &TangairUsb2CanNode::handleZero, this,
      std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));
  passive_service_ = create_service<std_srvs::srv::Trigger>(
    "set_passive_mode",
    std::bind(
      &TangairUsb2CanNode::handlePassive, this,
      std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));

  startThreads();

  if (auto_enable_) {
    if (enableAllMotors()) {
      RCLCPP_INFO(get_logger(), "Motors enabled automatically on startup.");
    } else {
      RCLCPP_WARN(get_logger(), "Auto-enable requested, but no motor was enabled.");
    }
  }

  RCLCPP_INFO(
    get_logger(),
    "Quadruped ROS 2 motor node ready. Command topic: %s, state topic: %s",
    command_sub_->get_topic_name(),
    state_pub_->get_topic_name());
}

TangairUsb2CanNode::~TangairUsb2CanNode()
{
  // 先停线程再关设备，避免后台线程还在访问已经关闭的 USB2CAN 句柄。
  stopThreads();
  disableAllMotors();

  for (auto & handle : device_handles_) {
    if (handle >= 0) {
      closeUSBCAN(handle);
      handle = -1;
    }
  }
}

void TangairUsb2CanNode::declareAndLoadParameters()
{
  // 两块 USB2CAN 设备默认分别负责前腿和后腿，也可以通过参数关闭其中一块。
  device_names_[0] = declare_parameter<std::string>("device0_name", "USB2CAN0");
  device_names_[1] = declare_parameter<std::string>("device1_name", "USB2CAN1");
  use_devices_[0] = declare_parameter<bool>("use_device0", true);
  use_devices_[1] = declare_parameter<bool>("use_device1", true);

  control_frequency_hz_ = std::max(1.0, declare_parameter<double>("control_frequency_hz", 1000.0));
  state_publish_frequency_hz_ =
    std::max(1.0, declare_parameter<double>("state_publish_frequency_hz", 200.0));
  read_timeout_us_ = std::max<int64_t>(100, declare_parameter<int64_t>("read_timeout_us", 1000));
  command_spacing_us_ =
    std::max<int64_t>(0, declare_parameter<int64_t>("command_spacing_us", 75));
  command_timeout_ms_ =
    std::max<int64_t>(0, declare_parameter<int64_t>("command_timeout_ms", 100));
  auto_enable_ = declare_parameter<bool>("auto_enable", true);
  allow_command_without_enable_ =
    declare_parameter<bool>("allow_command_without_enable", false);
  passive_on_timeout_ = declare_parameter<bool>("passive_on_timeout", true);
  print_motor_positions_ = declare_parameter<bool>("print_motor_positions", false);

  position_min_limits_ = sanitizeArrayParameter(
    declare_parameter<std::vector<double>>(
      "position_min_limits", std::vector<double>(kMotorCount, -2.0)),
    -2.0, kMotorCount);
  position_max_limits_ = sanitizeArrayParameter(
    declare_parameter<std::vector<double>>(
      "position_max_limits", std::vector<double>(kMotorCount, 2.0)),
    2.0, kMotorCount);
  position_signs_ = sanitizeSignParameter(
    declare_parameter<std::vector<double>>("position_signs", defaultPositionSigns()),
    defaultPositionSigns(), kMotorCount);
  position_offsets_ = sanitizeArrayParameter(
    declare_parameter<std::vector<double>>("position_offsets", defaultPositionOffsets()),
    defaultPositionOffsets(), kMotorCount);
  joint_reduction_ratios_ = sanitizePositiveParameter(
    declare_parameter<std::vector<double>>(
      "joint_reduction_ratios", defaultJointReductionRatios()),
    defaultJointReductionRatios(), kMotorCount);

  protocol_limits_.position_min =
    static_cast<float>(declare_parameter<double>("protocol_position_min", -12.5));
  protocol_limits_.position_max =
    static_cast<float>(declare_parameter<double>("protocol_position_max", 12.5));
  protocol_limits_.velocity_min =
    static_cast<float>(declare_parameter<double>("protocol_velocity_min", -44.0));
  protocol_limits_.velocity_max =
    static_cast<float>(declare_parameter<double>("protocol_velocity_max", 44.0));
  protocol_limits_.kp_min =
    static_cast<float>(declare_parameter<double>("protocol_kp_min", 0.0));
  protocol_limits_.kp_max =
    static_cast<float>(declare_parameter<double>("protocol_kp_max", 500.0));
  protocol_limits_.kd_min =
    static_cast<float>(declare_parameter<double>("protocol_kd_min", 0.0));
  protocol_limits_.kd_max =
    static_cast<float>(declare_parameter<double>("protocol_kd_max", 5.0));
  protocol_limits_.torque_min =
    static_cast<float>(declare_parameter<double>("protocol_torque_min", -17.0));
  protocol_limits_.torque_max =
    static_cast<float>(declare_parameter<double>("protocol_torque_max", 17.0));
}

void TangairUsb2CanNode::initializeMotorLayout()
{
  // 这里描述“第几个逻辑关节接在哪块板卡、哪个通道、哪个电机 ID”。
  motor_map_ = {{
    {0, 1, 1, "rf_joint_1"},
    {0, 1, 2, "rf_joint_2"},
    {0, 1, 3, "rf_joint_3"},
    {0, 2, 1, "lf_joint_1"},
    {0, 2, 2, "lf_joint_2"},
    {0, 2, 3, "lf_joint_3"},
    {1, 1, 1, "rh_joint_1"},
    {1, 1, 2, "rh_joint_2"},
    {1, 1, 3, "rh_joint_3"},
    {1, 2, 1, "lh_joint_1"},
    {1, 2, 2, "lh_joint_2"},
    {1, 2, 3, "lh_joint_3"},
  }};

  for (size_t i = 0; i < kMotorCount; ++i) {
    motor_commands_[i].id = motor_map_[i].motor_id;
    motor_commands_[i].min_position = static_cast<float>(position_min_limits_[i]);
    motor_commands_[i].max_position = static_cast<float>(position_max_limits_[i]);
  }

  applyPassiveCommandLocked();
}

void TangairUsb2CanNode::openDevices()
{
  // 每块 USB2CAN 都按 /dev/<name> 打开，失败时保留日志并继续尝试其他设备。
  for (size_t i = 0; i < kDeviceCount; ++i) {
    if (!use_devices_[i]) {
      continue;
    }

    const std::string device_path = "/dev/" + device_names_[i];
    device_handles_[i] = openUSBCAN(device_path.c_str());

    if (device_handles_[i] < 0) {
      RCLCPP_ERROR(get_logger(), "Failed to open %s", device_path.c_str());
    } else {
      RCLCPP_INFO(
        get_logger(), "Opened %s with handle %d",
        device_path.c_str(), device_handles_[i]);
    }
  }
}

void TangairUsb2CanNode::startThreads()
{
  // 每块设备一个读线程，再额外起一个统一控制线程。
  for (size_t i = 0; i < kDeviceCount; ++i) {
    if (device_handles_[i] >= 0) {
      reader_threads_[i] = std::thread(&TangairUsb2CanNode::readLoop, this, i);
    }
  }

  control_thread_ = std::thread(&TangairUsb2CanNode::controlLoop, this);
}

void TangairUsb2CanNode::stopThreads()
{
  // running_ 会让 readLoop/controlLoop 自然退出，再 join 回收线程资源。
  running_.store(false);

  for (auto & thread : reader_threads_) {
    if (thread.joinable()) {
      thread.join();
    }
  }

  if (control_thread_.joinable()) {
    control_thread_.join();
  }
}

void TangairUsb2CanNode::commandCallback(const usb2can_ros::msg::MotorCommand::SharedPtr msg)
{
  {
    std::lock_guard<std::mutex> lock(motor_mutex_);
    // 只缓存最新命令，真正下发由控制线程统一节拍完成。
    applyCommandLocked(*msg);
    command_received_ = true;
    passive_mode_ = false;
    last_command_time_ = std::chrono::steady_clock::now();
  }

  if (!motors_enabled_.load() && !allow_command_without_enable_) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "Received motor_command while motors are not enabled. Call /enable_motors first, or set allow_command_without_enable=true for request/response testing.");
  }
}

void TangairUsb2CanNode::readLoop(size_t device_index)
{
  // 每块 USB2CAN 持续阻塞读，读到报文后立即解析到共享状态缓存。
  while (running_.load()) {
    uint8_t channel = 0;
    FrameInfo info_rx = {};
    uint8_t data_rx[8] = {0};

    const int result = readUSBCAN(
      device_handles_[device_index], &channel, &info_rx, data_rx,
      static_cast<int32_t>(read_timeout_us_));

    if (result == -1) {
      continue;
    }

    decodeFrame(device_index, channel, info_rx, data_rx);
  }
}

void TangairUsb2CanNode::controlLoop()
{
  // 控制线程同时承担两件事：周期下发控制命令，以及按较低频率发布状态话题。
  const auto control_period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(1.0 / control_frequency_hz_));
  const auto state_period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(1.0 / state_publish_frequency_hz_));
  const auto command_timeout = std::chrono::milliseconds(command_timeout_ms_);

  auto next_control = std::chrono::steady_clock::now();
  auto next_state = next_control;

  while (running_.load()) {
    if (motors_enabled_.load() || allow_command_without_enable_) {
      std::array<MotorCanSend, kMotorCount> commands = {};
      bool should_send = false;

      {
        std::lock_guard<std::mutex> lock(motor_mutex_);

        if (
          passive_on_timeout_ && command_received_ && command_timeout_ms_ > 0 &&
          (std::chrono::steady_clock::now() - last_command_time_) > command_timeout)
        {
          // 如果上层停止发命令，自动切到被动模式，避免电机继续保持旧目标。
          applyPassiveCommandLocked();
          passive_mode_ = true;
          command_received_ = false;
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Command stream timed out. Switched motors to passive mode.");
        }

        should_send = command_received_ || passive_mode_;
        commands = motor_commands_;
      }

      if (should_send) {
        sendAllMotorCommands(commands);
      }
    }

    const auto now = std::chrono::steady_clock::now();
    if (now >= next_state) {
      publishMotorState();
      next_state += state_period;

      // 如果当前循环已经落后于多个发布周期，直接跳到下一个未来时刻，
      // 避免因为积压而连续补发，保持发布节拍稳定。
      while (next_state <= now) {
        next_state += state_period;
      }
    }

    next_control += control_period;
    std::this_thread::sleep_until(next_control);
  }
}

void TangairUsb2CanNode::publishMotorState()
{
  // 发布前把底层硬件坐标重新换算成上层统一使用的关节坐标。
  usb2can_ros::msg::MotorState state_msg;
  std::array<float, kMotorCount> raw_positions{};
  std::array<float, kMotorCount> joint_positions{};
  std::array<float, kMotorCount> target_joint_positions{};
  state_msg.header.stamp = now();
  state_msg.header.frame_id = "base";

  {
    std::lock_guard<std::mutex> lock(motor_mutex_);
    for (size_t i = 0; i < kMotorCount; ++i) {
      raw_positions[i] = motor_states_[i].current_position_f;
      joint_positions[i] = hardwareToJointPosition(i, raw_positions[i]);
      target_joint_positions[i] = hardwareToJointPosition(i, motor_commands_[i].position);
      state_msg.position[i] = joint_positions[i];
      state_msg.velocity[i] = hardwareToJointVelocity(i, motor_states_[i].current_speed_f);
      state_msg.torque[i] = hardwareToJointTorque(i, motor_states_[i].current_torque_f);
      state_msg.temperature[i] = motor_states_[i].current_temp_f;
      state_msg.fault_code[i] = motor_states_[i].fault_message;
      state_msg.motor_state[i] = motor_states_[i].motor_state;
      state_msg.mode[i] = motor_states_[i].mode;
    }
  }

  state_pub_->publish(state_msg);

  if (print_motor_positions_) {
    std::ostringstream raw_stream;
    std::ostringstream joint_stream;
    std::ostringstream target_stream;
    raw_stream << std::fixed << std::setprecision(3);
    joint_stream << std::fixed << std::setprecision(3);
    target_stream << std::fixed << std::setprecision(3);
    for (size_t i = 0; i < kMotorCount; ++i) {
      if (i > 0) {
        raw_stream << ", ";
        joint_stream << ", ";
        target_stream << ", ";
      }
      raw_stream << raw_positions[i];
      joint_stream << joint_positions[i];
      target_stream << target_joint_positions[i];
    }
    RCLCPP_INFO_THROTTLE(
      get_logger(),
      *get_clock(),
      500,
      "Motor positions | raw: [%s] joint: [%s] target: [%s]",
      raw_stream.str().c_str(),
      joint_stream.str().c_str(),
      target_stream.str().c_str());
  }
}

void TangairUsb2CanNode::applyCommandLocked(const usb2can_ros::msg::MotorCommand & msg)
{
  for (size_t i = 0; i < kMotorCount; ++i) {
    // 上层命令先从关节坐标变回硬件坐标，再按每个关节自己的限位裁剪。
    const float raw_position = jointToHardwarePosition(i, msg.position[i]);
    motor_commands_[i].position = clampValue(
      raw_position, motor_commands_[i].min_position, motor_commands_[i].max_position);
    motor_commands_[i].speed = jointToHardwareVelocity(i, msg.velocity[i]);
    motor_commands_[i].torque = jointToHardwareTorque(i, msg.torque[i]);
    motor_commands_[i].kp = jointToHardwareKp(i, msg.kp[i]);
    motor_commands_[i].kd = jointToHardwareKd(i, msg.kd[i]);
  }
}

void TangairUsb2CanNode::applyPassiveCommandLocked()
{
  // 被动模式不再保持位置，只保留一点阻尼，便于人工搬动或安全降级。
  for (auto & command : motor_commands_) {
    command.speed = 0.0f;
    command.kp = 0.0f;
    command.kd = 2.0f;
    command.torque = 0.0f;
  }
}

std::array<MotorCanSend, TangairUsb2CanNode::kMotorCount> TangairUsb2CanNode::snapshotCommands()
{
  // 复制一份命令快照，避免发包过程长时间持锁。
  std::array<MotorCanSend, kMotorCount> commands = {};
  std::lock_guard<std::mutex> lock(motor_mutex_);
  commands = motor_commands_;
  return commands;
}

bool TangairUsb2CanNode::enableAllMotors()
{
  bool sent = false;

  {
    std::lock_guard<std::mutex> lock(motor_mutex_);
    // 使能后先从被动命令开始，避免刚上电就带着旧目标冲出去。
    applyPassiveCommandLocked();
    passive_mode_ = true;
    command_received_ = false;
  }

  for (const auto motor_index : kSendOrder) {
    if (device_handles_[motor_map_[motor_index].device_index] < 0) {
      continue;
    }

    sendEnableFrame(motor_index);
    sent = true;
    if (command_spacing_us_ > 0) {
      std::this_thread::sleep_for(std::chrono::microseconds(command_spacing_us_));
    }
  }

  if (sent) {
    motors_enabled_.store(true);
    sendAllMotorCommands(snapshotCommands());
  }

  return sent;
}

bool TangairUsb2CanNode::disableAllMotors()
{
  motors_enabled_.store(false);

  bool sent = false;
  for (const auto motor_index : kSendOrder) {
    if (device_handles_[motor_map_[motor_index].device_index] < 0) {
      continue;
    }

    sendDisableFrame(motor_index);
    sent = true;
    if (command_spacing_us_ > 0) {
      std::this_thread::sleep_for(std::chrono::microseconds(command_spacing_us_));
    }
  }

  {
    std::lock_guard<std::mutex> lock(motor_mutex_);
    passive_mode_ = false;
    command_received_ = false;
  }

  return sent;
}

bool TangairUsb2CanNode::zeroAllMotors()
{
  bool sent = false;
  for (const auto motor_index : kSendOrder) {
    if (device_handles_[motor_map_[motor_index].device_index] < 0) {
      continue;
    }

    sendZeroFrame(motor_index);
    sent = true;
    if (command_spacing_us_ > 0) {
      std::this_thread::sleep_for(std::chrono::microseconds(command_spacing_us_));
    }
  }

  return sent;
}

bool TangairUsb2CanNode::setPassiveMode()
{
  if (!motors_enabled_.load()) {
    return false;
  }

  {
    std::lock_guard<std::mutex> lock(motor_mutex_);
    applyPassiveCommandLocked();
    passive_mode_ = true;
    command_received_ = false;
  }

  sendAllMotorCommands(snapshotCommands());
  return true;
}

void TangairUsb2CanNode::sendEnableFrame(size_t motor_index)
{
  const auto & hw = motor_map_[motor_index];
  const int32_t handle = device_handles_[hw.device_index];
  if (handle < 0) {
    return;
  }

  FrameInfo frame = {};
  // mode=3、扩展数据 0xfd 对应厂商协议里的“使能电机”命令。
  frame.canID = makeCanId(hw.motor_id, 0xfd, 3);
  frame.frameType = EXTENDED;
  frame.dataLength = 8;
  uint8_t data[8] = {0};

  std::lock_guard<std::mutex> lock(io_mutex_);
  sendUSBCAN(handle, hw.channel, &frame, data);
}

void TangairUsb2CanNode::sendDisableFrame(size_t motor_index)
{
  const auto & hw = motor_map_[motor_index];
  const int32_t handle = device_handles_[hw.device_index];
  if (handle < 0) {
    return;
  }

  FrameInfo frame = {};
  // mode=4 对应禁用命令，数据区按当前协议固定填写。
  frame.canID = makeCanId(hw.motor_id, 0xfd, 4);
  frame.frameType = EXTENDED;
  frame.dataLength = 8;
  uint8_t data[8] = {1, 0, 0, 0, 0, 0, 0, 0};

  std::lock_guard<std::mutex> lock(io_mutex_);
  sendUSBCAN(handle, hw.channel, &frame, data);
}

void TangairUsb2CanNode::sendZeroFrame(size_t motor_index)
{
  const auto & hw = motor_map_[motor_index];
  const int32_t handle = device_handles_[hw.device_index];
  if (handle < 0) {
    return;
  }

  FrameInfo frame = {};
  // mode=6 对应回零命令。
  frame.canID = makeCanId(hw.motor_id, 0, 6);
  frame.frameType = EXTENDED;
  frame.dataLength = 8;
  uint8_t data[8] = {1, 0, 0, 0, 0, 0, 0, 0};

  std::lock_guard<std::mutex> lock(io_mutex_);
  sendUSBCAN(handle, hw.channel, &frame, data);
}

void TangairUsb2CanNode::sendControlFrame(size_t motor_index, const MotorCanSend & command)
{
  const auto & hw = motor_map_[motor_index];
  const int32_t handle = device_handles_[hw.device_index];
  if (handle < 0) {
    return;
  }

  const float position = clampValue(command.position, command.min_position, command.max_position);
  const float speed = clampValue(
    command.speed, protocol_limits_.velocity_min, protocol_limits_.velocity_max);
  const float kp = clampValue(command.kp, protocol_limits_.kp_min, protocol_limits_.kp_max);
  const float kd = clampValue(command.kd, protocol_limits_.kd_min, protocol_limits_.kd_max);
  const float torque = clampValue(
    command.torque, protocol_limits_.torque_min, protocol_limits_.torque_max);

  const uint16_t torque_bits = static_cast<uint16_t>(
    floatToUint(torque, protocol_limits_.torque_min, protocol_limits_.torque_max, 16));
  const uint16_t position_bits = static_cast<uint16_t>(
    floatToUint(position, protocol_limits_.position_min, protocol_limits_.position_max, 16));
  const uint16_t speed_bits = static_cast<uint16_t>(
    floatToUint(speed, protocol_limits_.velocity_min, protocol_limits_.velocity_max, 16));
  const uint16_t kp_bits = static_cast<uint16_t>(
    floatToUint(kp, protocol_limits_.kp_min, protocol_limits_.kp_max, 16));
  const uint16_t kd_bits = static_cast<uint16_t>(
    floatToUint(kd, protocol_limits_.kd_min, protocol_limits_.kd_max, 16));

  FrameInfo frame = {};
  // 厂商协议把力矩放进扩展 CAN ID，位置/速度/Kp/Kd 放进 8 字节数据区。
  frame.canID = makeCanId(hw.motor_id, torque_bits, 1);
  frame.frameType = EXTENDED;
  frame.dataLength = 8;

  uint8_t data[8] = {
    static_cast<uint8_t>(position_bits >> 8),
    static_cast<uint8_t>(position_bits & 0xff),
    static_cast<uint8_t>(speed_bits >> 8),
    static_cast<uint8_t>(speed_bits & 0xff),
    static_cast<uint8_t>(kp_bits >> 8),
    static_cast<uint8_t>(kp_bits & 0xff),
    static_cast<uint8_t>(kd_bits >> 8),
    static_cast<uint8_t>(kd_bits & 0xff)};

  std::lock_guard<std::mutex> lock(io_mutex_);
  const int ret = sendUSBCAN(handle, hw.channel, &frame, data);
  if (ret < 0) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "Failed to send control frame to %s", hw.label);
  }
}

void TangairUsb2CanNode::sendAllMotorCommands(
  const std::array<MotorCanSend, kMotorCount> & commands)
{
  // 按固定顺序并带微小间隔发包，减小共享总线上的瞬时拥塞。
  auto wake_up = std::chrono::steady_clock::now();

  for (const auto motor_index : kSendOrder) {
    if (device_handles_[motor_map_[motor_index].device_index] < 0) {
      continue;
    }

    sendControlFrame(motor_index, commands[motor_index]);
    if (command_spacing_us_ > 0) {
      wake_up += std::chrono::microseconds(command_spacing_us_);
      std::this_thread::sleep_until(wake_up);
    }
  }
}

void TangairUsb2CanNode::decodeFrame(
  size_t device_index, uint8_t channel, const FrameInfo & info, const uint8_t data[8])
{
  // 先根据“设备 + 通道 + 电机 ID”找到这帧反馈对应的逻辑关节索引。
  const uint8_t motor_id = static_cast<uint8_t>((info.canID >> 8) & 0xff);

  size_t state_index = kMotorCount;
  for (size_t i = 0; i < kMotorCount; ++i) {
    const auto & hw = motor_map_[i];
    if (
      hw.device_index == device_index &&
      hw.channel == channel &&
      hw.motor_id == motor_id)
    {
      state_index = i;
      break;
    }
  }

  if (state_index == kMotorCount) {
    return;
  }

  MotorCanReceive state;
  state.master_id = static_cast<uint8_t>(info.canID & 0xff);
  state.motor_id = motor_id;
  state.fault_message = static_cast<uint8_t>((info.canID >> 16) & 0x3f);
  state.motor_state = static_cast<uint8_t>((info.canID >> 22) & 0x03);
  state.mode = static_cast<uint8_t>((info.canID >> 24) & 0x1f);
  state.current_position = static_cast<uint16_t>((data[0] << 8) | data[1]);
  state.current_speed = static_cast<uint16_t>((data[2] << 8) | data[3]);
  state.current_torque = static_cast<uint16_t>((data[4] << 8) | data[5]);
  state.current_temp = static_cast<uint16_t>((data[6] << 8) | data[7]);
  state.current_position_f = uintToFloat(
    state.current_position, protocol_limits_.position_min, protocol_limits_.position_max, 16);
  state.current_speed_f = uintToFloat(
    state.current_speed, protocol_limits_.velocity_min, protocol_limits_.velocity_max, 16);
  state.current_torque_f = uintToFloat(
    state.current_torque, protocol_limits_.torque_min, protocol_limits_.torque_max, 16);
  state.current_temp_f = static_cast<float>(state.current_temp) / 10.0f;

  // 只覆盖当前电机的一帧最新状态，发布时再统一打包成 MotorState 消息。
  std::lock_guard<std::mutex> lock(motor_mutex_);
  motor_states_[state_index] = state;
}

void TangairUsb2CanNode::handleEnable(
  const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  (void)request_header;
  (void)request;
  response->success = enableAllMotors();
  response->message = response->success ? "Motors enabled." : "No device available to enable.";
}

void TangairUsb2CanNode::handleDisable(
  const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  (void)request_header;
  (void)request;
  response->success = disableAllMotors();
  response->message = response->success ? "Motors disabled." : "No device available to disable.";
}

void TangairUsb2CanNode::handleZero(
  const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  (void)request_header;
  (void)request;
  response->success = zeroAllMotors();
  response->message = response->success ? "Zero command sent." : "No device available to zero.";
}

void TangairUsb2CanNode::handlePassive(
  const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  (void)request_header;
  (void)request;
  response->success = setPassiveMode();
  response->message = response->success ?
    "Passive mode command sent." :
    "Motors are not enabled, passive mode not applied.";
}

int TangairUsb2CanNode::floatToUint(float value, float min_value, float max_value, int bits)
{
  // 厂商协议使用定点整数传输，把浮点控制量线性映射到指定 bit 宽度。
  const float span = max_value - min_value;
  const float clamped = clampValue(value, min_value, max_value);
  return static_cast<int>((clamped - min_value) * ((1 << bits) - 1) / span);
}

float TangairUsb2CanNode::uintToFloat(int value, float min_value, float max_value, int bits)
{
  const float span = max_value - min_value;
  return static_cast<float>(value) * span / static_cast<float>((1 << bits) - 1) + min_value;
}

uint32_t TangairUsb2CanNode::makeCanId(uint8_t motor_id, uint16_t ex_data, uint8_t mode)
{
  // 扩展 CAN ID 的字段布局由电机协议定义：motor_id | ex_data | mode。
  return
    (static_cast<uint32_t>(motor_id) & 0xffU) |
    ((static_cast<uint32_t>(ex_data) & 0xffffU) << 8U) |
    ((static_cast<uint32_t>(mode) & 0x1fU) << 24U);
}

float TangairUsb2CanNode::clampValue(float value, float min_value, float max_value)
{
  return std::max(min_value, std::min(value, max_value));
}

std::vector<double> TangairUsb2CanNode::defaultPositionSigns()
{
  return std::vector<double>(kDefaultPositionSigns.begin(), kDefaultPositionSigns.end());
}

std::vector<double> TangairUsb2CanNode::defaultPositionOffsets()
{
  return std::vector<double>(kDefaultPositionOffsets.begin(), kDefaultPositionOffsets.end());
}

std::vector<double> TangairUsb2CanNode::defaultJointReductionRatios()
{
  return std::vector<double>(
    kDefaultJointReductionRatios.begin(), kDefaultJointReductionRatios.end());
}

std::vector<double> TangairUsb2CanNode::sanitizeArrayParameter(
  const std::vector<double> & values, double fallback, size_t expected_size)
{
  // 参数长度不对时回退到固定默认值，避免启动时因为配置少一项而崩溃。
  if (values.size() == expected_size) {
    return values;
  }

  return std::vector<double>(expected_size, fallback);
}

std::vector<double> TangairUsb2CanNode::sanitizeArrayParameter(
  const std::vector<double> & values,
  const std::vector<double> & fallback,
  size_t expected_size)
{
  if (values.size() == expected_size) {
    return values;
  }

  if (fallback.size() == expected_size) {
    return fallback;
  }

  return std::vector<double>(expected_size, 0.0);
}

std::vector<double> TangairUsb2CanNode::sanitizeSignParameter(
  const std::vector<double> & values,
  const std::vector<double> & fallback,
  size_t expected_size)
{
  // sign 不能为 0；若参数异常则优先回落到默认方向，保证坐标换算可逆。
  std::vector<double> signs = sanitizeArrayParameter(values, fallback, expected_size);
  for (size_t i = 0; i < signs.size(); ++i) {
    if (std::abs(signs[i]) < 1e-6) {
      signs[i] = (i < fallback.size() && std::abs(fallback[i]) >= 1e-6) ? fallback[i] : 1.0;
    }
  }
  return signs;
}

std::vector<double> TangairUsb2CanNode::sanitizePositiveParameter(
  const std::vector<double> & values,
  const std::vector<double> & fallback,
  size_t expected_size)
{
  std::vector<double> sanitized = sanitizeArrayParameter(values, fallback, expected_size);
  for (size_t i = 0; i < sanitized.size(); ++i) {
    if (sanitized[i] <= 1e-6) {
      sanitized[i] =
        (i < fallback.size() && fallback[i] > 1e-6) ? fallback[i] : 1.0;
    }
  }
  return sanitized;
}

float TangairUsb2CanNode::hardwareToJointPosition(size_t motor_index, float raw_position) const
{
  const float sign = static_cast<float>(position_signs_[motor_index]);
  const float offset = static_cast<float>(position_offsets_[motor_index]);
  const float ratio = static_cast<float>(joint_reduction_ratios_[motor_index]);
  return (raw_position * sign / ratio) + offset;
}

float TangairUsb2CanNode::jointToHardwarePosition(size_t motor_index, float joint_position) const
{
  const float sign = static_cast<float>(position_signs_[motor_index]);
  const float offset = static_cast<float>(position_offsets_[motor_index]);
  const float ratio = static_cast<float>(joint_reduction_ratios_[motor_index]);
  return ((joint_position - offset) * ratio) / sign;
}

float TangairUsb2CanNode::hardwareToJointVelocity(size_t motor_index, float raw_velocity) const
{
  const float sign = static_cast<float>(position_signs_[motor_index]);
  const float ratio = static_cast<float>(joint_reduction_ratios_[motor_index]);
  return raw_velocity * sign / ratio;
}

float TangairUsb2CanNode::jointToHardwareVelocity(size_t motor_index, float joint_velocity) const
{
  const float sign = static_cast<float>(position_signs_[motor_index]);
  const float ratio = static_cast<float>(joint_reduction_ratios_[motor_index]);
  return joint_velocity * ratio / sign;
}

float TangairUsb2CanNode::hardwareToJointTorque(size_t motor_index, float raw_torque) const
{
  const float sign = static_cast<float>(position_signs_[motor_index]);
  const float ratio = static_cast<float>(joint_reduction_ratios_[motor_index]);
  return raw_torque * sign * ratio;
}

float TangairUsb2CanNode::jointToHardwareTorque(size_t motor_index, float joint_torque) const
{
  const float sign = static_cast<float>(position_signs_[motor_index]);
  const float ratio = static_cast<float>(joint_reduction_ratios_[motor_index]);
  return joint_torque / (sign * ratio);
}

float TangairUsb2CanNode::jointToHardwareKp(size_t motor_index, float joint_kp) const
{
  const float ratio = static_cast<float>(joint_reduction_ratios_[motor_index]);
  return joint_kp / (ratio * ratio);
}

float TangairUsb2CanNode::jointToHardwareKd(size_t motor_index, float joint_kd) const
{
  const float ratio = static_cast<float>(joint_reduction_ratios_[motor_index]);
  return joint_kd / (ratio * ratio);
}

}  // namespace usb2can_ros
