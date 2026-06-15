/*
 * Copyright (c) 2024-2025 Ziqi Fan
 * SPDX-License-Identifier: Apache-2.0
 */

#include "rl_real_mdog.hpp"

namespace
{
// 避免在多个位置重复手写角度转弧度常数。
constexpr float kDegreesToRadians = 0.01745329251994329577f;
constexpr size_t kRcSwitchS2Index = 2;
constexpr size_t kRcSwitchS3Index = 3;

float NormalizeRcChannelValue(uint16_t raw, double center, double range, bool invert)
{
    const double safe_range = std::max(1e-6, range);
    double value = (static_cast<double>(raw) - center) / safe_range;
    value = std::clamp(value, -1.0, 1.0);
    if (invert)
    {
        value = -value;
    }
    return static_cast<float>(value);
}
}

RL_Real::RL_Real(int argc, char **argv)
{
    ros2_node = std::make_shared<rclcpp::Node>("rl_real_mdog_node");

    // 这里声明的参数决定了 mdog 真机部署链路怎么接 ROS2：
    // - imu_topic: IMU 数据来源
    // - motor_state_topic / motor_command_topic: 电机状态与命令话题
    // - imu_yaw_correction_deg: IMU 安装朝向相对机身的固定 yaw 偏差
    this->imu_topic_ = ros2_node->declare_parameter<std::string>("imu_topic", "/imu");
    this->use_rc_input_ = ros2_node->declare_parameter<bool>("use_rc_input", true);
    this->auto_navigation_mode_ = ros2_node->declare_parameter<bool>("auto_navigation_mode", false);
    this->attitude_protect_enabled_ = ros2_node->declare_parameter<bool>("attitude_protect_enabled", true);
    this->attitude_protect_limit_deg_ = ros2_node->declare_parameter<double>("attitude_protect_limit_deg", 75.0);
    this->rc_topic_ = ros2_node->declare_parameter<std::string>("rc_topic", "/rc/raw");
    this->rc_timeout_sec_ = ros2_node->declare_parameter<double>("rc_timeout_sec", 0.25);
    this->rc_require_fresh_ = ros2_node->declare_parameter<bool>("rc_require_fresh", true);
    this->rc_stale_sets_passive_ = ros2_node->declare_parameter<bool>("rc_stale_sets_passive", false);
    this->print_rc_state_ = ros2_node->declare_parameter<bool>("print_rc_state", false);
    this->rc_channel_center_ = ros2_node->declare_parameter<double>("rc_channel_center", 50.0);
    this->rc_channel_range_ = ros2_node->declare_parameter<double>("rc_channel_range", 50.0);
    this->rc_control_x_channel_ = ros2_node->declare_parameter<int>("rc_control_x_channel", 3);
    this->rc_control_y_channel_ = ros2_node->declare_parameter<int>("rc_control_y_channel", 4);
    this->rc_control_yaw_channel_ = ros2_node->declare_parameter<int>("rc_control_yaw_channel", 1);
    this->rc_scale_x_ = ros2_node->declare_parameter<double>("rc_scale_x", 1.0);
    this->rc_scale_y_ = ros2_node->declare_parameter<double>("rc_scale_y", 1.0);
    this->rc_scale_yaw_ = ros2_node->declare_parameter<double>("rc_scale_yaw", 1.0);
    this->rc_invert_x_ = ros2_node->declare_parameter<bool>("rc_invert_x", false);
    this->rc_invert_y_ = ros2_node->declare_parameter<bool>("rc_invert_y", true);
    this->rc_invert_yaw_ = ros2_node->declare_parameter<bool>("rc_invert_yaw", true);
    this->rc_s2_passive_ = ros2_node->declare_parameter<int>("rc_s2_passive", 1);
    this->rc_s2_stand_ = ros2_node->declare_parameter<int>("rc_s2_stand", 0);
    this->rc_s2_policy_ = ros2_node->declare_parameter<int>("rc_s2_policy", 3);
    this->rc_s3_getdown_ = ros2_node->declare_parameter<int>("rc_s3_getdown", 0);
    this->rc_s3_getup_ = ros2_node->declare_parameter<int>("rc_s3_getup", 1);
    this->motor_state_topic_ = ros2_node->declare_parameter<std::string>("motor_state_topic", "/motor_state");
    this->motor_command_topic_ = ros2_node->declare_parameter<std::string>("motor_command_topic", "/motor_command");
    this->print_corrected_imu_ = ros2_node->declare_parameter<bool>("print_corrected_imu", false);
    this->print_gravity_observation_ = ros2_node->declare_parameter<bool>("print_gravity_observation", true);
    this->imu_yaw_correction_deg_ = ros2_node->declare_parameter<double>("imu_yaw_correction_deg", 0.0);
    // policy_to_driver_indices 描述“策略内部关节顺序”和“底层驱动关节顺序”的对应关系。
    // 如果策略输出顺序与驱动收发顺序不同，必须在这里重排；否则策略会把命令发到错误关节。
    // 当前 mdog 真机部署链路按和 hdog 一样的假设处理：
    // 策略顺序与驱动发布/接收顺序一致，因此默认使用单位映射。
    const auto policy_to_driver_param = ros2_node->declare_parameter<std::vector<int64_t>>(
        "policy_to_driver_indices",
        std::vector<int64_t>{0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11});
    this->policy_to_driver_indices_ = this->SanitizeJointMapping(
        policy_to_driver_param);
    // 预先把 yaw 补偿转成四元数，运行期直接复用，避免每次 GetState 都重复构造。
    const float imu_yaw_correction_rad = static_cast<float>(this->imu_yaw_correction_deg_) * kDegreesToRadians;
    this->imu_yaw_correction_quat_ = QuaternionFromAxisAngle({0.0f, 0.0f, 1.0f}, imu_yaw_correction_rad);
    this->imu_yaw_correction_inv_quat_ = QuaternionConjugate(this->imu_yaw_correction_quat_);

    // /cmd_vel 只在 navigation_mode 打开后参与命令输入；否则主要靠键盘/手柄/FSM。
    this->cmd_vel_subscriber = ros2_node->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", rclcpp::SystemDefaultsQoS(),
        [this](const geometry_msgs::msg::Twist::SharedPtr msg) { this->CmdvelCallback(msg); });

    this->imu_subscriber = ros2_node->create_subscription<sensor_msgs::msg::Imu>(
        this->imu_topic_, rclcpp::SystemDefaultsQoS(),
        [this](const sensor_msgs::msg::Imu::SharedPtr msg) { this->ImuCallback(msg); });

    this->rc_subscriber = ros2_node->create_subscription<stm32_rc_ros::msg::RcState>(
        this->rc_topic_, rclcpp::SensorDataQoS(),
        [this](const stm32_rc_ros::msg::RcState::SharedPtr msg) { this->RcCallback(msg); });

    this->motor_state_subscriber = ros2_node->create_subscription<usb2can_ros::msg::MotorState>(
        this->motor_state_topic_, rclcpp::SystemDefaultsQoS(),
        [this](const usb2can_ros::msg::MotorState::SharedPtr msg) { this->MotorStateCallback(msg); });

    this->motor_command_publisher = ros2_node->create_publisher<usb2can_ros::msg::MotorCommand>(
        this->motor_command_topic_, rclcpp::SystemDefaultsQoS());

    this->ang_vel_axis = "body";
    this->robot_name = "mdog";
    this->ReadYaml(this->robot_name, "base.yaml");

    // mdog 的状态机逻辑仍复用 rl_sar 原本的 FSM 框架，这里只负责注册并实例化。
    if (FSMManager::GetInstance().IsTypeSupported(this->robot_name))
    {
        auto fsm_ptr = FSMManager::GetInstance().CreateFSM(this->robot_name, this);
        if (fsm_ptr)
        {
            this->fsm = *fsm_ptr;
        }
    }
    else
    {
        std::cout << LOGGER::ERROR << "[FSM] No FSM registered for robot: " << this->robot_name << std::endl;
    }

    this->InitJointNum(this->params.Get<int>("num_of_dofs"));
    this->InitOutputs();
    this->InitControl();
    if (this->auto_navigation_mode_)
    {
        this->control.navigation_mode = true;
    }

    // 控制链路与策略链路分开跑：
    // - loop_control 更关注实时性，持续读取当前状态并下发命令；
    // - loop_rl 按 decimation 后的频率执行一次策略推理。
    this->loop_keyboard = std::make_shared<LoopFunc>("loop_keyboard", 0.05, std::bind(&RL_Real::KeyboardInterface, this));
    this->loop_control = std::make_shared<LoopFunc>("loop_control", this->params.Get<float>("dt"), std::bind(&RL_Real::RobotControl, this));
    this->loop_rl = std::make_shared<LoopFunc>("loop_rl", this->params.Get<float>("dt") * this->params.Get<int>("decimation"), std::bind(&RL_Real::RunModel, this));
    this->loop_keyboard->start();
    this->loop_control->start();
    this->loop_rl->start();

#ifdef PLOT
    this->plot_t = std::vector<int>(this->plot_size, 0);
    this->plot_real_joint_pos.resize(this->params.Get<int>("num_of_dofs"));
    this->plot_target_joint_pos.resize(this->params.Get<int>("num_of_dofs"));
    for (auto &vector : this->plot_real_joint_pos) { vector = std::vector<float>(this->plot_size, 0); }
    for (auto &vector : this->plot_target_joint_pos) { vector = std::vector<float>(this->plot_size, 0); }
    this->loop_plot = std::make_shared<LoopFunc>("loop_plot", 0.002, std::bind(&RL_Real::Plot, this));
    this->loop_plot->start();
#endif
#ifdef CSV_LOGGER
    this->CSVInit(this->robot_name);
#endif

    RCLCPP_INFO(
        ros2_node->get_logger(),
        "RL_Real mdog bridge ready. IMU topic: %s, RC topic: %s, motor state topic: %s, motor command topic: %s, use_rc_input: %s, imu_yaw_correction_deg: %.1f",
        this->imu_topic_.c_str(),
        this->rc_topic_.c_str(),
        this->motor_state_topic_.c_str(),
        this->motor_command_topic_.c_str(),
        this->use_rc_input_ ? "true" : "false",
        this->imu_yaw_correction_deg_);
}

RL_Real::~RL_Real()
{
    this->loop_keyboard->shutdown();
    this->loop_control->shutdown();
    this->loop_rl->shutdown();
#ifdef PLOT
    this->loop_plot->shutdown();
#endif
    std::cout << LOGGER::INFO << "RL_Real exit" << std::endl;
}

std::vector<int> RL_Real::SanitizeJointMapping(const std::vector<int64_t> &mapping) const
{
    // 兜底映射：当外部参数非法时，回退到当前项目约定好的默认顺序。
    // 这里做两件事：
    // 1. 长度必须正确；
    // 2. 每个索引必须唯一且落在合法范围内。
    const std::vector<int> default_mapping = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11};
    if (mapping.size() != default_mapping.size())
    {
        return default_mapping;
    }

    std::array<bool, 12> seen{};
    std::vector<int> sanitized_mapping;
    sanitized_mapping.reserve(mapping.size());
    for (int64_t raw_index : mapping)
    {
        const int index = static_cast<int>(raw_index);
        if (index < 0 || index >= static_cast<int>(default_mapping.size()) || seen[index])
        {
            return default_mapping;
        }
        seen[index] = true;
        sanitized_mapping.push_back(index);
    }
    return sanitized_mapping;
}

std::vector<float> RL_Real::ApplyImuYawCorrectionToQuat(const std::vector<float> &raw_quat) const
{
    // raw_quat 表示“IMU 当前测得的姿态”，这里右乘一个固定 yaw 补偿，
    // 把 IMU 坐标系旋回到策略期望的机身坐标系下。
    return QuaternionNormalize(QuaternionMultiply(raw_quat, this->imu_yaw_correction_quat_));
}

std::vector<float> RL_Real::ApplyImuYawCorrectionToGyro(const std::vector<float> &raw_gyro) const
{
    // 角速度是向量，不是姿态，因此用 q^-1 * v * q 的形式做坐标系旋转。
    const std::vector<float> gyro_quat = {0.0f, raw_gyro[0], raw_gyro[1], raw_gyro[2]};
    const std::vector<float> corrected_gyro_quat = QuaternionMultiply(
        QuaternionMultiply(this->imu_yaw_correction_inv_quat_, gyro_quat),
        this->imu_yaw_correction_quat_);
    return {corrected_gyro_quat[1], corrected_gyro_quat[2], corrected_gyro_quat[3]};
}

void RL_Real::GetState(RobotState<float> *state)
{
    std::lock_guard<std::mutex> lock(this->state_mutex_);

    // 先读取 IMU 原始姿态，再按安装偏差做固定补偿后送给策略。
    const std::vector<float> corrected_quat = this->ApplyImuYawCorrectionToQuat({
        static_cast<float>(this->imu_msg_.orientation.w),
        static_cast<float>(this->imu_msg_.orientation.x),
        static_cast<float>(this->imu_msg_.orientation.y),
        static_cast<float>(this->imu_msg_.orientation.z),
    });
    state->imu.quaternion[0] = corrected_quat[0];
    state->imu.quaternion[1] = corrected_quat[1];
    state->imu.quaternion[2] = corrected_quat[2];
    state->imu.quaternion[3] = corrected_quat[3];

    // 陀螺仪也必须使用同一套坐标补偿，否则姿态和角速度会不在同一个坐标系下。
    const std::vector<float> corrected_gyro = this->ApplyImuYawCorrectionToGyro({
        static_cast<float>(this->imu_msg_.angular_velocity.x),
        static_cast<float>(this->imu_msg_.angular_velocity.y),
        static_cast<float>(this->imu_msg_.angular_velocity.z),
    });
    state->imu.gyroscope[0] = corrected_gyro[0];
    state->imu.gyroscope[1] = corrected_gyro[1];
    state->imu.gyroscope[2] = corrected_gyro[2];

    if (this->print_corrected_imu_)
    {
        const std::vector<float> corrected_euler = QuaternionToEuler(corrected_quat);
        constexpr float kRadiansToDegrees = 57.29577951308232f;
        RCLCPP_INFO_THROTTLE(
            this->ros2_node->get_logger(),
            *this->ros2_node->get_clock(),
            500,
            "Corrected IMU | rpy(deg)=[%.2f, %.2f, %.2f] gyro(rad/s)=[%.3f, %.3f, %.3f] quat[wxyz]=[%.4f, %.4f, %.4f, %.4f]",
            corrected_euler[0] * kRadiansToDegrees,
            corrected_euler[1] * kRadiansToDegrees,
            corrected_euler[2] * kRadiansToDegrees,
            corrected_gyro[0],
            corrected_gyro[1],
            corrected_gyro[2],
            corrected_quat[0],
            corrected_quat[1],
            corrected_quat[2],
            corrected_quat[3]);
    }

    // 电机状态需要从“驱动顺序”重排回“策略顺序”，这样 obs.dof_pos / obs.dof_vel
    // 才会和 policy/mdog 下的模型训练顺序一致。
    for (int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i)
    {
        const int driver_index = this->policy_to_driver_indices_[i];
        state->motor_state.q[i] = this->motor_state_msg_.position[driver_index];
        state->motor_state.dq[i] = this->motor_state_msg_.velocity[driver_index];
        state->motor_state.tau_est[i] = this->motor_state_msg_.torque[driver_index];
    }
}

float RL_Real::GetRcChannelValue(size_t channel, bool invert) const
{
    if (channel == 0 || channel > this->rc_msg_.channels.size())
    {
        return 0.0f;
    }
    return NormalizeRcChannelValue(
        this->rc_msg_.channels[channel - 1],
        this->rc_channel_center_,
        this->rc_channel_range_,
        invert);
}

bool RL_Real::RcSwitchEquals(size_t switch_index, int expected) const
{
    if (expected < 0 || switch_index == 0 || switch_index > this->rc_msg_.switches.size())
    {
        return false;
    }
    return this->rc_msg_.switches[switch_index - 1] == static_cast<uint8_t>(expected);
}

void RL_Real::UpdateControlFromRc(bool update_discrete_events)
{
    if (!this->use_rc_input_)
    {
        return;
    }

    bool rc_usable = false;
    float control_x = 0.0f;
    float control_y = 0.0f;
    float control_yaw = 0.0f;
    bool passive = false;
    bool getup = false;
    bool getdown = false;
    bool policy = false;

    {
        std::lock_guard<std::mutex> lock(this->state_mutex_);

        if (this->rc_received_)
        {
            const bool local_timeout =
                this->rc_timeout_sec_ > 0.0 &&
                this->last_rc_receive_time_ != std::chrono::steady_clock::time_point::min() &&
                std::chrono::steady_clock::now() - this->last_rc_receive_time_ >
                    std::chrono::duration<double>(this->rc_timeout_sec_);
            rc_usable = !local_timeout && (!this->rc_require_fresh_ || this->rc_msg_.fresh);

            if (rc_usable)
            {
                control_x = this->GetRcChannelValue(this->rc_control_x_channel_, this->rc_invert_x_);
                control_y = this->GetRcChannelValue(this->rc_control_y_channel_, this->rc_invert_y_);
                control_yaw = this->GetRcChannelValue(this->rc_control_yaw_channel_, this->rc_invert_yaw_);
                control_x = static_cast<float>(control_x * this->rc_scale_x_);
                control_y = static_cast<float>(control_y * this->rc_scale_y_);
                control_yaw = static_cast<float>(control_yaw * this->rc_scale_yaw_);
                passive = this->RcSwitchEquals(kRcSwitchS2Index, this->rc_s2_passive_);
                getup =
                    this->RcSwitchEquals(kRcSwitchS2Index, this->rc_s2_stand_) &&
                    this->RcSwitchEquals(kRcSwitchS3Index, this->rc_s3_getup_);
                getdown =
                    this->RcSwitchEquals(kRcSwitchS2Index, this->rc_s2_stand_) &&
                    this->RcSwitchEquals(kRcSwitchS3Index, this->rc_s3_getdown_);
                policy = this->RcSwitchEquals(kRcSwitchS2Index, this->rc_s2_policy_);
            }
        }
    }

    this->control.x = control_x;
    this->control.y = control_y;
    this->control.yaw = control_yaw;

    if (update_discrete_events)
    {
        if (rc_usable)
        {
            if (passive)
            {
                this->control.SetGamepad(Input::Gamepad::LB_X);
            }
            else if (getup)
            {
                this->control.SetGamepad(Input::Gamepad::A);
            }
            else if (getdown)
            {
                this->control.SetGamepad(Input::Gamepad::B);
            }
            else if (policy)
            {
                this->control.SetGamepad(Input::Gamepad::RB_DPadUp);
            }
        }
        else if (this->rc_stale_sets_passive_)
        {
            this->control.SetGamepad(Input::Gamepad::LB_X);
        }
    }

    if (this->print_rc_state_)
    {
        RCLCPP_INFO_THROTTLE(
            this->ros2_node->get_logger(),
            *this->ros2_node->get_clock(),
            500,
            "RC control | usable=%s x=%.3f y=%.3f yaw=%.3f",
            rc_usable ? "true" : "false",
            this->control.x,
            this->control.y,
            this->control.yaw);
    }
}

void RL_Real::SetCommand(const RobotCommand<float> *command)
{
    usb2can_ros::msg::MotorCommand msg;
    msg.header.stamp = ros2_node->now();
    msg.header.frame_id = "base_link";

    // 下发时做相反方向的重排：把策略顺序的输出重新写回到底层驱动顺序。
    for (int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i)
    {
        const int driver_index = this->policy_to_driver_indices_[i];
        msg.position[driver_index] = command->motor_command.q[i];
        msg.velocity[driver_index] = command->motor_command.dq[i];
        msg.torque[driver_index] = command->motor_command.tau[i];
        msg.kp[driver_index] = command->motor_command.kp[i];
        msg.kd[driver_index] = command->motor_command.kd[i];
    }

    {
        std::lock_guard<std::mutex> lock(this->state_mutex_);
        this->motor_command_msg_ = msg;
    }

    this->motor_command_publisher->publish(msg);
}

void RL_Real::RobotControl()
{
    if (!this->imu_received_ || !this->motor_state_received_)
    {
        // 真机控制前必须同时等到 IMU 与关节状态，否则策略/FSM 读到的状态是不完整的。
        RCLCPP_WARN_THROTTLE(
            this->ros2_node->get_logger(), *this->ros2_node->get_clock(), 2000,
            "Waiting for IMU and motor state messages before running mdog sim2real control.");
        return;
    }

    this->GetState(&this->robot_state);
    this->UpdateControlFromRc(true);
    this->CheckAttitudeProtection();

    if (this->print_gravity_observation_)
    {
        // 这里直接用“当前真机状态里的姿态”计算策略实际会看到的 gravity_vec，
        // 这样即使还没进入 RL 状态，也能先核对 IMU 方向是否已经对齐。
        // 注意：obs.gravity_vec 只有在 InitRL() 后才会被 rl_sdk 初始化。
        // 因此在 passive/getup 阶段要先回退到固定世界重力 [0, 0, -1]，
        // 否则会因为空向量参与旋转计算而触发段错误。
        const std::vector<float> gravity_world =
            this->obs.gravity_vec.size() == 3 ? this->obs.gravity_vec : std::vector<float>{0.0f, 0.0f, -1.0f};
        const auto gravity_obs = QuatRotateInverse(this->robot_state.imu.quaternion, gravity_world);
        const auto now = std::chrono::steady_clock::now();
        if (this->last_gravity_print_time_ == std::chrono::steady_clock::time_point::min() ||
            now - this->last_gravity_print_time_ >= std::chrono::milliseconds(500))
        {
            this->last_gravity_print_time_ = now;
            RCLCPP_INFO(
                this->ros2_node->get_logger(),
                "Real gravity_vec obs: [%.4f, %.4f, %.4f]",
                gravity_obs[0], gravity_obs[1], gravity_obs[2]);
        }
    }

    // StateController 会运行 FSM，并把结果写入 robot_command。
    this->StateController(&this->robot_state, &this->robot_command);

    // 键盘接口仍可用于离散调试命令，但遥控通道应始终回到 STM32 当前值。
    this->UpdateControlFromRc(false);

    // 当前周期的人工输入消费完成后清空，避免按键残留导致命令持续叠加。
    this->control.ClearInput();

    this->SetCommand(&this->robot_command);
}

bool RL_Real::CheckAttitudeProtection()
{
    if (!this->attitude_protect_enabled_)
    {
        return false;
    }

    const std::vector<float> rotation_matrix = QuaternionToRotationMatrix(this->robot_state.imu.quaternion);
    constexpr double kRadiansToDegrees = 57.29577951308232;
    const double body_z_dot_world_z = std::clamp(static_cast<double>(rotation_matrix[8]), -1.0, 1.0);
    const double tilt_deg = std::acos(body_z_dot_world_z) * kRadiansToDegrees;

    if (tilt_deg <= this->attitude_protect_limit_deg_)
    {
        return false;
    }

    this->control.x = 0.0f;
    this->control.y = 0.0f;
    this->control.yaw = 0.0f;
    this->control.navigation_mode = false;
    this->fsm.RequestStateChange("RLFSMStatePassive");
    return true;
}

void RL_Real::RunModel()
{
    if (!this->imu_received_ || !this->motor_state_received_)
    {
        return;
    }

    if (this->rl_init_done)
    {
        this->episode_length_buf += 1;
        this->obs.ang_vel = this->robot_state.imu.gyroscope;
        this->obs.commands = {this->control.x, this->control.y, this->control.yaw};
        // 打开 navigation_mode 后，速度命令改为外部 /cmd_vel 驱动，便于和 ROS 导航栈对接。
        if (this->control.navigation_mode)
        {
            this->obs.commands = {(float)this->cmd_vel.linear.x, (float)this->cmd_vel.linear.y, (float)this->cmd_vel.angular.z};
        }
        this->obs.base_quat = this->robot_state.imu.quaternion;
        this->obs.dof_pos = this->robot_state.motor_state.q;
        this->obs.dof_vel = this->robot_state.motor_state.dq;

        this->obs.actions = this->Forward();
        this->ComputeOutput(this->obs.actions, this->output_dof_pos, this->output_dof_vel, this->output_dof_tau);

        if (!this->output_dof_pos.empty())
        {
            output_dof_pos_queue.push(this->output_dof_pos);
        }
        if (!this->output_dof_vel.empty())
        {
            output_dof_vel_queue.push(this->output_dof_vel);
        }
        if (!this->output_dof_tau.empty())
        {
            output_dof_tau_queue.push(this->output_dof_tau);
        }

#ifdef CSV_LOGGER
        std::vector<float> tau_est = this->robot_state.motor_state.tau_est;
        this->CSVLogger(this->output_dof_tau, tau_est, this->obs.dof_pos, this->output_dof_pos, this->obs.dof_vel);
#endif
    }
}

std::vector<float> RL_Real::Forward()
{
    std::unique_lock<std::mutex> lock(this->model_mutex, std::try_to_lock);

    if (!lock.owns_lock())
    {
        // 若模型正在被重载/初始化，就沿用上一帧动作，避免此刻阻塞控制链路。
        std::cout << LOGGER::WARNING << "Model is being reinitialized, using previous actions" << std::endl;
        return this->obs.actions;
    }

    std::vector<float> clamped_obs = this->ComputeObservation();

    std::vector<float> actions;
    // 若策略训练时启用了观测历史，这里按配置把多帧观测拼起来再送入模型。
    if (!this->params.Get<std::vector<int>>("observations_history").empty())
    {
        this->history_obs_buf.insert(clamped_obs);
        this->history_obs = this->history_obs_buf.get_obs_vec(this->params.Get<std::vector<int>>("observations_history"));
        actions = this->model->forward({this->history_obs});
    }
    else
    {
        actions = this->model->forward({clamped_obs});
    }

    if (!this->params.Get<std::vector<float>>("clip_actions_upper").empty() && !this->params.Get<std::vector<float>>("clip_actions_lower").empty())
    {
        return clamp(actions, this->params.Get<std::vector<float>>("clip_actions_lower"), this->params.Get<std::vector<float>>("clip_actions_upper"));
    }
    return actions;
}

void RL_Real::Plot()
{
    this->plot_t.erase(this->plot_t.begin());
    this->plot_t.push_back(this->motiontime);
    plt::cla();
    plt::clf();
    for (int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i)
    {
        this->plot_real_joint_pos[i].erase(this->plot_real_joint_pos[i].begin());
        this->plot_target_joint_pos[i].erase(this->plot_target_joint_pos[i].begin());
        this->plot_real_joint_pos[i].push_back(this->robot_state.motor_state.q[i]);
        this->plot_target_joint_pos[i].push_back(this->robot_command.motor_command.q[i]);
        plt::subplot(this->params.Get<int>("num_of_dofs"), 1, i + 1);
        plt::named_plot("_real_joint_pos", this->plot_t, this->plot_real_joint_pos[i], "r");
        plt::named_plot("_target_joint_pos", this->plot_t, this->plot_target_joint_pos[i], "b");
        plt::xlim(this->plot_t.front(), this->plot_t.back());
    }
    plt::pause(0.0001);
}

void RL_Real::CmdvelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
    // 这里只缓存最新速度命令，是否使用由 navigation_mode 决定。
    this->cmd_vel = *msg;
}

void RL_Real::ImuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(this->state_mutex_);
    // 回调只保留最新一帧原始 IMU 数据，坐标补偿在 GetState 中统一完成。
    this->imu_msg_ = *msg;
    this->imu_received_ = true;
}

void RL_Real::RcCallback(const stm32_rc_ros::msg::RcState::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(this->state_mutex_);
    this->rc_msg_ = *msg;
    this->rc_received_ = true;
    this->last_rc_receive_time_ = std::chrono::steady_clock::now();
}

void RL_Real::MotorStateCallback(const usb2can_ros::msg::MotorState::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(this->state_mutex_);
    // 与 IMU 相同，控制循环只消费最新一帧驱动状态。
    this->motor_state_msg_ = *msg;
    this->motor_state_received_ = true;
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto rl_sar = std::make_shared<RL_Real>(argc, argv);
    rclcpp::spin(rl_sar->ros2_node);
    rclcpp::shutdown();
    return 0;
}
