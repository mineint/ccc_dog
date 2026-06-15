/*
 * Copyright (c) 2024-2025 Ziqi Fan
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef RL_REAL_MDOG_HPP
#define RL_REAL_MDOG_HPP

// #define PLOT
// #define CSV_LOGGER

#include "rl_sdk.hpp"
#include "observation_buffer.hpp"
#include "inference_runtime.hpp"
#include "loop.hpp"
#include "fsm_mdog.hpp"

#include <array>
#include <csignal>
#include <chrono>
#include <mutex>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <stm32_rc_ros/msg/rc_state.hpp>
#include <usb2can_ros/msg/motor_command.hpp>
#include <usb2can_ros/msg/motor_state.hpp>

#include "matplotlibcpp.h"
namespace plt = matplotlibcpp;

class RL_Real : public RL
{
public:
    RL_Real(int argc, char **argv);
    ~RL_Real();

    // 暴露给 main() 使用，便于在桥接对象外部统一 spin ROS2 executor。
    std::shared_ptr<rclcpp::Node> ros2_node;

private:
    // RL 桥接层核心接口。
    // GetState/SetCommand 负责把 ROS2 驱动话题适配成 rl_sar 内部统一使用的
    // RobotState / RobotCommand 接口，其余控制逻辑基本不关心底层驱动来自哪里。
    std::vector<float> Forward() override;
    void GetState(RobotState<float> *state) override;
    void SetCommand(const RobotCommand<float> *command) override;
    void RunModel();
    void RobotControl();
    bool CheckAttitudeProtection();

    // 真机部署时使用三条周期循环：
    // 1. 键盘循环：本地调试/FSM 输入；
    // 2. 控制循环：读取状态机输出并下发关节命令；
    // 3. RL 循环：组装观测并执行策略推理。
    std::shared_ptr<LoopFunc> loop_keyboard;
    std::shared_ptr<LoopFunc> loop_control;
    std::shared_ptr<LoopFunc> loop_rl;
    std::shared_ptr<LoopFunc> loop_plot;

    // 可选在线绘图缓存，用于调试时对比“真实关节位置”和“策略目标关节位置”。
    const int plot_size = 100;
    std::vector<int> plot_t;
    std::vector<std::vector<float>> plot_real_joint_pos, plot_target_joint_pos;
    void Plot();

    // ROS2 最新消息缓存。
    // 回调函数只负责更新最新一帧数据，真正的控制/推理循环统一读取这里的缓存，
    // 避免在回调中做重活，也避免主循环阻塞等待 ROS 话题。
    geometry_msgs::msg::Twist cmd_vel;
    sensor_msgs::msg::Imu imu_msg_;
    stm32_rc_ros::msg::RcState rc_msg_;
    usb2can_ros::msg::MotorState motor_state_msg_;
    usb2can_ros::msg::MotorCommand motor_command_msg_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_subscriber;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscriber;
    rclcpp::Subscription<stm32_rc_ros::msg::RcState>::SharedPtr rc_subscriber;
    rclcpp::Subscription<usb2can_ros::msg::MotorState>::SharedPtr motor_state_subscriber;
    rclcpp::Publisher<usb2can_ros::msg::MotorCommand>::SharedPtr motor_command_publisher;
    void CmdvelCallback(const geometry_msgs::msg::Twist::SharedPtr msg);
    void ImuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);
    void RcCallback(const stm32_rc_ros::msg::RcState::SharedPtr msg);
    void MotorStateCallback(const usb2can_ros::msg::MotorState::SharedPtr msg);
    void UpdateControlFromRc(bool update_discrete_events);
    float GetRcChannelValue(size_t channel, bool invert) const;
    bool RcSwitchEquals(size_t switch_index, int expected) const;
    // 在状态送入策略前，对 IMU 安装偏差做固定补偿。
    // 当前实现只补偿 yaw；如果后面存在 roll/pitch 安装偏差，需要继续扩展。
    std::vector<float> ApplyImuYawCorrectionToQuat(const std::vector<float> &raw_quat) const;
    std::vector<float> ApplyImuYawCorrectionToGyro(const std::vector<float> &raw_gyro) const;

    // ROS2 回调线程与控制/推理循环之间共享的数据。
    std::mutex state_mutex_;
    bool imu_received_ = false;
    bool rc_received_ = false;
    bool motor_state_received_ = false;
    std::string imu_topic_;
    std::string rc_topic_;
    std::string motor_state_topic_;
    std::string motor_command_topic_;
    bool print_corrected_imu_ = false;
    bool print_gravity_observation_ = true;
    bool use_rc_input_ = true;
    bool auto_navigation_mode_ = false;
    bool attitude_protect_enabled_ = true;
    double attitude_protect_limit_deg_ = 75.0;
    bool print_rc_state_ = false;
    std::chrono::steady_clock::time_point last_gravity_print_time_ = std::chrono::steady_clock::time_point::min();
    std::chrono::steady_clock::time_point last_rc_receive_time_ = std::chrono::steady_clock::time_point::min();
    double rc_timeout_sec_ = 0.25;
    bool rc_require_fresh_ = true;
    bool rc_stale_sets_passive_ = false;
    double rc_channel_center_ = 50.0;
    double rc_channel_range_ = 50.0;
    int rc_control_x_channel_ = 3;
    int rc_control_y_channel_ = 4;
    int rc_control_yaw_channel_ = 1;
    double rc_scale_x_ = 1.0;
    double rc_scale_y_ = 1.0;
    double rc_scale_yaw_ = 1.0;
    bool rc_invert_x_ = false;
    bool rc_invert_y_ = true;
    bool rc_invert_yaw_ = true;
    int rc_s2_passive_ = 1;
    int rc_s2_stand_ = 0;
    int rc_s2_policy_ = 3;
    int rc_s3_getdown_ = 0;
    int rc_s3_getup_ = 1;
    // 正值表示：在构造观测前，将 IMU 坐标系绕机器人 yaw 轴额外旋转 +deg，
    // 使 IMU 坐标系与机身坐标系对齐。
    double imu_yaw_correction_deg_ = 0.0;
    std::vector<float> imu_yaw_correction_quat_ = {1.0f, 0.0f, 0.0f, 0.0f};
    std::vector<float> imu_yaw_correction_inv_quat_ = {1.0f, 0.0f, 0.0f, 0.0f};
    // 策略关节索引 -> 驱动关节索引 的映射。
    // 策略侧顺序必须与 policy/mdog/base.yaml 保持一致：
    // LF, RF, LB, RB，每条腿内部依次为 hip / knee / ankle。
    std::vector<int> policy_to_driver_indices_;
    std::vector<int> SanitizeJointMapping(const std::vector<int64_t> &mapping) const;
};

#endif // RL_REAL_MDOG_HPP
