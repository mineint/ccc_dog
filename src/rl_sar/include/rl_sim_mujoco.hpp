/*
 * Copyright (c) 2024-2025 Ziqi Fan
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef RL_SIM_HPP
#define RL_SIM_HPP

// #define PLOT
// #define CSV_LOGGER

#include "rl_sdk.hpp"
#include "observation_buffer.hpp"
#include "inference_runtime.hpp"
#include "loop.hpp"
#include "fsm_all.hpp"
#include "gamepad_mapping.hpp"
#include "stm32_rc_ros/stm32_rc_serial.hpp"

#include <csignal>
#include <vector>
#include <string>
#include <cstdlib>
#include <unistd.h>
#include <sys/wait.h>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <memory>
#include <mutex>

#ifdef RL_SAR_MUJOCO_USE_ROS2
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose2_d.hpp>
#endif

#include <mujoco/mujoco.h>
#include "joystick.hh"
#include "mujoco_utils.hpp"

#include "matplotlibcpp.h"
namespace plt = matplotlibcpp;

class Button
{
public:
    Button() {}

    void update(bool state)
    {
        on_press = state ? state != pressed : false;
        on_release = state ? false : state != pressed;
        pressed = state;
    }

    bool pressed = false;
    bool on_press = false;
    bool on_release = false;
};

class RL_Sim : public RL
{
public:
    RL_Sim(int argc, char **argv);
    ~RL_Sim();

    std::unique_ptr<mj::Simulate> sim;
    static RL_Sim* instance;

#ifdef RL_SAR_MUJOCO_USE_ROS2
    std::shared_ptr<rclcpp::Node> ros2_node;
#endif

private:
    // rl functions
    std::vector<float> Forward() override;
    void GetState(RobotState<float> *state) override;
    void SetCommand(const RobotCommand<float> *command) override;
    void RunModel();
    void RobotControl();

    // loop
    std::shared_ptr<LoopFunc> loop_keyboard;
    std::shared_ptr<LoopFunc> loop_joystick;
    std::shared_ptr<LoopFunc> loop_stm32_rc;
    std::shared_ptr<LoopFunc> loop_ros_spin;
    std::shared_ptr<LoopFunc> loop_pose_bridge;
    std::shared_ptr<LoopFunc> loop_control;
    std::shared_ptr<LoopFunc> loop_rl;
    std::shared_ptr<LoopFunc> loop_plot;

    // plot
    const int plot_size = 100;
    std::vector<int> plot_t;
    std::vector<std::vector<float>> plot_real_joint_pos, plot_target_joint_pos;
    void Plot();
    bool CheckMdogAttitudeProtection();
    bool mdog_attitude_protect_enabled_ = true;
    double mdog_attitude_protect_limit_deg_ = 75.0;

    // MuJoCo 直接读取 /dev/input/js0，也复用同一套按钮语义映射。
    GamepadMapping gamepad_mapping = GetGamepadMappingFromEnv();

    // mujoco
    mjData *mj_data;
    mjModel *mj_model;
    std::string scene_name;

    // joystick
    std::unique_ptr<Joystick> sys_js;
    JoystickEvent sys_js_event;

    Button sys_js_button[20];
    int sys_js_axis[10] = {0};
    bool sys_js_active = false;
    float axis_deadzone = 0.05f;
    int sys_js_max_value = (1 << (16 - 1));
    void SetupSysJoystick(const std::string& device, int bits);
    void GetSysJoystick();

    // STM32 RC can optionally override joystick input in MuJoCo, using the
    // same channel/switch semantics as hdog real deployment.
    stm32_rc_ros::Stm32RcSerial stm32_rc_serial_;
    mutable std::mutex stm32_rc_mutex_;
    bool use_stm32_rc_ = false;
    bool print_stm32_rc_state_ = false;
    bool stm32_rc_packet_received_ = false;
    bool stm32_rc_control_active_ = false;
    double stm32_rc_timeout_sec_ = 0.25;
    double stm32_rc_channel_center_ = 50.0;
    double stm32_rc_channel_range_ = 50.0;
    int stm32_rc_control_x_channel_ = 3;
    int stm32_rc_control_y_channel_ = 4;
    int stm32_rc_control_yaw_channel_ = 1;
    double stm32_rc_scale_x_ = 0.8;
    double stm32_rc_scale_y_ = 0.5;
    double stm32_rc_scale_yaw_ = 1.5;
    bool stm32_rc_invert_x_ = false;
    bool stm32_rc_invert_y_ = true;
    bool stm32_rc_invert_yaw_ = true;
    int stm32_rc_s2_passive_ = 1;
    int stm32_rc_s2_stand_ = 0;
    int stm32_rc_s2_policy_ = 3;
    int stm32_rc_s3_getdown_ = 0;
    int stm32_rc_s3_getup_ = 1;
    bool stm32_rc_stale_sets_passive_ = false;
    void SetupStm32Rc();
    void PollStm32Rc();
    void UpdateControlFromStm32Rc(bool update_discrete_events);

#ifdef RL_SAR_MUJOCO_USE_ROS2
    geometry_msgs::msg::Twist cmd_vel_;
    std::mutex ros_cmd_mutex_;
    bool use_external_cmd_vel_ = false;
    bool publish_pose2d_ = false;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_subscriber_;
    rclcpp::Publisher<geometry_msgs::msg::Pose2D>::SharedPtr pose2d_publisher_;
    void SetupRos2Bridge();
    void SpinRos2Once();
    void PublishPose2D();
    void CmdvelCallback(const geometry_msgs::msg::Twist::SharedPtr msg);
#endif

    // others
    std::string gazebo_model_name;
    std::map<std::string, float> joint_positions;
    std::map<std::string, float> joint_velocities;
    std::map<std::string, float> joint_efforts;
    void StartJointController(const std::string& ros_namespace, const std::vector<std::string>& names);
};

#endif // RL_SIM_HPP
