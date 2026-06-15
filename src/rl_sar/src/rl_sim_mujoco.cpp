/*
 * Copyright (c) 2024-2025 Ziqi Fan
 * SPDX-License-Identifier: Apache-2.0
 */

#include "rl_sim_mujoco.hpp"

#include <cctype>
#include <cmath>

RL_Sim* RL_Sim::instance = nullptr;

namespace
{
constexpr size_t kRcSwitchS2Index = 2;
constexpr size_t kRcSwitchS3Index = 3;

bool ParseEnvBool(const char *name, bool default_value)
{
    const char *raw_value = std::getenv(name);
    if (raw_value == nullptr)
    {
        return default_value;
    }

    std::string value(raw_value);
    std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });

    if (value == "1" || value == "true" || value == "yes" || value == "on")
    {
        return true;
    }
    if (value == "0" || value == "false" || value == "no" || value == "off")
    {
        return false;
    }
    return default_value;
}

int ParseEnvInt(const char *name, int default_value)
{
    const char *raw_value = std::getenv(name);
    if (raw_value == nullptr)
    {
        return default_value;
    }

    try
    {
        return std::stoi(raw_value);
    }
    catch (const std::exception &)
    {
        return default_value;
    }
}

double ParseEnvDouble(const char *name, double default_value)
{
    const char *raw_value = std::getenv(name);
    if (raw_value == nullptr)
    {
        return default_value;
    }

    try
    {
        return std::stod(raw_value);
    }
    catch (const std::exception &)
    {
        return default_value;
    }
}
}

RL_Sim::RL_Sim(int argc, char **argv)
{
    // Set static instance pointer early for signal handler
    instance = this;

#ifdef RL_SAR_MUJOCO_USE_ROS2
    rclcpp::init(argc, argv);
    this->ros2_node = std::make_shared<rclcpp::Node>("rl_sim_mujoco_bridge_node");
#endif

    if (argc < 3)
    {
        std::cout << LOGGER::ERROR << "Usage: " << argv[0] << " robot_name scene_name" << std::endl;
        throw std::runtime_error("Invalid arguments");
    }
    else
    {
        this->robot_name = argv[1];
        this->scene_name = argv[2];
    }

    this->ang_vel_axis = "body";
    this->mdog_attitude_protect_enabled_ = ParseEnvBool("RL_SAR_MDOG_ATTITUDE_PROTECT", true);
    this->mdog_attitude_protect_limit_deg_ = ParseEnvDouble("RL_SAR_MDOG_ATTITUDE_LIMIT_DEG", 75.0);
    std::cout << LOGGER::INFO << "Gamepad profile: " << this->gamepad_mapping.profile_name
              << " (override with RL_SAR_GAMEPAD_TYPE=xbox|ps3)" << std::endl;

    // now launch mujoco
    std::cout << LOGGER::INFO << "[MuJoCo] Launching..." << std::endl;

    // display an error if running on macOS under Rosetta 2
#if defined(__APPLE__) && defined(__AVX__)
    if (rosetta_error_msg)
    {
        DisplayErrorDialogBox("Rosetta 2 is not supported", rosetta_error_msg);
        std::exit(1);
    }
#endif

    // print version, check compatibility
    std::cout << LOGGER::INFO << "[MuJoCo] Version: " << mj_versionString() << std::endl;
    if (mjVERSION_HEADER != mj_version())
    {
        mju_error("Headers and library have different versions");
    }

    // scan for libraries in the plugin directory to load additional plugins
    scanPluginLibraries();

    mjvCamera cam;
    mjv_defaultCamera(&cam);

    mjvOption opt;
    mjv_defaultOption(&opt);

    mjvPerturb pert;
    mjv_defaultPerturb(&pert);

    // simulate object encapsulates the UI
    sim = std::make_unique<mj::Simulate>(
        std::make_unique<mj::GlfwAdapter>(),
        &cam, &opt, &pert, /* is_passive = */ false);

    std::string filename = std::string(CMAKE_CURRENT_SOURCE_DIR) + "/../rl_sar_zoo/" + this->robot_name + "_description/mjcf/" + this->scene_name + ".xml";

    // start physics thread
    std::thread physicsthreadhandle(&PhysicsThread, sim.get(), filename.c_str());
    physicsthreadhandle.detach();

    while (1)
    {
        if (d)
        {
            std::cout << LOGGER::INFO << "[MuJoCo] Data prepared" << std::endl;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }

    this->mj_model = m;
    this->mj_data = d;
    this->SetupSysJoystick("/dev/input/js0", 16); // 16 bits joystick
    this->SetupStm32Rc();
    this->SetupRos2Bridge();

    // read params from yaml
    this->ReadYaml(this->robot_name, "base.yaml");

    // auto load FSM by robot_name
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

    // init robot
    this->InitJointNum(this->params.Get<int>("num_of_dofs"));
    this->InitOutputs();
    this->InitControl();

    // loop
    this->loop_control = std::make_shared<LoopFunc>("loop_control", this->params.Get<float>("dt"), std::bind(&RL_Sim::RobotControl, this));
    this->loop_rl = std::make_shared<LoopFunc>("loop_rl", this->params.Get<float>("dt") * this->params.Get<int>("decimation"), std::bind(&RL_Sim::RunModel, this));
    this->loop_control->start();
    this->loop_rl->start();

    // keyboard
    this->loop_keyboard = std::make_shared<LoopFunc>("loop_keyboard", 0.05, std::bind(&RL_Sim::KeyboardInterface, this));
    this->loop_keyboard->start();

    // joystick
    this->loop_joystick = std::make_shared<LoopFunc>("loop_joystick", 0.01, std::bind(&RL_Sim::GetSysJoystick, this));
    this->loop_joystick->start();

    if (this->use_stm32_rc_)
    {
        this->loop_stm32_rc = std::make_shared<LoopFunc>("loop_stm32_rc", 0.01, std::bind(&RL_Sim::PollStm32Rc, this));
        this->loop_stm32_rc->start();
    }

#ifdef RL_SAR_MUJOCO_USE_ROS2
    if (this->ros2_node)
    {
        this->loop_ros_spin = std::make_shared<LoopFunc>("loop_ros_spin", 0.01, std::bind(&RL_Sim::SpinRos2Once, this));
        this->loop_ros_spin->start();
        if (this->publish_pose2d_)
        {
            this->loop_pose_bridge = std::make_shared<LoopFunc>("loop_pose_bridge", 0.02, std::bind(&RL_Sim::PublishPose2D, this));
            this->loop_pose_bridge->start();
        }
    }
#endif

#ifdef PLOT
    this->plot_t = std::vector<int>(this->plot_size, 0);
    this->plot_real_joint_pos.resize(this->params.Get<int>("num_of_dofs"));
    this->plot_target_joint_pos.resize(this->params.Get<int>("num_of_dofs"));
    for (auto &vector : this->plot_real_joint_pos) { vector = std::vector<float>(this->plot_size, 0); }
    for (auto &vector : this->plot_target_joint_pos) { vector = std::vector<float>(this->plot_size, 0); }
    this->loop_plot = std::make_shared<LoopFunc>("loop_plot", 0.001, std::bind(&RL_Sim::Plot, this));
    this->loop_plot->start();
#endif
#ifdef CSV_LOGGER
    this->CSVInit(this->robot_name);
#endif

    std::cout << LOGGER::INFO << "RL_Sim start" << std::endl;

    // start simulation UI loop (blocking call)
    sim->RenderLoop();
}

RL_Sim::~RL_Sim()
{
    // Clear static instance pointer
    instance = nullptr;

    this->loop_keyboard->shutdown();
    this->loop_joystick->shutdown();
    if (this->loop_stm32_rc)
    {
        this->loop_stm32_rc->shutdown();
    }
    if (this->loop_ros_spin)
    {
        this->loop_ros_spin->shutdown();
    }
    if (this->loop_pose_bridge)
    {
        this->loop_pose_bridge->shutdown();
    }
    this->loop_control->shutdown();
    this->loop_rl->shutdown();
#ifdef PLOT
    this->loop_plot->shutdown();
#endif
#ifdef RL_SAR_MUJOCO_USE_ROS2
    if (rclcpp::ok())
    {
        rclcpp::shutdown();
    }
#endif
    std::cout << LOGGER::INFO << "RL_Sim exit" << std::endl;
}

void RL_Sim::GetState(RobotState<float> *state)
{
    if (mj_data)
    {
        state->imu.quaternion[0] = mj_data->sensordata[3 * this->params.Get<int>("num_of_dofs") + 0];
        state->imu.quaternion[1] = mj_data->sensordata[3 * this->params.Get<int>("num_of_dofs") + 1];
        state->imu.quaternion[2] = mj_data->sensordata[3 * this->params.Get<int>("num_of_dofs") + 2];
        state->imu.quaternion[3] = mj_data->sensordata[3 * this->params.Get<int>("num_of_dofs") + 3];

        state->imu.gyroscope[0] = mj_data->sensordata[3 * this->params.Get<int>("num_of_dofs") + 4];
        state->imu.gyroscope[1] = mj_data->sensordata[3 * this->params.Get<int>("num_of_dofs") + 5];
        state->imu.gyroscope[2] = mj_data->sensordata[3 * this->params.Get<int>("num_of_dofs") + 6];

        for (int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i)
        {
            state->motor_state.q[i] = mj_data->sensordata[this->params.Get<std::vector<int>>("joint_mapping")[i]];
            state->motor_state.dq[i] = mj_data->sensordata[this->params.Get<std::vector<int>>("joint_mapping")[i] + this->params.Get<int>("num_of_dofs")];
            state->motor_state.tau_est[i] = mj_data->sensordata[this->params.Get<std::vector<int>>("joint_mapping")[i] + 2 * this->params.Get<int>("num_of_dofs")];
        }
    }
}

void RL_Sim::SetCommand(const RobotCommand<float> *command)
{
    if (mj_data)
    {
        for (int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i)
        {
            mj_data->ctrl[this->params.Get<std::vector<int>>("joint_mapping")[i]] =
                command->motor_command.tau[i] +
                command->motor_command.kp[i] * (command->motor_command.q[i] - mj_data->sensordata[this->params.Get<std::vector<int>>("joint_mapping")[i]]) +
                command->motor_command.kd[i] * (command->motor_command.dq[i] - mj_data->sensordata[this->params.Get<std::vector<int>>("joint_mapping")[i] + this->params.Get<int>("num_of_dofs")]);
        }
    }
}

void RL_Sim::RobotControl()
{
    // Lock the sim mutex once for the entire control cycle to prevent race conditions
    const std::lock_guard<std::recursive_mutex> lock(sim->mtx);

    this->GetState(&this->robot_state);
    this->UpdateControlFromStm32Rc(true);
    this->CheckMdogAttitudeProtection();

    this->StateController(&this->robot_state, &this->robot_command);
    this->UpdateControlFromStm32Rc(false);

    if (this->control.current_keyboard == Input::Keyboard::R || this->control.current_gamepad == Input::Gamepad::RB_Y)
    {
        if (this->mj_model && this->mj_data)
        {
            mj_resetData(this->mj_model, this->mj_data);
            mj_forward(this->mj_model, this->mj_data);
        }
    }
    if (this->control.current_keyboard == Input::Keyboard::Enter || this->control.current_gamepad == Input::Gamepad::RB_X)
    {
        if (simulation_running)
        {
            sim->run = 0;
            std::cout << std::endl << LOGGER::INFO << "Simulation Stop" << std::endl;
        }
        else
        {
            sim->run = 1;
            std::cout << std::endl << LOGGER::INFO << "Simulation Start" << std::endl;
        }
        simulation_running = !simulation_running;
    }

    this->control.ClearInput();

    this->SetCommand(&this->robot_command);
}

bool RL_Sim::CheckMdogAttitudeProtection()
{
    if (this->robot_name != "mdog" || !this->mdog_attitude_protect_enabled_)
    {
        return false;
    }

    const std::vector<float> rotation_matrix = QuaternionToRotationMatrix(this->robot_state.imu.quaternion);
    constexpr double kRadiansToDegrees = 57.29577951308232;
    const double body_z_dot_world_z = std::clamp(static_cast<double>(rotation_matrix[8]), -1.0, 1.0);
    const double tilt_deg = std::acos(body_z_dot_world_z) * kRadiansToDegrees;

    if (tilt_deg <= this->mdog_attitude_protect_limit_deg_)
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

void RL_Sim::SetupStm32Rc()
{
    const char *device_env = std::getenv("RL_SAR_STM32_RC_DEVICE");
    const std::string device = device_env != nullptr ? device_env : "/dev/ttyACM0";
    // Keep STM32 RC auto-enable scoped to the robots that currently use the
    // hdog-style RC channel/switch convention in this workspace.
    const bool supports_stm32_rc_auto_enable =
        this->robot_name == "hdog" || this->robot_name == "mdog";
    const bool auto_enable = supports_stm32_rc_auto_enable && access(device.c_str(), F_OK) == 0;
    this->use_stm32_rc_ = ParseEnvBool("RL_SAR_USE_STM32_RC", auto_enable);
    this->print_stm32_rc_state_ = ParseEnvBool("RL_SAR_PRINT_STM32_RC", false);
    this->stm32_rc_timeout_sec_ = ParseEnvDouble("RL_SAR_STM32_RC_TIMEOUT_SEC", this->stm32_rc_timeout_sec_);
    this->stm32_rc_stale_sets_passive_ = ParseEnvBool("RL_SAR_STM32_RC_STALE_PASSIVE", false);
    this->stm32_rc_scale_x_ = ParseEnvDouble("RL_SAR_STM32_RC_SCALE_X", this->stm32_rc_scale_x_);
    this->stm32_rc_scale_y_ = ParseEnvDouble("RL_SAR_STM32_RC_SCALE_Y", this->stm32_rc_scale_y_);
    this->stm32_rc_scale_yaw_ = ParseEnvDouble("RL_SAR_STM32_RC_SCALE_YAW", this->stm32_rc_scale_yaw_);

    if (!this->use_stm32_rc_)
    {
        return;
    }

    const int baud = ParseEnvInt("RL_SAR_STM32_RC_BAUD", 115200);
    std::string error_message;
    if (!this->stm32_rc_serial_.Open(device, baud, &error_message))
    {
        std::cout << LOGGER::WARNING << "STM32 RC disabled in MuJoCo: " << error_message << std::endl;
        this->use_stm32_rc_ = false;
        return;
    }

    std::cout << LOGGER::INFO
              << "STM32 RC enabled in MuJoCo. device: " << device
              << ", baud: " << baud
              << ", timeout_sec: " << this->stm32_rc_timeout_sec_
              << std::endl;
}

void RL_Sim::PollStm32Rc()
{
    if (!this->use_stm32_rc_)
    {
        return;
    }

    std::string error_message;
    {
        std::lock_guard<std::mutex> lock(this->stm32_rc_mutex_);
        const bool got_packet = this->stm32_rc_serial_.Poll(&error_message);
        if (got_packet)
        {
            this->stm32_rc_packet_received_ = true;
        }
    }

    if (!error_message.empty())
    {
        std::cout << LOGGER::WARNING << "STM32 RC serial read warning: " << error_message << std::endl;
    }
}

void RL_Sim::UpdateControlFromStm32Rc(bool update_discrete_events)
{
    if (!this->use_stm32_rc_)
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
        std::lock_guard<std::mutex> lock(this->stm32_rc_mutex_);
        if (this->stm32_rc_packet_received_)
        {
            const auto &packet = this->stm32_rc_serial_.latest_packet();
            const bool timeout =
                this->stm32_rc_timeout_sec_ > 0.0 &&
                packet.receive_time != std::chrono::steady_clock::time_point::min() &&
                std::chrono::steady_clock::now() - packet.receive_time >
                    std::chrono::duration<double>(this->stm32_rc_timeout_sec_);
            rc_usable = packet.has_packet && !timeout;

            if (rc_usable)
            {
                control_x = stm32_rc_ros::NormalizeChannel(
                    packet.channels[this->stm32_rc_control_x_channel_ - 1],
                    this->stm32_rc_channel_center_,
                    this->stm32_rc_channel_range_,
                    this->stm32_rc_invert_x_);
                control_y = stm32_rc_ros::NormalizeChannel(
                    packet.channels[this->stm32_rc_control_y_channel_ - 1],
                    this->stm32_rc_channel_center_,
                    this->stm32_rc_channel_range_,
                    this->stm32_rc_invert_y_);
                control_yaw = stm32_rc_ros::NormalizeChannel(
                    packet.channels[this->stm32_rc_control_yaw_channel_ - 1],
                    this->stm32_rc_channel_center_,
                    this->stm32_rc_channel_range_,
                    this->stm32_rc_invert_yaw_);
                control_x = static_cast<float>(control_x * this->stm32_rc_scale_x_);
                control_y = static_cast<float>(control_y * this->stm32_rc_scale_y_);
                control_yaw = static_cast<float>(control_yaw * this->stm32_rc_scale_yaw_);
                passive = stm32_rc_ros::SwitchEquals(packet.switches[kRcSwitchS2Index - 1], this->stm32_rc_s2_passive_);
                getup =
                    stm32_rc_ros::SwitchEquals(packet.switches[kRcSwitchS2Index - 1], this->stm32_rc_s2_stand_) &&
                    stm32_rc_ros::SwitchEquals(packet.switches[kRcSwitchS3Index - 1], this->stm32_rc_s3_getup_);
                getdown =
                    stm32_rc_ros::SwitchEquals(packet.switches[kRcSwitchS2Index - 1], this->stm32_rc_s2_stand_) &&
                    stm32_rc_ros::SwitchEquals(packet.switches[kRcSwitchS3Index - 1], this->stm32_rc_s3_getdown_);
                policy = stm32_rc_ros::SwitchEquals(packet.switches[kRcSwitchS2Index - 1], this->stm32_rc_s2_policy_);
            }
        }
    }

    if (rc_usable)
    {
        this->control.x = control_x;
        this->control.y = control_y;
        this->control.yaw = control_yaw;
        this->stm32_rc_control_active_ = true;

        if (update_discrete_events)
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
    }
    else if (this->stm32_rc_control_active_)
    {
        this->control.x = 0.0f;
        this->control.y = 0.0f;
        this->control.yaw = 0.0f;
        this->stm32_rc_control_active_ = false;
        if (update_discrete_events && this->stm32_rc_stale_sets_passive_)
        {
            this->control.SetGamepad(Input::Gamepad::LB_X);
        }
    }

    if (this->print_stm32_rc_state_)
    {
        static auto last_print_time = std::chrono::steady_clock::time_point::min();
        const auto now = std::chrono::steady_clock::now();
        if (last_print_time == std::chrono::steady_clock::time_point::min() ||
            now - last_print_time >= std::chrono::milliseconds(500))
        {
            last_print_time = now;
            std::cout << LOGGER::INFO
                      << "STM32 RC control | usable=" << (rc_usable ? "true" : "false")
                      << " x=" << this->control.x
                      << " y=" << this->control.y
                      << " yaw=" << this->control.yaw
                      << std::endl;
        }
    }
}

#ifdef RL_SAR_MUJOCO_USE_ROS2
void RL_Sim::SetupRos2Bridge()
{
    if (!this->ros2_node)
    {
        return;
    }

    this->use_external_cmd_vel_ = this->ros2_node->declare_parameter<bool>("use_external_cmd_vel", true);
    this->publish_pose2d_ = this->ros2_node->declare_parameter<bool>("publish_pose2d", true);
    const std::string cmd_vel_topic = this->ros2_node->declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    const std::string pose2d_topic = this->ros2_node->declare_parameter<std::string>("pose2d_topic", "/autoer/current_pose");
    const bool auto_navigation_mode = this->ros2_node->declare_parameter<bool>("auto_navigation_mode", true);

    if (this->use_external_cmd_vel_)
    {
        this->cmd_vel_subscriber_ = this->ros2_node->create_subscription<geometry_msgs::msg::Twist>(
            cmd_vel_topic,
            rclcpp::SystemDefaultsQoS(),
            [this](const geometry_msgs::msg::Twist::SharedPtr msg) { this->CmdvelCallback(msg); });
    }
    if (this->publish_pose2d_)
    {
        this->pose2d_publisher_ = this->ros2_node->create_publisher<geometry_msgs::msg::Pose2D>(
            pose2d_topic, rclcpp::SystemDefaultsQoS());
    }
    if (auto_navigation_mode)
    {
        this->control.navigation_mode = true;
    }

    std::cout << LOGGER::INFO
              << "MuJoCo ROS2 bridge ready. use_external_cmd_vel=" << (this->use_external_cmd_vel_ ? "true" : "false")
              << " publish_pose2d=" << (this->publish_pose2d_ ? "true" : "false")
              << " navigation_mode=" << (this->control.navigation_mode ? "ON" : "OFF")
              << std::endl;
}

void RL_Sim::SpinRos2Once()
{
    if (!this->ros2_node || !rclcpp::ok())
    {
        return;
    }
    rclcpp::spin_some(this->ros2_node);
}

void RL_Sim::PublishPose2D()
{
    if (!this->pose2d_publisher_ || !this->mj_data)
    {
        return;
    }

    geometry_msgs::msg::Pose2D pose2d_msg;
    pose2d_msg.x = this->mj_data->qpos[0];
    pose2d_msg.y = this->mj_data->qpos[1];
    const auto euler = QuaternionToEuler({
        static_cast<float>(this->mj_data->sensordata[3 * this->params.Get<int>("num_of_dofs") + 0]),
        static_cast<float>(this->mj_data->sensordata[3 * this->params.Get<int>("num_of_dofs") + 1]),
        static_cast<float>(this->mj_data->sensordata[3 * this->params.Get<int>("num_of_dofs") + 2]),
        static_cast<float>(this->mj_data->sensordata[3 * this->params.Get<int>("num_of_dofs") + 3])});
    pose2d_msg.theta = euler[2];
    this->pose2d_publisher_->publish(pose2d_msg);
}

void RL_Sim::CmdvelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(this->ros_cmd_mutex_);
    this->cmd_vel_ = *msg;
}
#endif

void RL_Sim::SetupSysJoystick(const std::string& device, int bits)
{
    this->sys_js = std::make_unique<Joystick>(device);
    if (!this->sys_js->isFound())
    {
        std::cout << LOGGER::ERROR << "Joystick [" << device << "] open failed." << std::endl;
        // exit(1);
    }

    this->sys_js_max_value = (1 << (bits - 1));
}

void RL_Sim::GetSysJoystick()
{
    // Clear all button event states
    for (int i = 0; i < 20; ++i)
    {
        this->sys_js_button[i].on_press = false;
        this->sys_js_button[i].on_release = false;
    }

    // Check if joystick is valid before using
    if (!this->sys_js)
    {
        return;
    }

    while (this->sys_js->sample(&this->sys_js_event))
    {
        if (this->sys_js_event.isButton())
        {
            this->sys_js_button[this->sys_js_event.number].update(this->sys_js_event.value);
        }
        else if (this->sys_js_event.isAxis())
        {
            double normalized = double(this->sys_js_event.value) / this->sys_js_max_value;
            if (std::abs(normalized) < this->axis_deadzone)
            {
                this->sys_js_axis[this->sys_js_event.number] = 0;
            }
            else
            {
                this->sys_js_axis[this->sys_js_event.number] = this->sys_js_event.value;
            }
        }
    }

    auto button_pressed = [this](int index) -> bool
    {
        return index >= 0 && index < 20 && this->sys_js_button[index].pressed;
    };
    auto button_on_press = [this](int index) -> bool
    {
        return index >= 0 && index < 20 && this->sys_js_button[index].on_press;
    };
    auto axis_value = [this](int index) -> int
    {
        return index >= 0 && index < 10 ? this->sys_js_axis[index] : 0;
    };

    bool dpad_up = this->gamepad_mapping.button_dpad_up >= 0 ? button_on_press(this->gamepad_mapping.button_dpad_up) : axis_value(this->gamepad_mapping.axis_dpad_y) < 0;
    bool dpad_down = this->gamepad_mapping.button_dpad_down >= 0 ? button_on_press(this->gamepad_mapping.button_dpad_down) : axis_value(this->gamepad_mapping.axis_dpad_y) > 0;
    bool dpad_left = this->gamepad_mapping.button_dpad_left >= 0 ? button_on_press(this->gamepad_mapping.button_dpad_left) : axis_value(this->gamepad_mapping.axis_dpad_x) > 0;
    bool dpad_right = this->gamepad_mapping.button_dpad_right >= 0 ? button_on_press(this->gamepad_mapping.button_dpad_right) : axis_value(this->gamepad_mapping.axis_dpad_x) < 0;

    bool lb = button_pressed(this->gamepad_mapping.button_lb);
    bool rb = button_pressed(this->gamepad_mapping.button_rb);

    if (button_on_press(this->gamepad_mapping.button_a)) this->control.SetGamepad(Input::Gamepad::A);
    if (button_on_press(this->gamepad_mapping.button_b)) this->control.SetGamepad(Input::Gamepad::B);
    if (button_on_press(this->gamepad_mapping.button_x)) this->control.SetGamepad(Input::Gamepad::X);
    if (button_on_press(this->gamepad_mapping.button_y)) this->control.SetGamepad(Input::Gamepad::Y);
    if (button_on_press(this->gamepad_mapping.button_lb)) this->control.SetGamepad(Input::Gamepad::LB);
    if (button_on_press(this->gamepad_mapping.button_rb)) this->control.SetGamepad(Input::Gamepad::RB);
    if (button_on_press(this->gamepad_mapping.button_lstick)) this->control.SetGamepad(Input::Gamepad::LStick);
    if (button_on_press(this->gamepad_mapping.button_rstick)) this->control.SetGamepad(Input::Gamepad::RStick);
    if (dpad_up) this->control.SetGamepad(Input::Gamepad::DPadUp);
    if (dpad_down) this->control.SetGamepad(Input::Gamepad::DPadDown);
    if (dpad_left) this->control.SetGamepad(Input::Gamepad::DPadLeft);
    if (dpad_right) this->control.SetGamepad(Input::Gamepad::DPadRight);
    if (lb && button_on_press(this->gamepad_mapping.button_a)) this->control.SetGamepad(Input::Gamepad::LB_A);
    if (lb && button_on_press(this->gamepad_mapping.button_b)) this->control.SetGamepad(Input::Gamepad::LB_B);
    if (lb && button_on_press(this->gamepad_mapping.button_x)) this->control.SetGamepad(Input::Gamepad::LB_X);
    if (lb && button_on_press(this->gamepad_mapping.button_y)) this->control.SetGamepad(Input::Gamepad::LB_Y);
    if (lb && button_on_press(this->gamepad_mapping.button_lstick)) this->control.SetGamepad(Input::Gamepad::LB_LStick);
    if (lb && button_on_press(this->gamepad_mapping.button_rstick)) this->control.SetGamepad(Input::Gamepad::LB_RStick);
    if (lb && dpad_up) this->control.SetGamepad(Input::Gamepad::LB_DPadUp);
    if (lb && dpad_down) this->control.SetGamepad(Input::Gamepad::LB_DPadDown);
    if (lb && dpad_left) this->control.SetGamepad(Input::Gamepad::LB_DPadLeft);
    if (lb && dpad_right) this->control.SetGamepad(Input::Gamepad::LB_DPadRight);
    if (rb && button_on_press(this->gamepad_mapping.button_a)) this->control.SetGamepad(Input::Gamepad::RB_A);
    if (rb && button_on_press(this->gamepad_mapping.button_b)) this->control.SetGamepad(Input::Gamepad::RB_B);
    if (rb && button_on_press(this->gamepad_mapping.button_x)) this->control.SetGamepad(Input::Gamepad::RB_X);
    if (rb && button_on_press(this->gamepad_mapping.button_y)) this->control.SetGamepad(Input::Gamepad::RB_Y);
    if (rb && button_on_press(this->gamepad_mapping.button_lstick)) this->control.SetGamepad(Input::Gamepad::RB_LStick);
    if (rb && button_on_press(this->gamepad_mapping.button_rstick)) this->control.SetGamepad(Input::Gamepad::RB_RStick);
    if (rb && dpad_up) this->control.SetGamepad(Input::Gamepad::RB_DPadUp);
    if (rb && dpad_down) this->control.SetGamepad(Input::Gamepad::RB_DPadDown);
    if (rb && dpad_left) this->control.SetGamepad(Input::Gamepad::RB_DPadLeft);
    if (rb && dpad_right) this->control.SetGamepad(Input::Gamepad::RB_DPadRight);
    if (lb && button_on_press(this->gamepad_mapping.button_rb)) this->control.SetGamepad(Input::Gamepad::LB_RB);

    float ly = -float(axis_value(this->gamepad_mapping.axis_left_y)) / float(this->sys_js_max_value);
    float lx = -float(axis_value(this->gamepad_mapping.axis_left_x)) / float(this->sys_js_max_value);
    float rx = -float(axis_value(this->gamepad_mapping.axis_right_x)) / float(this->sys_js_max_value);

    bool has_input = (ly != 0.0f || lx != 0.0f || rx != 0.0f);

    if (has_input)
    {
        this->control.x = ly;
        this->control.y = lx;
        this->control.yaw = rx;
        this->sys_js_active = true;
    }
    else if (this->sys_js_active)
    {
        this->control.x = 0.0f;
        this->control.y = 0.0f;
        this->control.yaw = 0.0f;
        this->sys_js_active = false;
    }
}

void RL_Sim::RunModel()
{
    if (this->rl_init_done && simulation_running)
    {
        this->episode_length_buf += 1;
        this->obs.ang_vel = this->robot_state.imu.gyroscope;
        this->obs.commands = {this->control.x, this->control.y, this->control.yaw};
        if (this->control.navigation_mode)
        {
#ifdef RL_SAR_MUJOCO_USE_ROS2
            std::lock_guard<std::mutex> lock(this->ros_cmd_mutex_);
            this->obs.commands = {
                static_cast<float>(this->cmd_vel_.linear.x),
                static_cast<float>(this->cmd_vel_.linear.y),
                static_cast<float>(this->cmd_vel_.angular.z)};
#endif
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

        // this->TorqueProtect(this->output_dof_tau);
        // this->AttitudeProtect(this->robot_state.imu.quaternion, 75.0f, 75.0f);

#ifdef CSV_LOGGER
        std::vector<float> tau_est(this->params.Get<int>("num_of_dofs"), 0.0f);
        for (int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i)
        {
            tau_est[i] = this->joint_efforts[this->params.Get<std::vector<std::string>>("joint_controller_names")[i]];
        }
        this->CSVLogger(this->output_dof_tau, tau_est, this->obs.dof_pos, this->output_dof_pos, this->obs.dof_vel);
#endif
    }
}

std::vector<float> RL_Sim::Forward()
{
    std::unique_lock<std::mutex> lock(this->model_mutex, std::try_to_lock);

    // If model is being reinitialized, return previous actions to avoid blocking
    if (!lock.owns_lock())
    {
        std::cout << LOGGER::WARNING << "Model is being reinitialized, using previous actions" << std::endl;
        return this->obs.actions;
    }

    std::vector<float> clamped_obs = this->ComputeObservation();

    std::vector<float> actions;
    if (this->params.Get<std::vector<int>>("observations_history").size() != 0)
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
    else
    {
        return actions;
    }
}

void RL_Sim::Plot()
{
    this->plot_t.erase(this->plot_t.begin());
    this->plot_t.push_back(this->motiontime);
    plt::cla();
    plt::clf();
    for (int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i)
    {
        this->plot_real_joint_pos[i].erase(this->plot_real_joint_pos[i].begin());
        this->plot_target_joint_pos[i].erase(this->plot_target_joint_pos[i].begin());
        this->plot_real_joint_pos[i].push_back(mj_data->sensordata[i]);
        // this->plot_target_joint_pos[i].push_back();  // TODO
        plt::subplot(this->params.Get<int>("num_of_dofs"), 1, i + 1);
        plt::named_plot("_real_joint_pos", this->plot_t, this->plot_real_joint_pos[i], "r");
        plt::named_plot("_target_joint_pos", this->plot_t, this->plot_target_joint_pos[i], "b");
        plt::xlim(this->plot_t.front(), this->plot_t.back());
    }
    // plt::legend();
    plt::pause(0.01);
}

// Signal handler for Ctrl+C
void signalHandler(int signum)
{
    std::cout << LOGGER::INFO << "Received signal " << signum << ", exiting..." << std::endl;
    if (RL_Sim::instance && RL_Sim::instance->sim)
    {
        RL_Sim::instance->sim->exitrequest.store(1);
    }
}

int main(int argc, char **argv)
{
    signal(SIGINT, signalHandler);
    RL_Sim rl_sar(argc, argv);
    return 0;
}
