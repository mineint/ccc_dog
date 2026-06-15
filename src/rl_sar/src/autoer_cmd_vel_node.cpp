#include "auto_control.h"

#include <geometry_msgs/msg/pose2_d.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include <algorithm>
#include <cmath>
#include <cctype>
#include <cstdlib>
#include <limits>
#include <optional>
#include <string>
#include <vector>

namespace
{
double NormalizeAngle(double angle)
{
    return std::atan2(std::sin(angle), std::cos(angle));
}

geometry_msgs::msg::Pose2D MakePose2D(double x, double y, double yaw)
{
    geometry_msgs::msg::Pose2D pose;
    pose.x = x;
    pose.y = y;
    pose.theta = yaw;
    return pose;
}

std::optional<double> ExtractJsonNumber(const std::string &json, const std::string &key)
{
    const std::string quoted_key = "\"" + key + "\"";
    const std::size_t key_pos = json.find(quoted_key);
    if (key_pos == std::string::npos)
    {
        return std::nullopt;
    }

    const std::size_t colon_pos = json.find(':', key_pos + quoted_key.size());
    if (colon_pos == std::string::npos)
    {
        return std::nullopt;
    }

    std::size_t value_begin = colon_pos + 1;
    while (value_begin < json.size() && std::isspace(static_cast<unsigned char>(json[value_begin])))
    {
        ++value_begin;
    }

    const char *begin_ptr = json.c_str() + value_begin;
    char *end_ptr = nullptr;
    const double value = std::strtod(begin_ptr, &end_ptr);
    if (end_ptr == begin_ptr)
    {
        return std::nullopt;
    }

    return value;
}

double QuaternionToYaw(const geometry_msgs::msg::Quaternion &quat)
{
    const double siny_cosp = 2.0 * (quat.w * quat.z + quat.x * quat.y);
    const double cosy_cosp = 1.0 - 2.0 * (quat.y * quat.y + quat.z * quat.z);
    return std::atan2(siny_cosp, cosy_cosp);
}
}

class AutoerCmdVelNode : public rclcpp::Node
{
public:
    AutoerCmdVelNode()
    : Node("autoer_cmd_vel_node")
    {
        current_pose_topic_ = this->declare_parameter<std::string>("current_pose_topic", "/autoer/current_pose");
        target_pose_topic_ = this->declare_parameter<std::string>("target_pose_topic", "/autoer/target_pose");
        cmd_vel_topic_ = this->declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
        publish_rate_hz_ = this->declare_parameter<double>("publish_rate_hz", 50.0);
        control_dt_ = this->declare_parameter<double>("control_dt", 0.02);
        zero_cmd_on_missing_pose_ = this->declare_parameter<bool>("zero_cmd_on_missing_pose", true);
        print_pose_tracking_ = this->declare_parameter<bool>("print_pose_tracking", true);
        use_task_command_mode_ = this->declare_parameter<bool>("use_task_command_mode", false);
        use_internal_waypoints_ = this->declare_parameter<bool>("use_internal_waypoints", false);
        use_fixed_target_ = this->declare_parameter<bool>("use_fixed_target", true);
        fixed_target_pose_.x = this->declare_parameter<double>("fixed_target_x", 0.0);
        fixed_target_pose_.y = this->declare_parameter<double>("fixed_target_y", 0.0);
        fixed_target_pose_.theta = this->declare_parameter<double>("fixed_target_yaw", 0.0);
        task_command_topic_ = this->declare_parameter<std::string>("task_command_topic", "/task_command");
        odometry_pose_topic_ = this->declare_parameter<std::string>("odometry_pose_topic", "/r1/odometry_pose");
        task_coordinate_scale_ = this->declare_parameter<double>("task_coordinate_scale", 1.0);
        stop_cmd_during_grab_ = this->declare_parameter<bool>("stop_cmd_during_grab", true);
        reach_xy_threshold_ = this->declare_parameter<double>("reach_xy_threshold", 0.08);
        reach_yaw_threshold_ = this->declare_parameter<double>("reach_yaw_threshold", 0.20);
        loop_waypoints_ = this->declare_parameter<bool>("loop_waypoints", false);
        auto_start_mission_ = this->declare_parameter<bool>("auto_start_mission", true);

        controller_.vx_kp = this->declare_parameter<double>("vx_kp", controller_.vx_kp);
        controller_.vy_kp = this->declare_parameter<double>("vy_kp", controller_.vy_kp);
        controller_.vw_kp = this->declare_parameter<double>("vw_kp", controller_.vw_kp);
        controller_.vx_ki = this->declare_parameter<double>("vx_ki", controller_.vx_ki);
        controller_.vy_ki = this->declare_parameter<double>("vy_ki", controller_.vy_ki);
        controller_.vw_kd = this->declare_parameter<double>("vw_kd", controller_.vw_kd);
        controller_.max_vx = this->declare_parameter<double>("max_vx", controller_.max_vx);
        controller_.max_vy = this->declare_parameter<double>("max_vy", controller_.max_vy);
        controller_.max_vw = this->declare_parameter<double>("max_vw", controller_.max_vw);
        controller_.max_acc_vx = this->declare_parameter<double>("max_acc_vx", controller_.max_acc_vx);
        controller_.max_acc_vy = this->declare_parameter<double>("max_acc_vy", controller_.max_acc_vy);
        controller_.max_acc_vw = this->declare_parameter<double>("max_acc_vw", controller_.max_acc_vw);
        controller_.stop_xy_error = this->declare_parameter<double>("stop_xy_error", controller_.stop_xy_error);
        controller_.stop_yaw_error = this->declare_parameter<double>("stop_yaw_error", controller_.stop_yaw_error);
        controller_.control_dt = control_dt_;

        cmd_vel_publisher_ = this->create_publisher<geometry_msgs::msg::Twist>(
            cmd_vel_topic_, rclcpp::SystemDefaultsQoS());
        target_pose_publisher_ = this->create_publisher<geometry_msgs::msg::Pose2D>(
            target_pose_topic_, rclcpp::SystemDefaultsQoS());

        if (use_task_command_mode_)
        {
            if (use_internal_waypoints_ || use_fixed_target_)
            {
                RCLCPP_WARN(
                    this->get_logger(),
                    "use_task_command_mode=true, internal waypoints and fixed target will be ignored.");
            }

            odometry_pose_subscriber_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
                odometry_pose_topic_, rclcpp::SystemDefaultsQoS(),
                [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) { this->OdometryPoseCallback(msg); });
            task_command_subscriber_ = this->create_subscription<std_msgs::msg::String>(
                task_command_topic_, rclcpp::SystemDefaultsQoS(),
                [this](const std_msgs::msg::String::SharedPtr msg) { this->TaskCommandCallback(msg); });
        }
        else
        {
            current_pose_subscriber_ = this->create_subscription<geometry_msgs::msg::Pose2D>(
                current_pose_topic_, rclcpp::SystemDefaultsQoS(),
                [this](const geometry_msgs::msg::Pose2D::SharedPtr msg) { this->CurrentPoseCallback(msg); });

            if (use_internal_waypoints_)
            {
                mission_waypoints_ = BuildMissionWaypoints();
                if (use_fixed_target_)
                {
                    RCLCPP_WARN(this->get_logger(), "use_internal_waypoints=true, fixed target will be ignored.");
                }
                if (auto_start_mission_ && !mission_waypoints_.empty())
                {
                    mission_active_ = true;
                    target_pose_ = mission_waypoints_.front();
                    has_target_pose_ = true;
                }
            }
            else
            {
                if (use_fixed_target_)
                {
                    target_pose_ = fixed_target_pose_;
                    has_target_pose_ = true;
                }
                else
                {
                    target_pose_subscriber_ = this->create_subscription<geometry_msgs::msg::Pose2D>(
                        target_pose_topic_, rclcpp::SystemDefaultsQoS(),
                        [this](const geometry_msgs::msg::Pose2D::SharedPtr msg) { this->TargetPoseCallback(msg); });
                }
            }
        }

        const double safe_rate = std::max(1.0, publish_rate_hz_);
        timer_ = this->create_wall_timer(
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::duration<double>(1.0 / safe_rate)),
            [this]() { this->PublishCmdVel(); });

        RCLCPP_INFO(
            this->get_logger(),
            "Autoer cmd_vel node ready. mode=%s current_pose_topic=%s target_pose_topic=%s cmd_vel_topic=%s publish_rate_hz=%.1f internal_waypoints=%s waypoint_count=%zu",
            use_task_command_mode_ ? "task_ros" : "simulation",
            current_pose_topic_.c_str(),
            target_pose_topic_.c_str(),
            cmd_vel_topic_.c_str(),
            safe_rate,
            use_internal_waypoints_ ? "true" : "false",
            mission_waypoints_.size());
    }

private:
    std::vector<geometry_msgs::msg::Pose2D> BuildMissionWaypoints() const
    {
        
        return {
            MakePose2D(0, 0, 0),
            MakePose2D(1.825, -0.425, 0),
            MakePose2D(1.825, 0, 0),
            MakePose2D(4.7, 0, 0),
            MakePose2D(5.7, -1.275, 0),
            MakePose2D(5.0, -1, 1),
            MakePose2D(2.925, -0.425, 3.1415),
            MakePose2D(2.925, 0, 3.1415),
            MakePose2D(4.7, 0, 3.1415),
            MakePose2D(5.7, -0.425, 3.1415),
        
        };
    }

    void CurrentPoseCallback(const geometry_msgs::msg::Pose2D::SharedPtr msg)
    {
        current_pose_ = *msg;
        has_current_pose_ = true;
    }

    void OdometryPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
    {
        current_pose_.x = msg->pose.position.x;
        current_pose_.y = msg->pose.position.y;
        current_pose_.theta = NormalizeAngle(QuaternionToYaw(msg->pose.orientation));
        has_current_pose_ = true;
    }

    void TargetPoseCallback(const geometry_msgs::msg::Pose2D::SharedPtr msg)
    {
        const bool target_changed =
            !has_target_pose_ ||
            std::fabs(target_pose_.x - msg->x) > 1e-6 ||
            std::fabs(target_pose_.y - msg->y) > 1e-6 ||
            std::fabs(target_pose_.theta - msg->theta) > 1e-6;
        target_pose_ = *msg;
        has_target_pose_ = true;
        if (target_changed)
        {
            controller_.reset_controller();
        }
    }

    void TaskCommandCallback(const std_msgs::msg::String::SharedPtr msg)
    {
        const auto target_x_m = ExtractJsonNumber(msg->data, "target_x");
        const auto target_y_m = ExtractJsonNumber(msg->data, "target_y");
        const auto target_yaw_rad = ExtractJsonNumber(msg->data, "target_yaw");
        const auto grab = ExtractJsonNumber(msg->data, "grab");

        if (!target_x_m || !target_y_m || !target_yaw_rad)
        {
            RCLCPP_WARN_THROTTLE(
                this->get_logger(),
                *this->get_clock(),
                2000,
                "Failed to parse /task_command target fields from JSON: %s",
                msg->data.c_str());
            return;
        }

        geometry_msgs::msg::Pose2D parsed_target;
        parsed_target.x = *target_x_m * task_coordinate_scale_;
        parsed_target.y = *target_y_m * task_coordinate_scale_;
        parsed_target.theta = NormalizeAngle(*target_yaw_rad);

        const bool target_changed =
            !has_target_pose_ ||
            std::fabs(target_pose_.x - parsed_target.x) > 1e-6 ||
            std::fabs(target_pose_.y - parsed_target.y) > 1e-6 ||
            std::fabs(target_pose_.theta - parsed_target.theta) > 1e-6;

        target_pose_ = parsed_target;
        has_target_pose_ = true;
        grab_state_ = grab ? static_cast<int>(*grab) : 0;
        target_pose_publisher_->publish(target_pose_);

        if (target_changed)
        {
            controller_.reset_controller();
        }
    }

    void UpdateMissionTarget()
    {
        if (!use_internal_waypoints_ || !mission_active_ || !has_current_pose_ || mission_waypoints_.empty())
        {
            return;
        }

        const auto &target = mission_waypoints_[current_waypoint_index_];
        const double dx = target.x - current_pose_.x;
        const double dy = target.y - current_pose_.y;
        const double dyaw = NormalizeAngle(target.theta - current_pose_.theta);
        const bool xy_arrived = std::hypot(dx, dy) <= reach_xy_threshold_;
        const bool yaw_arrived = std::fabs(dyaw) <= reach_yaw_threshold_;

        if (xy_arrived && yaw_arrived)
        {
            AdvanceMissionWaypoint();
        }

        if (!mission_active_ || mission_waypoints_.empty())
        {
            return;
        }

        target_pose_ = mission_waypoints_[current_waypoint_index_];
        has_target_pose_ = true;
        target_pose_publisher_->publish(target_pose_);
    }

    void AdvanceMissionWaypoint()
    {
        if (mission_waypoints_.empty())
        {
            mission_active_ = false;
            return;
        }

        const std::size_t last_index = mission_waypoints_.size() - 1;
        if (current_waypoint_index_ < last_index)
        {
            ++current_waypoint_index_;
            controller_.reset_controller();
            RCLCPP_INFO(
                this->get_logger(),
                "Switching to internal waypoint %zu / %zu",
                current_waypoint_index_ + 1,
                mission_waypoints_.size());
            return;
        }

        if (loop_waypoints_)
        {
            current_waypoint_index_ = 0;
            controller_.reset_controller();
            RCLCPP_INFO(this->get_logger(), "Looping back to the first internal waypoint.");
            return;
        }

        mission_active_ = false;
        controller_.reset_controller();
        RCLCPP_INFO(this->get_logger(), "Internal waypoint mission completed.");
    }

    void PublishCmdVel()
    {
        geometry_msgs::msg::Twist cmd_vel_msg;

        if (use_internal_waypoints_)
        {
            UpdateMissionTarget();
            if (!mission_active_)
            {
                if (zero_cmd_on_missing_pose_)
                {
                    cmd_vel_publisher_->publish(cmd_vel_msg);
                }
                return;
            }
        }

        if (!has_current_pose_ || !has_target_pose_)
        {
            if (zero_cmd_on_missing_pose_)
            {
                cmd_vel_publisher_->publish(cmd_vel_msg);
            }
            return;
        }

        if (print_pose_tracking_)
        {
            RCLCPP_INFO_THROTTLE(
                this->get_logger(),
                *this->get_clock(),
                500,
                "Autoer pose | current=(%.3f, %.3f, %.3f) target=(%.3f, %.3f, %.3f) mode=%s grab=%d",
                current_pose_.x,
                current_pose_.y,
                current_pose_.theta,
                target_pose_.x,
                target_pose_.y,
                target_pose_.theta,
                use_task_command_mode_ ? "task_ros" : "simulation",
                grab_state_);
        }

        if (use_task_command_mode_ && stop_cmd_during_grab_ && grab_state_ != 0)
        {
            cmd_vel_publisher_->publish(cmd_vel_msg);
            return;
        }

        double dog_vx = 0.0;
        double dog_vy = 0.0;
        double dog_vw = 0.0;
        controller_.compute_velocity(
            current_pose_.x,
            current_pose_.y,
            current_pose_.theta,
            target_pose_.x,
            target_pose_.y,
            target_pose_.theta,
            dog_vx,
            dog_vy,
            dog_vw);

        cmd_vel_msg.linear.x = dog_vx;
        cmd_vel_msg.linear.y = dog_vy;
        cmd_vel_msg.angular.z = dog_vw;
        cmd_vel_publisher_->publish(cmd_vel_msg);
    }

    Autoer controller_;
    std::string current_pose_topic_;
    std::string target_pose_topic_;
    std::string cmd_vel_topic_;
    std::string task_command_topic_;
    std::string odometry_pose_topic_;
    double publish_rate_hz_ = 50.0;
    double control_dt_ = 0.02;
    bool zero_cmd_on_missing_pose_ = true;
    bool print_pose_tracking_ = true;
    bool use_task_command_mode_ = false;
    bool use_internal_waypoints_ = false;
    bool use_fixed_target_ = true;
    double task_coordinate_scale_ = 1.0;
    bool stop_cmd_during_grab_ = true;
    double reach_xy_threshold_ = 0.08;
    double reach_yaw_threshold_ = 0.20;
    bool loop_waypoints_ = false;
    bool auto_start_mission_ = true;

    bool has_current_pose_ = false;
    bool has_target_pose_ = false;
    bool mission_active_ = false;
    int grab_state_ = 0;
    std::size_t current_waypoint_index_ = 0;
    geometry_msgs::msg::Pose2D current_pose_;
    geometry_msgs::msg::Pose2D target_pose_;
    geometry_msgs::msg::Pose2D fixed_target_pose_;
    std::vector<geometry_msgs::msg::Pose2D> mission_waypoints_;

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_publisher_;
    rclcpp::Publisher<geometry_msgs::msg::Pose2D>::SharedPtr target_pose_publisher_;
    rclcpp::Subscription<geometry_msgs::msg::Pose2D>::SharedPtr current_pose_subscriber_;
    rclcpp::Subscription<geometry_msgs::msg::Pose2D>::SharedPtr target_pose_subscriber_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr odometry_pose_subscriber_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr task_command_subscriber_;
    rclcpp::TimerBase::SharedPtr timer_;

};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<AutoerCmdVelNode>());
    rclcpp::shutdown();
    return 0;
}
