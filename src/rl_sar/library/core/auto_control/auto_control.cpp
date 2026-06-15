#include "auto_control.h"

#include <algorithm>
#include <cmath>
#include <iostream>



double normalize_angle(double angle) {
    return std::atan2(std::sin(angle), std::cos(angle));
}

double limit_rate(double target, double last, double max_delta) {
    return last + std::clamp(target - last, -max_delta, max_delta);
}
 

Autoer::Autoer()
{
}

Autoer::~Autoer()
{
}

void Autoer::reset_controller()
{
    integral_x = 0.0;
    integral_y = 0.0;
    last_gap_yaw = 0.0;
    yaw_error_d = 0.0;
    has_last_gap_yaw = false;
    last_vx = 0.0;
    last_vy = 0.0;
    last_vw = 0.0;
}

void Autoer::compute_gap(
    double current_x,
    double current_y,
    double current_yaw,
    double target_x,
    double target_y,
    double target_yaw) {
    this->current_x = current_x;
    this->current_y = current_y;
    this->current_yaw = current_yaw;
    target_pose_x = target_x;
    target_pose_y = target_y;
    target_pose_yaw = target_yaw;

    // 计算世界系下的位置差，并把 yaw 误差归一化到 [-pi, pi]。
    gap_x = target_x - current_x;
    gap_y = target_y - current_y;
    gap_yaw = normalize_angle(target_yaw - current_yaw);

}

void Autoer::runsort(
    double &dog_vx,
    double &dog_vy,
    double &dog_vw) {
    const bool xy_arrived = std::hypot(gap_x, gap_y) < stop_xy_error;
    const bool yaw_arrived = std::fabs(gap_yaw) < stop_yaw_error;

    if (xy_arrived) {
        integral_x = 0.0;
        integral_y = 0.0;
        vx_world = 0.0;
        vy_world = 0.0;
    } else {
        integral_x = std::clamp(
            integral_x + gap_x * control_dt,
            -max_integral_x,
            max_integral_x);
        integral_y = std::clamp(
            integral_y + gap_y * control_dt,
            -max_integral_y,
            max_integral_y);

        // xy 用 PI：P 负责响应，I 负责补掉步态死区和地面阻力造成的稳态误差。
        vx_world = vx_kp * gap_x + vx_ki * integral_x;
        vy_world = vy_kp * gap_y + vy_ki * integral_y;
    }

    if (!has_last_gap_yaw) {
        last_gap_yaw = gap_yaw;
        has_last_gap_yaw = true;
    }

    const double raw_yaw_error_d = (gap_yaw - last_gap_yaw) / control_dt;
    yaw_error_d = yaw_d_filter_alpha * yaw_error_d
                + (1.0 - yaw_d_filter_alpha) * raw_yaw_error_d;
    last_gap_yaw = gap_yaw;

    if (yaw_arrived) {
        yaw_error_d = 0.0;
        vw_world = 0.0;
    } else {
        // yaw 用 PD：D 项对误差变化做阻尼，减小转向过冲和抖动。
        vw_world = vw_kp * gap_yaw + vw_kd * yaw_error_d;
    }


    // 世界系速度转机器人机体系速度：v_body = R(-yaw) * v_world。
    const double cos_yaw = std::cos(current_yaw);
    const double sin_yaw = std::sin(current_yaw);
    double vx_body = cos_yaw * vx_world + sin_yaw * vy_world;
    double vy_body = -sin_yaw * vx_world + cos_yaw * vy_world;
    double vw_body = vw_world;

    // 速度限幅。
    vx_body = std::clamp(vx_body, -max_vx, max_vx);
    vy_body = std::clamp(vy_body, -max_vy, max_vy);
    vw_body = std::clamp(vw_body, -max_vw, max_vw);

    // 加速度平滑，避免目标速度突变。
    dog_vx = limit_rate(vx_body, last_vx, max_acc_vx * control_dt);
    dog_vy = limit_rate(vy_body, last_vy, max_acc_vy * control_dt);
    dog_vw = limit_rate(vw_body, last_vw, max_acc_vw * control_dt);

    last_vx = dog_vx;
    last_vy = dog_vy;
    last_vw = dog_vw;

    // if (debug_print_period > 0 && ++print_count >= debug_print_period) {
    //     print_count = 0;
    //     std::cout << "current x/y/yaw: "
    //               << current_x << ", " << current_y << ", " << current_yaw
    //               << " | target x/y/yaw: "
    //               << target_pose_x << ", " << target_pose_y << ", " << target_pose_yaw
    //               << " | dog vx/vy/vw: "
    //               << dog_vx << ", " << dog_vy << ", " << dog_vw
    //               << std::endl;
    // }
}

void Autoer::compute_velocity(
    double current_x,
    double current_y,
    double current_yaw,
    double target_x,
    double target_y,
    double target_yaw,
    double &dog_vx,
    double &dog_vy,
    double &dog_vw) {
    compute_gap(current_x, current_y, current_yaw, target_x, target_y, target_yaw);
    runsort(dog_vx, dog_vy, dog_vw);
}


