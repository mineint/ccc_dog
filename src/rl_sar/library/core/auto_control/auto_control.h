#ifndef AUTO_CONTROL_HPP
#define AUTO_CONTROL_HPP


class Autoer
{
private:
    
public:
    Autoer(/* args */);
    ~Autoer();
    void runsort(
        double &dog_vx,
        double &dog_vy,
        double &dog_vw);

    void compute_gap(
        double current_x,
        double current_y,
        double current_yaw,
        double target_x,
        double target_y,
        double target_yaw);

    void compute_velocity(
        double current_x,
        double current_y,
        double current_yaw,
        double target_x,
        double target_y,
        double target_yaw,
        double &dog_vx,
        double &dog_vy,
        double &dog_vw);

    void reset_controller();

    double current_x = 0.0;
    double current_y = 0.0;
    double current_yaw = 0.0;
    double target_pose_x = 0.0;
    double target_pose_y = 0.0;
    double target_pose_yaw = 0.0;
    double gap_x = 0.0;
    double gap_y = 0.0;
    double gap_yaw = 0.0;
    float vx_kp = 2.3;
    float vy_kp = 2.3;
    float vw_kp = 2.3;
    float vx_ki = 0.05;
    float vy_ki = 0.05;
    float vw_kd = 0.1;
    float vx_world = 0.0;
    float vy_world = 0.0;
    float vw_world = 0.0;
    double integral_x = 0.0;
    double integral_y = 0.0;
    double max_integral_x = 1.0;
    double max_integral_y = 1.0;
    double last_gap_yaw = 0.0;
    double yaw_error_d = 0.0;
    double yaw_d_filter_alpha = 0.9;
    bool has_last_gap_yaw = false;
    double max_vx = 0.60;
    double max_vy = 0.40;
    double max_vw = 0.50;
    double max_acc_vx = 0.20;
    double max_acc_vy = 0.20;
    double max_acc_vw = 0.20;
    double control_dt = 0.02;
    double stop_xy_error = 0.01;
    double stop_yaw_error = 0.03;
    double last_vx = 0.0;
    double last_vy = 0.0;
    double last_vw = 0.0;
    int print_count = 0;
    int debug_print_period = 100;
}; 

#endif 

