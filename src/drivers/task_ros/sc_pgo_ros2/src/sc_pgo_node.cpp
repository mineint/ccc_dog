/**
 * SC-PGO Node (ROS2 移植版)
 * 
 * 基于 ScanContext 的回环检测 + GTSAM 位姿图优化
 * 移植自 FAST_LIO_SLAM/SC-PGO
 */

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/registration/icp.h>

#include <Eigen/Dense>
#include <vector>
#include <mutex>
#include <queue>
#include <memory>
#include <string>

// GTSAM
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/geometry/Rot3.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/ISAM2.h>

// ScanContext
#include "scancontext/Scancontext.h"

using namespace gtsam;

// 6D位姿结构
struct Pose6D {
    double x, y, z, roll, pitch, yaw;
    Pose6D() : x(0), y(0), z(0), roll(0), pitch(0), yaw(0) {}
    Pose6D(double _x, double _y, double _z, double _roll, double _pitch, double _yaw)
        : x(_x), y(_y), z(_z), roll(_roll), pitch(_pitch), yaw(_yaw) {}
};

// 关键帧结构
struct KeyFrame {
    int id;
    double timestamp;
    Pose6D pose;
    pcl::PointCloud<pcl::PointXYZI>::Ptr cloud;
};

class SCPGONode : public rclcpp::Node {
public:
    SCPGONode() : Node("sc_pgo_node") {
        // 参数声明
        this->declare_parameter("keyframe_meter_gap", 1.0);
        this->declare_parameter("keyframe_deg_gap", 10.0);
        this->declare_parameter("sc_dist_thres", 0.2);
        this->declare_parameter("sc_maximum_radius", 80.0);
        this->declare_parameter("icp_threshold", 0.3);
        this->declare_parameter("loop_noise", 0.01);
        this->declare_parameter("odom_noise", 0.01);
        
        // 获取参数
        keyframe_meter_gap_ = this->get_parameter("keyframe_meter_gap").as_double();
        keyframe_deg_gap_ = this->get_parameter("keyframe_deg_gap").as_double();
        sc_dist_thres_ = this->get_parameter("sc_dist_thres").as_double();
        sc_maximum_radius_ = this->get_parameter("sc_maximum_radius").as_double();
        icp_threshold_ = this->get_parameter("icp_threshold").as_double();
        loop_noise_ = this->get_parameter("loop_noise").as_double();
        odom_noise_val_ = this->get_parameter("odom_noise").as_double();
        
        keyframe_rad_gap_ = keyframe_deg_gap_ * M_PI / 180.0;
        
        // 初始化ScanContext
        sc_manager_.SC_DIST_THRES = sc_dist_thres_;
        sc_manager_.PC_MAX_RADIUS = sc_maximum_radius_;
        
        // 初始化GTSAM
        initializeGTSAM();
        
        // 订阅者
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/Odometry", 10, 
            std::bind(&SCPGONode::odomCallback, this, std::placeholders::_1));
        
        cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/cloud_registered", 10,
            std::bind(&SCPGONode::cloudCallback, this, std::placeholders::_1));
        
        // 发布者
        path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/sc_pgo/path", 10);
        optimized_path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/sc_pgo/optimized_path", 10);
        loop_marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("/sc_pgo/loop_marker", 10);
        correction_pub_ = this->create_publisher<geometry_msgs::msg::TransformStamped>("/sc_pgo/correction_delta", 10);
        
        // TF广播器
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        
        // 降采样滤波器
        downsize_filter_.setLeafSize(0.5f, 0.5f, 0.5f);
        
        RCLCPP_INFO(this->get_logger(), "SC-PGO Node started");
        RCLCPP_INFO(this->get_logger(), "Parameters: keyframe_gap=%.1fm, %.1fdeg, sc_dist_thres=%.3f",
                    keyframe_meter_gap_, keyframe_deg_gap_, sc_dist_thres_);
    }

private:
    // 初始化GTSAM
    void initializeGTSAM() {
        gtsam::ISAM2Params isam_params;
        isam_params.relinearizeThreshold = 0.01;
        isam_params.relinearizeSkip = 1;
        isam_ = std::make_unique<gtsam::ISAM2>(isam_params);
        
        // 噪声模型
        prior_noise_ = noiseModel::Diagonal::Variances(
            (gtsam::Vector(6) << 1e-6, 1e-6, 1e-6, 1e-6, 1e-6, 1e-6).finished());
        odom_noise_ = noiseModel::Diagonal::Variances(
            (gtsam::Vector(6) << odom_noise_val_, odom_noise_val_, odom_noise_val_, 
             odom_noise_val_, odom_noise_val_, odom_noise_val_).finished());
        robust_loop_noise_ = noiseModel::Robust::Create(
            noiseModel::mEstimator::Huber::Create(1.0), odom_noise_);
    }
    
    // Pose6D转GTSAM Pose3
    gtsam::Pose3 pose6DtoGTSAMPose3(const Pose6D& p) {
        return gtsam::Pose3(
            gtsam::Rot3::RzRyRx(p.roll, p.pitch, p.yaw),
            gtsam::Point3(p.x, p.y, p.z));
    }
    
    // 检查是否是关键帧
    bool isKeyframe(const Pose6D& current_pose) {
        if (keyframes_.empty()) {
            return true;
        }
        
        const auto& last_kf = keyframes_.back();
        
        // 计算距离
        double dx = current_pose.x - last_kf.pose.x;
        double dy = current_pose.y - last_kf.pose.y;
        double dz = current_pose.z - last_kf.pose.z;
        double distance = std::sqrt(dx*dx + dy*dy + dz*dz);
        
        // 计算角度差
        double droll = std::abs(current_pose.roll - last_kf.pose.roll);
        double dpitch = std::abs(current_pose.pitch - last_kf.pose.pitch);
        double dyaw = std::abs(current_pose.yaw - last_kf.pose.yaw);
        
        // 角度归一化到[-pi, pi]
        if (droll > M_PI) droll = 2*M_PI - droll;
        if (dpitch > M_PI) dpitch = 2*M_PI - dpitch;
        if (dyaw > M_PI) dyaw = 2*M_PI - dyaw;
        
        double angle = std::max({droll, dpitch, dyaw});
        
        return distance > keyframe_meter_gap_ || angle > keyframe_rad_gap_;
    }
    
    // 添加关键帧
    void addKeyframe(const Pose6D& pose, const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud, double timestamp) {
        KeyFrame kf;
        kf.id = keyframes_.size();
        kf.timestamp = timestamp;
        kf.pose = pose;
        kf.cloud = cloud;
        
        keyframes_.push_back(kf);
        
        RCLCPP_INFO(this->get_logger(), "关键帧 %d (共%ld帧): [%.0f, %.0f, %.0f] mm",
                    kf.id, keyframes_.size(),
                    kf.pose.x * 1000, kf.pose.y * 1000, kf.pose.z * 1000);
        
        // 添加到GTSAM图
        addToGTSAM(kf);
        
        // 检测回环
        detectLoopClosure(kf);
    }
    
    // 添加到GTSAM图
    void addToGTSAM(const KeyFrame& kf) {
        gtsam::Pose3 pose = pose6DtoGTSAMPose3(kf.pose);
        
        if (kf.id == 0) {
            // 第一个关键帧，添加先验因子
            gt_sam_graph_.add(PriorFactor<Pose3>(Symbol('x', 0), pose, prior_noise_));
            initial_estimate_.insert(Symbol('x', 0), pose);
        } else {
            // 添加里程计因子
            const auto& prev_kf = keyframes_[kf.id - 1];
            gtsam::Pose3 prev_pose = pose6DtoGTSAMPose3(prev_kf.pose);
            gtsam::Pose3 relative_pose = prev_pose.between(pose);
            
            gt_sam_graph_.add(BetweenFactor<Pose3>(
                Symbol('x', kf.id - 1), Symbol('x', kf.id), 
                relative_pose, odom_noise_));
            initial_estimate_.insert(Symbol('x', kf.id), pose);
        }
        
        // 优化
        if (kf.id > 0) {
            isam_->update(gt_sam_graph_, initial_estimate_);
            isam_current_estimate_ = isam_->calculateEstimate();
            gt_sam_graph_.resize(0);
            initial_estimate_.clear();
        }
    }
    
    // 检测回环
    void detectLoopClosure(const KeyFrame& current_kf) {
        if (keyframes_.size() < 2) {
            return;
        }
        
        // 添加到ScanContext
        sc_manager_.makeAndSaveScancontextAndKeys(*current_kf.cloud);
        
        // 检测回环
        auto detect_result = sc_manager_.detectLoopClosureID();
        
        int loop_id = detect_result.first;
        double sc_dist = detect_result.second;
        
        if (loop_id >= 0 && sc_dist < sc_dist_thres_) {
            RCLCPP_INFO(this->get_logger(), 
                        "回环检测: 帧%d ≈ 帧%d, 偏航差: %.1f°",
                        current_kf.id, loop_id, sc_dist * 180.0 / M_PI);
            
            // ICP验证
            if (verifyLoopWithICP(current_kf, keyframes_[loop_id])) {
                // 添加回环约束
                addLoopClosureConstraint(current_kf.id, loop_id);
            }
        }
    }
    
    // ICP验证回环
    bool verifyLoopWithICP(const KeyFrame& current_kf, const KeyFrame& matched_kf) {
        pcl::PointCloud<pcl::PointXYZI>::Ptr current_cloud(new pcl::PointCloud<pcl::PointXYZI>);
        pcl::PointCloud<pcl::PointXYZI>::Ptr matched_cloud(new pcl::PointCloud<pcl::PointXYZI>);
        
        // 降采样
        downsize_filter_.setInputCloud(current_kf.cloud);
        downsize_filter_.filter(*current_cloud);
        
        downsize_filter_.setInputCloud(matched_kf.cloud);
        downsize_filter_.filter(*matched_cloud);
        
        // ICP配准
        pcl::IterativeClosestPoint<pcl::PointXYZI, pcl::PointXYZI> icp;
        icp.setMaxCorrespondenceDistance(icp_threshold_ * 2);
        icp.setMaximumIterations(50);
        icp.setTransformationEpsilon(1e-6);
        icp.setEuclideanFitnessEpsilon(1e-6);
        
        icp.setInputSource(current_cloud);
        icp.setInputTarget(matched_cloud);
        
        pcl::PointCloud<pcl::PointXYZI>::Ptr aligned(new pcl::PointCloud<pcl::PointXYZI>);
        icp.align(*aligned);
        
        if (icp.hasConverged() && icp.getFitnessScore() < icp_threshold_) {
            RCLCPP_INFO(this->get_logger(), "✓ ICP验证通过, 匹配误差: %.3f", 
                        icp.getFitnessScore());
            return true;
        }
        
        return false;
    }
    
    // 添加回环约束
    void addLoopClosureConstraint(int from_id, int to_id) {
        const auto& from_kf = keyframes_[from_id];
        const auto& to_kf = keyframes_[to_id];
        
        gtsam::Pose3 from_pose = pose6DtoGTSAMPose3(from_kf.pose);
        gtsam::Pose3 to_pose = pose6DtoGTSAMPose3(to_kf.pose);
        gtsam::Pose3 relative_pose = to_pose.between(from_pose);
        
        gt_sam_graph_.add(BetweenFactor<Pose3>(
            Symbol('x', to_id), Symbol('x', from_id), 
            relative_pose, robust_loop_noise_));
        
        // 优化
        isam_->update(gt_sam_graph_, initial_estimate_);
        isam_current_estimate_ = isam_->calculateEstimate();
        gt_sam_graph_.resize(0);
        initial_estimate_.clear();
        
        // 打印优化摘要
        size_t num_poses = isam_current_estimate_.size();
        const gtsam::Pose3& last_pose = isam_current_estimate_.at<gtsam::Pose3>(
            gtsam::Symbol('x', keyframes_.size() - 1));
        RCLCPP_INFO(this->get_logger(), 
                    "优化完成: %zu个关键帧, 最新位姿 [%.0f, %.0f, %.0f] mm",
                    num_poses,
                    last_pose.translation().x() * 1000,
                    last_pose.translation().y() * 1000,
                    last_pose.translation().z() * 1000);
        
        // 发布修正偏移量 delta = 优化后位姿 - 原始位姿
        publishCorrectionDelta(from_id, from_kf.pose);
        
        // 发布优化后的路径
        publishOptimizedPath();
        
        // 发布回环标记
        publishLoopMarker(from_kf.pose, to_kf.pose, from_id, to_id);
        
        loop_count_++;
        RCLCPP_INFO(this->get_logger(), "✓ 回环约束 %d→%d 已加入位姿图 (共%d个回环)",
                    from_id, to_id, loop_count_);
    }
    
    // 发布路径
    void publishPath() {
        nav_msgs::msg::Path path;
        path.header.stamp = this->now();
        path.header.frame_id = "map";
        
        for (const auto& kf : keyframes_) {
            geometry_msgs::msg::PoseStamped pose_stamped;
            pose_stamped.header = path.header;
            pose_stamped.pose.position.x = kf.pose.x;
            pose_stamped.pose.position.y = kf.pose.y;
            pose_stamped.pose.position.z = kf.pose.z;
            
            // 欧拉角转四元数
            Eigen::Quaterniond quat = Eigen::AngleAxisd(kf.pose.yaw, Eigen::Vector3d::UnitZ()) *
                                      Eigen::AngleAxisd(kf.pose.pitch, Eigen::Vector3d::UnitY()) *
                                      Eigen::AngleAxisd(kf.pose.roll, Eigen::Vector3d::UnitX());
            pose_stamped.pose.orientation.w = quat.w();
            pose_stamped.pose.orientation.x = quat.x();
            pose_stamped.pose.orientation.y = quat.y();
            pose_stamped.pose.orientation.z = quat.z();
            
            path.poses.push_back(pose_stamped);
        }
        
        path_pub_->publish(path);
    }
    
    // 发布优化后的路径
    void publishOptimizedPath() {
        nav_msgs::msg::Path path;
        path.header.stamp = this->now();
        path.header.frame_id = "map";
        
        for (const auto& key_value : isam_current_estimate_) {
            auto p = dynamic_cast<const gtsam::GenericValue<gtsam::Pose3>*>(&key_value.value);
            if (!p) continue;
            
            const gtsam::Pose3& pose = p->value();
            
            geometry_msgs::msg::PoseStamped pose_stamped;
            pose_stamped.header = path.header;
            pose_stamped.pose.position.x = pose.translation().x();
            pose_stamped.pose.position.y = pose.translation().y();
            pose_stamped.pose.position.z = pose.translation().z();
            
            Eigen::Quaterniond quat(pose.rotation().matrix());
            pose_stamped.pose.orientation.w = quat.w();
            pose_stamped.pose.orientation.x = quat.x();
            pose_stamped.pose.orientation.y = quat.y();
            pose_stamped.pose.orientation.z = quat.z();
            
            path.poses.push_back(pose_stamped);
        }
        
        optimized_path_pub_->publish(path);
    }
    
    // 发布回环标记
    void publishLoopMarker(const Pose6D& pose1, const Pose6D& pose2, int id1, int id2) {
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = "map";
        marker.header.stamp = this->now();
        marker.ns = "loop_closure";
        marker.id = id1 * 1000 + id2;
        marker.type = visualization_msgs::msg::Marker::LINE_LIST;
        marker.action = visualization_msgs::msg::Marker::ADD;
        
        marker.scale.x = 0.1;
        marker.color.r = 1.0;
        marker.color.g = 0.0;
        marker.color.b = 0.0;
        marker.color.a = 0.8;
        
        geometry_msgs::msg::Point p1, p2;
        p1.x = pose1.x;
        p1.y = pose1.y;
        p1.z = pose1.z;
        
        p2.x = pose2.x;
        p2.y = pose2.y;
        p2.z = pose2.z;
        
        marker.points.push_back(p1);
        marker.points.push_back(p2);
        
        loop_marker_pub_->publish(marker);
    }
    
    // 发布修正偏移量
    void publishCorrectionDelta(int kf_id, const Pose6D& raw_pose) {
        gtsam::Symbol sym('x', kf_id);
        if (!isam_current_estimate_.exists(sym)) {
            return;
        }

        const gtsam::Pose3& corrected = isam_current_estimate_.at<gtsam::Pose3>(sym);

        double dx = corrected.translation().x() - raw_pose.x;
        double dy = corrected.translation().y() - raw_pose.y;
        double dz = corrected.translation().z() - raw_pose.z;

        // 计算偏航角修正
        gtsam::Vector3 rpy = corrected.rotation().rpy();
        double dyaw = rpy[2] - raw_pose.yaw;
        while (dyaw > M_PI) dyaw -= 2 * M_PI;
        while (dyaw < -M_PI) dyaw += 2 * M_PI;

        geometry_msgs::msg::TransformStamped msg;
        msg.header.stamp = this->now();
        msg.header.frame_id = "map";
        msg.child_frame_id = "correction_delta";

        msg.transform.translation.x = dx;
        msg.transform.translation.y = dy;
        msg.transform.translation.z = dz;

        Eigen::Quaterniond quat(Eigen::AngleAxisd(dyaw, Eigen::Vector3d::UnitZ()));
        msg.transform.rotation.w = quat.w();
        msg.transform.rotation.x = quat.x();
        msg.transform.rotation.y = quat.y();
        msg.transform.rotation.z = quat.z();

        correction_pub_->publish(msg);

        RCLCPP_INFO(this->get_logger(),
                    "修正偏移: [%.0f, %.0f, %.0f] mm, 偏航 %.1f°",
                    dx * 1000, dy * 1000, dz * 1000, dyaw * 180.0 / M_PI);
    }

    // 广播TF
    void broadcastTF() {
        if (keyframes_.empty()) {
            return;
        }
        
        const auto& current_pose = keyframes_.back().pose;
        
        geometry_msgs::msg::TransformStamped transform;
        transform.header.stamp = this->now();
        transform.header.frame_id = "map";
        transform.child_frame_id = "base_link";
        
        transform.transform.translation.x = current_pose.x;
        transform.transform.translation.y = current_pose.y;
        transform.transform.translation.z = current_pose.z;
        
        Eigen::Quaterniond quat = Eigen::AngleAxisd(current_pose.yaw, Eigen::Vector3d::UnitZ()) *
                                  Eigen::AngleAxisd(current_pose.pitch, Eigen::Vector3d::UnitY()) *
                                  Eigen::AngleAxisd(current_pose.roll, Eigen::Vector3d::UnitX());
        transform.transform.rotation.w = quat.w();
        transform.transform.rotation.x = quat.x();
        transform.transform.rotation.y = quat.y();
        transform.transform.rotation.z = quat.z();
        
        tf_broadcaster_->sendTransform(transform);
    }
    
    // 回调函数
    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        
        // 提取位姿
        Pose6D pose;
        pose.x = msg->pose.pose.position.x;
        pose.y = msg->pose.pose.position.y;
        pose.z = msg->pose.pose.position.z;
        
        Eigen::Quaterniond quat(
            msg->pose.pose.orientation.w,
            msg->pose.pose.orientation.x,
            msg->pose.pose.orientation.y,
            msg->pose.pose.orientation.z
        );
        Eigen::Vector3d euler = quat.toRotationMatrix().eulerAngles(2, 1, 0);
        pose.yaw = euler[0];
        pose.pitch = euler[1];
        pose.roll = euler[2];
        
        current_pose_ = pose;
        current_timestamp_ = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
        
        has_odom_ = true;
    }
    
    void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        
        if (!has_odom_) {
            return;
        }
        
        // 转换点云
        pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>);
        pcl::fromROSMsg(*msg, *cloud);
        
        // 检查是否是关键帧
        if (isKeyframe(current_pose_)) {
            addKeyframe(current_pose_, cloud, current_timestamp_);
            publishPath();
        }
        
        // 广播TF
        broadcastTF();
    }
    
    // 成员变量
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
    
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr optimized_path_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr loop_marker_pub_;
    rclcpp::Publisher<geometry_msgs::msg::TransformStamped>::SharedPtr correction_pub_;
    
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    
    std::mutex mutex_;
    
    std::vector<KeyFrame> keyframes_;
    
    Pose6D current_pose_;
    double current_timestamp_ = 0.0;
    bool has_odom_ = false;
    
    // 参数
    double keyframe_meter_gap_;
    double keyframe_deg_gap_;
    double keyframe_rad_gap_;
    double sc_dist_thres_;
    double sc_maximum_radius_;
    double icp_threshold_;
    double loop_noise_;
    double odom_noise_val_;
    
    // ScanContext
    SCManager sc_manager_;
    pcl::VoxelGrid<pcl::PointXYZI> downsize_filter_;
    
    // GTSAM
    std::unique_ptr<gtsam::ISAM2> isam_;
    gtsam::NonlinearFactorGraph gt_sam_graph_;
    gtsam::Values initial_estimate_;
    gtsam::Values isam_current_estimate_;
    
    noiseModel::Diagonal::shared_ptr prior_noise_;
    noiseModel::Diagonal::shared_ptr odom_noise_;
    noiseModel::Base::shared_ptr robust_loop_noise_;
    
    int loop_count_ = 0;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SCPGONode>());
    rclcpp::shutdown();
    return 0;
}
