#pragma once
#include <Eigen/Dense>

namespace lidar_detection {

struct NavState {
    bool nav_valid = false;
    bool takeoff_valid = false;

    // 无人机当前绝对ENU位置
    Eigen::Vector3d uav_pos_enu_abs = Eigen::Vector3d::Zero();

    // 把 body 系向量转到 ENU 系
    Eigen::Matrix3d R_enu_body = Eigen::Matrix3d::Identity();

    // 起飞点绝对 ENU 位置
    Eigen::Vector3d takeoff_pos_enu_abs = Eigen::Vector3d::Zero();

    // 当前速度（可选）
    Eigen::Vector3d uav_vel_enu_abs = Eigen::Vector3d::Zero();

    // 时间戳（可选）
    double timestamp = 0.0;
};

}  // namespace lidar_detection