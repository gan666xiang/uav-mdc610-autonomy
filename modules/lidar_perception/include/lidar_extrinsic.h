#pragma once
#include <Eigen/Dense>
#include <Eigen/Geometry>

namespace lidar_detection {

struct LidarExtrinsic {
    bool valid = false;

    // lidar -> body
    Eigen::Matrix3d R_body_lidar = Eigen::Matrix3d::Identity();
    Eigen::Vector3d t_body_lidar = Eigen::Vector3d::Zero();
};

LidarExtrinsic BuildLidarExtrinsicFromRPYDeg(
    float tx, float ty, float tz,
    float roll_deg, float pitch_deg, float yaw_deg);

}  // namespace lidar_detection