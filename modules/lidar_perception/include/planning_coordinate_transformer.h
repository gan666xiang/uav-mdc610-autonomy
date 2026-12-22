#pragma once
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include "lidar_detection/navigation/nav_state.h"
#include "lidar_detection/navigation/lidar_extrinsic.h"

namespace lidar_detection {

struct CoordinateDebugSample {
    bool valid = false;
    Eigen::Vector3d position_lidar = Eigen::Vector3d::Zero();
    Eigen::Vector3d position_body = Eigen::Vector3d::Zero();
    Eigen::Vector3d position_local_enu = Eigen::Vector3d::Zero();
    Eigen::Vector3d uav_position_local_enu = Eigen::Vector3d::Zero();
};

struct PlanningFramePoint {
    bool valid = false;
    Eigen::Vector3d position_local_enu = Eigen::Vector3d::Zero();
    Eigen::Vector3d velocity_local_enu = Eigen::Vector3d::Zero();
    CoordinateDebugSample debug_sample;
};

class PlanningCoordinateTransformer {
public:
    PlanningCoordinateTransformer() = default;
    ~PlanningCoordinateTransformer() = default;

    void setExtrinsic(const LidarExtrinsic& extrinsic);
    void setNavState(const NavState& nav_state);

    bool isReady() const;
    bool isExtrinsicReady() const;
    bool isNavReady() const;

    bool transformPointAndVelocityFromLidarToPlanning(
        const Eigen::Vector3d& p_lidar,
        const Eigen::Vector3d& v_lidar,
        PlanningFramePoint* out) const;

    // Convert raw obstacle yaw from lidar frame into planner/nav local_enu yaw.
    // Return false if transform prerequisites are not ready.
    bool TransformYawToPlanningFrame(float yaw_lidar, float* yaw_local_enu) const;

private:
    LidarExtrinsic extrinsic_;
    NavState nav_state_;
    bool extrinsic_ready_ = false;
    bool nav_ready_ = false;
};

}  // namespace lidar_detection
