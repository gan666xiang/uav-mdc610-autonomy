#include "lidar_detection/navigation/planning_coordinate_transformer.h"
#include <cmath>

namespace lidar_detection {

void PlanningCoordinateTransformer::setExtrinsic(const LidarExtrinsic& extrinsic) {
    extrinsic_ = extrinsic;
    extrinsic_ready_ = extrinsic.valid;
}

void PlanningCoordinateTransformer::setNavState(const NavState& nav_state) {
    nav_state_ = nav_state;
    nav_ready_ = nav_state.nav_valid;
}

bool PlanningCoordinateTransformer::isReady() const {
    return extrinsic_ready_ && nav_ready_;
}

bool PlanningCoordinateTransformer::isExtrinsicReady() const {
    return extrinsic_ready_;
}

bool PlanningCoordinateTransformer::isNavReady() const {
    return nav_ready_;
}

bool PlanningCoordinateTransformer::transformPointAndVelocityFromLidarToPlanning(
    const Eigen::Vector3d& p_lidar,
    const Eigen::Vector3d& v_lidar,
    PlanningFramePoint* out) const {

    if (out == nullptr) {
        return false;
    }
    if (!isReady()) {
        out->valid = false;
        return false;
    }

    // 1) lidar -> body
    const Eigen::Vector3d p_body =
        extrinsic_.R_body_lidar * p_lidar + extrinsic_.t_body_lidar;
    const Eigen::Vector3d v_body =
        extrinsic_.R_body_lidar * v_lidar;

    // 2) body -> planning local ENU by rotation matrix + UAV ENU translation
    const Eigen::Vector3d p_local_enu =
        nav_state_.R_enu_body * p_body + nav_state_.uav_pos_enu_abs;
    const Eigen::Vector3d v_local_enu =
        nav_state_.R_enu_body * v_body;

    // 当前雷达直接复用规划侧已经定义好的relative ENU，不再重复减起飞点
    out->position_local_enu = p_local_enu;
    out->velocity_local_enu = v_local_enu;
    out->debug_sample.valid = true;
    out->debug_sample.position_lidar = p_lidar;
    out->debug_sample.position_body = p_body;
    out->debug_sample.position_local_enu = p_local_enu;
    out->debug_sample.uav_position_local_enu = nav_state_.uav_pos_enu_abs;
    out->valid = true;
    return true;
}

bool PlanningCoordinateTransformer::TransformYawToPlanningFrame(
    float yaw_lidar,
    float* yaw_local_enu) const {
    if (yaw_local_enu == nullptr) {
        return false;
    }

    // Transformer must have valid nav state and lidar extrinsic ready.
    if (!isReady()) {
        return false;
    }

    // Build a unit heading vector in lidar frame from raw lidar yaw.
    const Eigen::Vector3d heading_lidar(
        std::cos(static_cast<double>(yaw_lidar)),
        std::sin(static_cast<double>(yaw_lidar)),
        0.0);

    // Rotate heading from lidar frame to body frame.
    const Eigen::Vector3d heading_body =
        extrinsic_.R_body_lidar * heading_lidar;

    // Rotate heading from body frame to planner/nav local_enu using R_enu_body.
    const Eigen::Vector3d heading_enu =
        nav_state_.R_enu_body * heading_body;

    // Only keep horizontal heading in local_enu.
    const double hx = heading_enu.x();
    const double hy = heading_enu.y();

    if (!std::isfinite(hx) || !std::isfinite(hy)) {
        return false;
    }

    if (std::abs(hx) < 1e-6 && std::abs(hy) < 1e-6) {
        return false;
    }

    *yaw_local_enu = static_cast<float>(std::atan2(hy, hx));
    return true;
}

}  // namespace lidar_detection
