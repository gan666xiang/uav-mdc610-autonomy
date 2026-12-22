#include "lidar_detection/navigation/lidar_extrinsic.h"
#include <cmath>

namespace lidar_detection {

namespace {
double DegToRad(double deg) {
    return deg * M_PI / 180.0;
}
}

LidarExtrinsic BuildLidarExtrinsicFromRPYDeg(
    float tx, float ty, float tz,
    float roll_deg, float pitch_deg, float yaw_deg) {

    LidarExtrinsic ext;

    const double roll = DegToRad(static_cast<double>(roll_deg));
    const double pitch = DegToRad(static_cast<double>(pitch_deg));
    const double yaw = DegToRad(static_cast<double>(yaw_deg));

    Eigen::AngleAxisd rx(roll, Eigen::Vector3d::UnitX());
    Eigen::AngleAxisd ry(pitch, Eigen::Vector3d::UnitY());
    Eigen::AngleAxisd rz(yaw, Eigen::Vector3d::UnitZ());

    // 这里先约定使用 Z-Y-X（yaw-pitch-roll）顺序构造 lidar -> body 旋转
    ext.R_body_lidar = (rz * ry * rx).toRotationMatrix();
    ext.t_body_lidar = Eigen::Vector3d(
        static_cast<double>(tx),
        static_cast<double>(ty),
        static_cast<double>(tz));
    ext.valid = true;
    return ext;
}

}  // namespace lidar_detection