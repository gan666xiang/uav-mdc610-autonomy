#include "data_converter.h"
#include <cmath>

namespace mdc {
namespace lidar_det_base {

uint32_t DataConverter::next_object_id_ = 1;
uint32_t DataConverter::sequence_ = 0;
std::mutex DataConverter::id_mutex_;

void DataConverter::getCurrentTime(ara::common::CommonTime& time) {
    auto now = std::chrono::system_clock::now().time_since_epoch();
    auto sec = std::chrono::duration_cast<std::chrono::seconds>(now).count();
    auto nsec = std::chrono::duration_cast<std::chrono::nanoseconds>(
        now - std::chrono::seconds(sec)).count();

    time.sec = static_cast<uint32_t>(sec);
    time.nsec = static_cast<uint32_t>(nsec);
}

uint32_t DataConverter::generateUniqueId() {
    std::lock_guard<std::mutex> lock(id_mutex_);
    uint32_t id = next_object_id_++;
    if (next_object_id_ == 0) {
        next_object_id_ = 1;  // 避免ID为0（如果需要）
    }
    return id;
}

uint32_t DataConverter::getNextSequence() {
    std::lock_guard<std::mutex> lock(id_mutex_);
    return ++sequence_;
}

void DataConverter::TrackedObstacleToObject3d(
    const TrackedObstacle& tracked_obs,
    adsfi::Object3d& object3d) {

    // ========== 基本信息 ==========
    // 使用TrackedObstacle的ID，如果为0则生成新ID
    object3d.id = (tracked_obs.id > 0) ? tracked_obs.id : generateUniqueId();
    object3d.existProb = ::Double(1.0);  // 确信度
    getCurrentTime(object3d.timeCreation);

    // ========== 类别信息 ==========
    object3d.cls = ::UInt8(static_cast<uint8_t>(tracked_obs.type));  // 障碍物类型
    object3d.clsConfidence = ::Double(0.9);  // 默认置信度
    object3d.clsDescription = ::String("obstacle");

    // Velocity output is intentionally zeroed in current implementation. 
    // Reason: 
    // - tracked_obs.local_enu_vx/local_enu_vy/local_enu_vz are not a validated absolute obstacle velocity in planner/nav local_enu 
    // - current code path does not compensate platform translational motion or rotational motion 
    // - current planner-facing primary fields are obstacle center and size 
    object3d.velocity.x = ::Double(0.0); 
    object3d.velocity.y = ::Double(0.0); 
    object3d.velocity.z = ::Double(0.0); 
 
    // absVelocity is also forced to zero because current implementation does not provide 
    // a separately validated absolute obstacle velocity estimate. 
    object3d.absVelocity.x = ::Double(0.0); 
    object3d.absVelocity.y = ::Double(0.0); 
    object3d.absVelocity.z = ::Double(0.0);

    // ========== 加速度（暂时设为0） ==========
    object3d.acceleration.x = ::Double(0.0);
    object3d.acceleration.y = ::Double(0.0);
    object3d.acceleration.z = ::Double(0.0);

    // ========== 坐标系标识 ==========
    object3d.coordinate = ::String("local_enu");  // 规划局部 ENU 坐标系

    // ========== 3D边界框 (Rect3d) ==========
    // 中心点坐标
    // 中心点坐标（规划局部 ENU）
    object3d.rect3d.center.x = ::Double(tracked_obs.local_enu_x);
    object3d.rect3d.center.y = ::Double(tracked_obs.local_enu_y);
    object3d.rect3d.center.z = ::Double(tracked_obs.local_enu_z);

    // 协方差（暂时设为0）
    object3d.rect3d.centerCovariance.x = ::Double(0.0);
    object3d.rect3d.centerCovariance.y = ::Double(0.0);
    object3d.rect3d.centerCovariance.z = ::Double(0.0);

    // 尺寸
    object3d.rect3d.size.x = ::Double(tracked_obs.dx);  // length
    object3d.rect3d.size.y = ::Double(tracked_obs.dy);  // width
    object3d.rect3d.size.z = ::Double(tracked_obs.dz);  // height

    // 尺寸协方差（暂时设为0）
    object3d.rect3d.sizeCovariance.x = ::Double(0.0);
    object3d.rect3d.sizeCovariance.y = ::Double(0.0);
    object3d.rect3d.sizeCovariance.z = ::Double(0.0);

    // Orientation is output in planner/nav local_enu. 
    // local_enu_yaw is computed from raw lidar yaw through the same rotation chain 
    // used for lidar->body->local_enu coordinate transformation. 
    object3d.rect3d.orientation.x = ::Double(tracked_obs.local_enu_yaw); 
    object3d.rect3d.orientation.y = ::Double(0.0); 
    object3d.rect3d.orientation.z = ::Double(0.0); 
 
    // Orientation covariance remains zero because current implementation does not provide
    // an estimated uncertainty for local_enu_yaw.
    object3d.rect3d.orientationCovariance.x = ::Double(0.0); 
    object3d.rect3d.orientationCovariance.y = ::Double(0.0); 
    object3d.rect3d.orientationCovariance.z = ::Double(0.0);

    // 角点（清空，如果不使用凸包）
    object3d.rect3d.corners.clear();

    // ========== 其他标志位 ==========
    object3d.cipvFlag = ::UInt8(0);       // 切入路径标志
    object3d.cameraStatus = ::UInt8(0);  // 相机状态
    object3d.blinkerStatus = ::UInt8(0); // 转向灯状态
}

// Convert tracked obstacles into Object3dArray for planner consumption.
//
// Current contract:
// - rect3d.center is output in planner/nav local_enu
// - rect3d.size is output as obstacle box dimensions in meters
// - header.frameId is fixed to local_enu
//
// Current planner-facing primary fields are center and size.
// Obstacles with invalid local_enu position or invalid size are dropped here.
std::shared_ptr<adsfi::Object3dArray> DataConverter::TrackedObstaclesToObject3dArray(
    const std::vector<TrackedObstacle>& tracked_obstacles) {

    auto object3d_array = std::make_shared<adsfi::Object3dArray>();

    // ========== 设置Header ==========
    getCurrentTime(object3d_array->header.stamp);
    object3d_array->header.seq = getNextSequence();
    // Current implementation outputs obstacle centers and sizes only in planner/nav local_enu.
    object3d_array->header.frameId = ::String("local_enu");

        // ========== 添加障碍物 ==========
    object3d_array->object.clear();
    for (const auto& tracked_obs : tracked_obstacles) {
        if (!tracked_obs.local_enu_valid) {
            continue;
        }

        const double x = tracked_obs.local_enu_x;
        const double y = tracked_obs.local_enu_y;
        const double z = tracked_obs.local_enu_z;

        const double raw_dx = tracked_obs.dx;
        const double raw_dy = tracked_obs.dy;
        const double raw_dz = tracked_obs.dz;

        // Normalize planner-facing obstacle box dimensions:
        // use a stable horizontal size convention to avoid x/y swapping caused by box heading changes.
        const double dx = std::max(raw_dx, raw_dy);
        const double dy = std::min(raw_dx, raw_dy);
        const double dz = raw_dz;

        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
            std::cerr << "[DataConverter] Drop obstacle due to non-finite position: "
                      << "id=" << tracked_obs.id
                      << ", x=" << x << ", y=" << y << ", z=" << z << std::endl;
            continue;
        }

        if (std::abs(x) > 1000.0 || std::abs(y) > 1000.0 || std::abs(z) > 500.0) {
            std::cerr << "[DataConverter] Drop obstacle due to out-of-range position: "
                      << "id=" << tracked_obs.id
                      << ", x=" << x << ", y=" << y << ", z=" << z << std::endl;
            continue;
        }

        if (!std::isfinite(dx) || !std::isfinite(dy) || !std::isfinite(dz)) {
            std::cerr << "[DataConverter] Drop obstacle due to non-finite size: "
                      << "id=" << tracked_obs.id
                      << ", dx=" << dx << ", dy=" << dy << ", dz=" << dz << std::endl;
            continue;
        }

        if (dx < 0.05 || dy < 0.05 || dz < 0.05 ||
            dx > 50.0 || dy > 50.0 || dz > 50.0) {
            std::cerr << "[DataConverter] Drop obstacle due to invalid size range: "
                      << "id=" << tracked_obs.id
                      << ", dx=" << dx << ", dy=" << dy << ", dz=" << dz << std::endl;
            continue;
        }

        TrackedObstacle output_obs = tracked_obs;
        output_obs.dx = dx;
        output_obs.dy = dy;
        output_obs.dz = dz;

        adsfi::Object3d object3d;

        // output_obs.dx/dy/dz are forwarded as planner-facing obstacle box dimensions in meters.
        // Only obstacles with validated local_enu position and validated size reach this point.
        TrackedObstacleToObject3d(output_obs, object3d);

        object3d_array->object.push_back(object3d);
    }

    return object3d_array;
}

} // namespace lidar_det_base
} // namespace mdc