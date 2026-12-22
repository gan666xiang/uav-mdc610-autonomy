/**
 * @file real_io_adapter_impl.cpp
 * @brief 实机模式IO适配器实现
 * @date 2025-12-25
 */

#include "mdc/planning_base_copy/real_io_adapter_impl.h"
#include "mdc/planning_base_copy/ego_planner_manager.h"
#include "mdc/planning_base_copy_logger.h"
#include <cmath>

namespace mdc {
namespace planning_base_copy {

using LOG_SPACE = PlanningBaseCopyLogger;

RealIOAdapterImpl::RealIOAdapterImpl(std::shared_ptr<IntegratedInertialParser> inertial_parser)
    : inertial_parser_(std::move(inertial_parser)),
      last_obstacle_update_(std::chrono::steady_clock::now()),
      sensor_healthy_(false),
      last_ins_update_(std::chrono::steady_clock::now()) {

    LOG_SPACE::GetLoggerIns("IO_ADAPTER")->LogInfo()
        << "🔌 RealIOAdapter initialized (DDS mode)";
}

PlanningInertialData_t RealIOAdapterImpl::GetInertialData() {
    PlanningInertialData_t data;

    if (!inertial_parser_) {
        LOG_SPACE::GetLoggerIns("IO_ADAPTER")->LogWarn()
            << "⚠️ Inertial parser not available";
        data.position_valid = false;
        return data;
    }

    // 从IntegratedInertialParser读取最新数据
    auto current_data = inertial_parser_->GetCurrentData();

    // 填充数据结构（注意：字段名称需要匹配IntegratedInertialData_t）
    data.timestamp = current_data.timestamp_us;
    data.position_valid = true;  // ENU坐标总是有效的
    data.position_x = current_data.position_enu_x;
    data.position_y = current_data.position_enu_y;
    data.position_z = current_data.position_enu_z;
    data.attitude_valid = true;  // 姿态总是有效的
    data.roll = current_data.roll;
    data.pitch = current_data.pitch;
    data.yaw = current_data.yaw;
    data.velocity_valid = true;  // 速度总是有效的
    // 使用ENU坐标系速度（如果没有则用NED转换）
    data.velocity_x = current_data.velocity_e;   // 东向 = ENU X
    data.velocity_y = current_data.velocity_n;   // 北向 = ENU Y
    data.velocity_z = -current_data.velocity_d;  // 天向 = -地
    // 加速度使用IMU数据
    data.acc_x = current_data.accel_x;
    data.acc_y = current_data.accel_y;
    data.acc_z = current_data.accel_z;

    // 更新时间戳用于超时检测（加锁保护）
    {
        std::lock_guard<std::mutex> lock(ins_update_mutex_);
        last_ins_update_ = std::chrono::steady_clock::now();
    }

    return data;
}

std::vector<ego_planner::Object3d> RealIOAdapterImpl::GetObstacles() {
    std::lock_guard<std::mutex> lock(obstacles_mutex_);

    // 检查数据是否超时
    auto now = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - last_obstacle_update_).count();

    if (elapsed > OBSTACLE_TIMEOUT_MS) {
        LOG_SPACE::GetLoggerIns("IO_ADAPTER")->LogWarn()
            << "⚠️ Obstacle data timeout (" << elapsed << "ms), returning empty";
        sensor_healthy_ = false;
        return {};  // 返回空列表
    }

    return obstacles_;
}

RCData_t RealIOAdapterImpl::GetRCStatus() {
    // 实机模式：默认返回已解锁（假设通过地面站解锁）
    RCData_t rc_data;
    rc_data.is_valid = true;
    rc_data.is_armed = true;  // 实机模式默认解锁
    return rc_data;
}

bool RealIOAdapterImpl::IsSensorActive() const {
    std::lock_guard<std::mutex> lock(obstacles_mutex_);

    // 检查障碍物数据是否超时
    auto now = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - last_obstacle_update_).count();

    return (elapsed < OBSTACLE_TIMEOUT_MS) && sensor_healthy_;
}

bool RealIOAdapterImpl::IsINSActive() const {
    // 检查惯导数据是否超时（加锁保护）
    std::lock_guard<std::mutex> lock(ins_update_mutex_);
    auto now = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - last_ins_update_).count();

    return (elapsed < INS_TIMEOUT_MS) && ins_healthy_;
}

void RealIOAdapterImpl::SendCommand(const Eigen::Vector3d& pos,
                                     const Eigen::Vector3d& vel,
                                     const Eigen::Vector3d& acc,
                                     double yaw,
                                     int command_id) {
    // 将ENU坐标系的控制指令转换为PlanningResultForControl
    adsfi::PlanningResultForControl result;

    // 填充位置（注意：字段名是 xposition, yposition, zposition）
    result.xposition = static_cast<::Int32>(pos.x() * 1000);  // 转换为毫米
    result.yposition = static_cast<::Int32>(pos.y() * 1000);
    result.zposition = static_cast<::Int32>(pos.z() * 1000);

    // 填充速度（注意：字段名是 xspeed, yspeed, zspeed）
    result.xspeed = static_cast<::Int32>(vel.x() * 1000);  // 转换为 mm/s
    result.yspeed = static_cast<::Int32>(vel.y() * 1000);
    result.zspeed = static_cast<::Int32>(vel.z() * 1000);

    // 填充加速度（注意：字段名是 XDis, YDis, ZDis）
    result.XDis = static_cast<::Int32>(acc.x() * 1000);  // 转换为 mm/s²
    result.YDis = static_cast<::Int32>(acc.y() * 1000);
    result.ZDis = static_cast<::Int32>(acc.z() * 1000);

    // 填充航向角（注意：字段名是 heading）
    result.heading = static_cast<::Int32>(yaw * 57.296 * 100);  // rad -> 0.01deg

    // 填充指令ID（使用 FlightStatus 字段）
    result.FlightStatus = static_cast<::UInt32>(command_id);

    // 缓存结果供DDS输出
    {
        std::lock_guard<std::mutex> lock(control_cmd_mutex_);
        latest_control_cmd_ = result;
        has_new_control_cmd_ = true;
    }

    // LOG_SPACE::GetLoggerIns("IO_ADAPTER")->LogDebug()
    //     << "📤 Control command cached: pos=[" << pos.x() << "," << pos.y() << "," << pos.z()
    //     << "], cmd_id=" << command_id;
}

void RealIOAdapterImpl::SendBodyControlCommand(const Eigen::Vector3d& target_vel_body,
                                                double target_yaw_error,
                                                int command_id) {
    // Body Frame控制指令直接转换为PlanningResultForControl
    adsfi::PlanningResultForControl result;

    // Body Frame速度: X-前, Y-右, Z-上
    result.xspeed = static_cast<::Int32>(target_vel_body.x() * 1000);  // 转换为 mm/s
    result.yspeed = static_cast<::Int32>(target_vel_body.y() * 1000);
    result.zspeed = static_cast<::Int32>(target_vel_body.z() * 1000);

    // 航向角误差
    result.heading = static_cast<::Int32>(target_yaw_error * 57.296 * 100);  // rad -> 0.01deg

    // 指令ID
    result.FlightStatus = static_cast<::UInt32>(command_id);

    // 缓存结果供DDS输出
    {
        std::lock_guard<std::mutex> lock(control_cmd_mutex_);
        latest_control_cmd_ = result;
        has_new_control_cmd_ = true;
    }

    // LOG_SPACE::GetLoggerIns("IO_ADAPTER")->LogDebug()
    //     << "📤 Body control command cached: vel_body=[" << target_vel_body.x()
    //     << "," << target_vel_body.y() << "," << target_vel_body.z()
    //     << "], yaw_err=" << target_yaw_error << ", cmd_id=" << command_id;
}

void RealIOAdapterImpl::UpdateObstacles(const adsfi::Objec3dVector& obstacles) {
    std::lock_guard<std::mutex> lock(obstacles_mutex_);

    // 清空旧数据
    obstacles_.clear();

    // 转换SCFI障碍物到EgoPlanner格式
    // 注意：这里需要使用EgoPlannerManager的转换函数
    // 为了解耦，我们在这里直接转换
    for (const auto& scfi_obs : obstacles) {
        ego_planner::Object3d ego_obs;

        // 位置（使用 rect3d 结构）
        ego_obs.rect3d.center.x = scfi_obs.rect3d.center.x;
        ego_obs.rect3d.center.y = scfi_obs.rect3d.center.y;
        ego_obs.rect3d.center.z = scfi_obs.rect3d.center.z;

        // 尺寸（使用 rect3d 结构）
        ego_obs.rect3d.size.x = scfi_obs.rect3d.size.x;
        ego_obs.rect3d.size.y = scfi_obs.rect3d.size.y;
        ego_obs.rect3d.size.z = scfi_obs.rect3d.size.z;

        obstacles_.push_back(ego_obs);
    }

    // 更新时间戳
    last_obstacle_update_ = std::chrono::steady_clock::now();

    // 标记传感器健康
    sensor_healthy_ = true;
}

bool RealIOAdapterImpl::GetLatestControlCommand(adsfi::PlanningResultForControl& cmd) {
    std::lock_guard<std::mutex> lock(control_cmd_mutex_);

    if (!has_new_control_cmd_) {
        return false;
    }

    cmd = latest_control_cmd_;
    return true;
}

void RealIOAdapterImpl::MarkControlCommandProcessed() {
    std::lock_guard<std::mutex> lock(control_cmd_mutex_);
    has_new_control_cmd_ = false;
}

void RealIOAdapterImpl::SetSensorHealth(bool healthy) {
    std::lock_guard<std::mutex> lock(obstacles_mutex_);
    sensor_healthy_ = healthy;
}

void RealIOAdapterImpl::SetINSHealth(bool healthy) {
    ins_healthy_ = healthy;
}

}  // namespace planning_base_copy
}  // namespace mdc
