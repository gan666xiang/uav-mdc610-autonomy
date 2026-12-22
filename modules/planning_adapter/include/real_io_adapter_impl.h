/**
 * @file real_io_adapter_impl.h
 * @brief 实机模式IO适配器实现（适配DDS数据源）
 * @date 2025-12-25
 */

#ifndef REAL_IO_ADAPTER_IMPL_H
#define REAL_IO_ADAPTER_IMPL_H

#include "plan_manage/io_adapter.h"
#include "adsfi/impl_type_object3darray.h"
#include "adsfi/impl_type_planningresultforcontrol.h"
#include "mdc/planning_base_copy/integrated_inertial_parser.h"
#include <memory>
#include <mutex>
#include <chrono>

namespace mdc {
namespace planning_base_copy {

/**
 * @brief 实机模式IO适配器
 *
 * 将DDS数据源（IntegratedInertialParser, Object3dArrayIntfClient）
 * 适配到EgoPlanner的IOAdapter接口，使EgoPlanner可以运行在实机环境
 */
class RealIOAdapterImpl : public IOAdapter {
public:
    using Ptr = std::shared_ptr<RealIOAdapterImpl>;

    /**
     * @brief 构造函数
     * @param inertial_parser 惯导数据解析器
     */
    explicit RealIOAdapterImpl(std::shared_ptr<IntegratedInertialParser> inertial_parser);

    /**
     * @brief 析构函数
     */
    ~RealIOAdapterImpl() override = default;

    // === IOAdapter接口实现 ===

    /**
     * @brief 获取惯导数据（从IntegratedInertialParser读取）
     */
    PlanningInertialData_t GetInertialData() override;

    /**
     * @brief 获取障碍物数据（从缓存读取）
     */
    std::vector<ego_planner::Object3d> GetObstacles() override;

    /**
     * @brief 获取遥控器状态（实机模式默认返回已解锁）
     */
    RCData_t GetRCStatus() override;

    /**
     * @brief 检查感知传感器是否健康
     */
    bool IsSensorActive() const override;

    /**
     * @brief 检查惯导是否健康
     */
    bool IsINSActive() const override;

    /**
     * @brief 发送控制指令（缓存结果供DDS输出）
     */
    void SendCommand(const Eigen::Vector3d& pos,
                     const Eigen::Vector3d& vel,
                     const Eigen::Vector3d& acc,
                     double yaw,
                     int command_id) override;

    /**
     * @brief 发送Body Frame控制指令
     */
    void SendBodyControlCommand(const Eigen::Vector3d& target_vel_body,
                                double target_yaw_error,
                                int command_id) override;

    // === 扩展接口（用于DDS数据输入） ===

    /**
     * @brief 更新障碍物数据（从DDS回调中调用）
     * @param obstacles SCFI格式的障碍物数组
     */
    void UpdateObstacles(const adsfi::Objec3dVector& obstacles);

    /**
     * @brief 获取最新的控制指令（供DDS输出线程调用）
     * @param cmd 输出的控制指令
     * @return true: 有新指令, false: 无新指令
     */
    bool GetLatestControlCommand(adsfi::PlanningResultForControl& cmd);

    /**
     * @brief 标记控制指令已处理
     */
    void MarkControlCommandProcessed();

    /**
     * @brief 设置传感器健康状态
     */
    void SetSensorHealth(bool healthy);

    /**
     * @brief 设置惯导健康状态
     */
    void SetINSHealth(bool healthy);

private:
    // 数据源
    std::shared_ptr<IntegratedInertialParser> inertial_parser_;

    // 障碍物缓存
    std::vector<ego_planner::Object3d> obstacles_;
    mutable std::mutex obstacles_mutex_;
    std::chrono::steady_clock::time_point last_obstacle_update_;

    // 控制指令缓存（供DDS输出）
    adsfi::PlanningResultForControl latest_control_cmd_;
    mutable std::mutex control_cmd_mutex_;
    bool has_new_control_cmd_{false};

    // 传感器健康状态
    bool sensor_healthy_{true};
    bool ins_healthy_{true};
    std::chrono::steady_clock::time_point last_ins_update_;
    mutable std::mutex ins_update_mutex_;  // 保护 last_ins_update_ 的互斥锁

    // 超时阈值
    static constexpr double OBSTACLE_TIMEOUT_MS = 1000.0;   // 障碍物数据超时（1000ms = 1秒）
    static constexpr double INS_TIMEOUT_MS = 1000.0;        // 惯导数据超时（1000ms = 1秒）
};

}  // namespace planning_base_copy
}  // namespace mdc

#endif  // REAL_IO_ADAPTER_IMPL_H
