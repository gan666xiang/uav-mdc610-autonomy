#ifndef GROUND_STATION_MANAGER_H
#define GROUND_STATION_MANAGER_H

#include <memory>
#include <atomic>
#include <thread>
#include <mutex>
#include <functional>
#include <Eigen/Core>

// UDP通信模块
#include "mdc/planning_base_copy/udp_communicator.h"
#include "mdc/planning_base_copy/nclink_protocol.h"

// EgoPlanner相关
#include "mdc/planning_base_copy/ego_planner_manager.h"

namespace mdc {
namespace planning_base_copy {

/**
 * @brief 地面站通信管理器
 *
 * 职责:
 * 1. 管理 UDPCommunicator 生命周期
 * 2. 处理 GCS 指令并转发给 EgoPlannerManager
 * 3. 从 SharedContext 收集遥测数据并发送给 GCS
 * 4. 提供线程安全的数据访问接口
 */
class GroundStationManager {
public:
    using Ptr = std::shared_ptr<GroundStationManager>;

    /**
     * @brief 构造函数
     * @param ego_planner EgoPlanner管理器（用于传递指令和获取遥测数据）
     */
    explicit GroundStationManager(std::shared_ptr<EgoPlannerManager> ego_planner);

    /**
     * @brief 析构函数 - 自动停止通信
     */
    ~GroundStationManager();

    // 禁止拷贝和移动
    GroundStationManager(const GroundStationManager&) = delete;
    GroundStationManager& operator=(const GroundStationManager&) = delete;

    /**
     * @brief 初始化地面站通信
     * @param local_ip 本地IP地址（默认 "192.168.16.116" MDC设备IP）
     * @param recv_port 接收端口（默认 18510）
     * @param remote_ip 地面站IP（默认 "192.168.16.13"）
     * @param remote_port 地面站端口（默认 18511）
     * @return 成功返回 true
     */
    bool initialize(const std::string& local_ip = "192.168.16.116",
                    uint16_t recv_port = 18510,
                    const std::string& remote_ip = "192.168.16.13",
                    uint16_t remote_port = 18511);

    /**
     * @brief 启动通信线程
     */
    void start();

    /**
     * @brief 停止通信线程
     */
    void stop();

    /**
     * @brief 检查通信是否正在运行
     */
    bool isRunning() const { return running_.load(); }

    /**
     * @brief 手动触发遥测数据发送（由 PlanningExecutor 主循环调用）
     * @return 成功返回 true
     */
    bool sendTelemetryUpdate();

    /**
     * @brief 检查是否有新的 GCS 指令
     */
    bool hasNewGCSCommand() const;

    /**
     * @brief 获取最新的 GCS 指令
     */
    GCSCommand_T getLatestGCSCommand() const;

private:
    /**
     * @brief UDPCommunicator 的指令接收回调
     */
    void onGCSCommandReceived(const GCSCommand_T* cmd);

    /**
     * @brief 将 GCS 指令传递给 EgoPlannerManager
     */
    void forwardCommandToEgoPlanner(const GCSCommand_T& cmd);

    /**
     * @brief 从 SharedContext 收集遥测数据
     */
    bool collectTelemetryData(GCSTelemetry_T& header,
                              std::vector<PathPoint_T>& globalPath,
                              std::vector<PathPoint_T>& localTraj,
                              std::vector<Object3d_T>& obstacles);

    /**
     * @brief 辅助函数：转换 ego_planner::PathPoint 到 PathPoint_T
     */
    PathPoint_T convertPathPoint(const ego_planner::PathPoint& src) const;

    /**
     * @brief 辅助函数：转换 ego_planner::Object3d 到 Object3d_T
     */
    Object3d_T convertObject3d(const ego_planner::Object3d& src) const;

private:
    // UDP通信器
    std::unique_ptr<UDPCommunicator> udp_communicator_;

    // EgoPlanner管理器
    std::shared_ptr<EgoPlannerManager> ego_planner_;

    // 运行状态
    std::atomic<bool> running_{false};

    // GCS指令缓存（线程安全）
    mutable std::mutex command_mutex_;
    GCSCommand_T latest_command_;
    std::atomic<bool> has_new_command_{false};

    // 遥测序号（递增）
    std::atomic<uint32_t> telemetry_seq_id_{0};
};

} // namespace planning_base_copy
} // namespace mdc

#endif // GROUND_STATION_MANAGER_H
