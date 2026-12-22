/**
 * @file planning_executor.h
 * @brief 规划执行器，管理规划主循环
 * @date 2025-11-20
 * @update 2025-12-23 整合高精度惯导解析模块
 */

#ifndef PLANNING_EXECUTOR_H
#define PLANNING_EXECUTOR_H

#include <memory>
#include <atomic>
#include <thread>
#include <chrono>

#include "mdc/planning_base_copy/ego_planner_manager.h"
#include "mdc/planning_base_copy/planningresultintf_copy_server.h"
#include "mdc/planning_base_copy/object3darrayintf_client.h"
#include "mdc/planning_base_copy/integrated_inertial_parser.h"  // 新版高精度惯导解析器
#include "mdc/planning_base_copy/real_io_adapter_impl.h"  // RealIOAdapter实现
#include "mdc/planning_base_copy/ground_station_manager.h"  // 地面站通信管理器
#include "adsfi/impl_type_object3darray.h"


namespace mdc {
namespace planning_base_copy {

/**
 * @brief 规划执行器
 * 负责：
 * 1. 接收雷达数据
 * 2. 调用EgoPlanner进行规划
 * 3. 发送规划结果给server
 */
class PlanningExecutor {
public:
    using Ptr = std::shared_ptr<PlanningExecutor>;

    /**
     * @brief 构造函数
     * @param ego_planner EgoPlanner管理器
     * @param planning_server 规划结果服务接口
     * @param object3d_client Object3D数据客户端接口
     * @param inertial_parser 惯导数据解析器（可选）
     */
    PlanningExecutor(std::shared_ptr<EgoPlannerManager> ego_planner,
                     std::shared_ptr<adsfi::PlanningResultIntf_copyServer> planning_server,
                     std::shared_ptr<adsfi::Object3dArrayIntfClient> object3d_client,
                     std::shared_ptr<IntegratedInertialParser> inertial_parser = nullptr);  // 使用新版高精度解析器

    /**
     * @brief 析构函数
     */
    ~PlanningExecutor();

    /**
     * @brief 初始化执行器
     * @return true: 成功, false: 失败
     */
    bool init();

    /**
     * @brief 停止执行器
     */
    void stop();

    /**
     * @brief 设置当前车辆状态
     * @param position 当前位置(x, y, z)
     * @param velocity 当前速度(vx, vy, vz)
     */
    void setVehicleState(const Eigen::Vector3d& position,
                         const Eigen::Vector3d& velocity);

    /**
     * @brief 设置全局目标点
     * @param target_position 目标位置(x, y, z)
     */
    void setTarget(const Eigen::Vector3d& target_position);

  /**
     * @brief 初始化惯导数据解析器
     * @param can_interface CAN接口名称
     * @return true=成功, false=失败
     */
    bool initInertialParser(const char* can_interface);

  /**
     * @brief 更新惯导数据到规划器
     */
    void updateInertialDataToPlanner();

    /**
     * @brief 启动主循环
     */
    void startMainLoop();

private:
    /**
     * @brief Radar数据回调
     * @param data 雷达检测到的3D障碍物数据
     */
    void onRadarData(const adsfi::Object3dArray& data);

    /**
     * @brief 主循环线程函数
     */
    void mainLoop();

    /**
     * @brief 生成简单全局路径
     * @param start 起始点
     * @param target 目标点
     * @return 全局路径点
     */
    std::vector<ego_planner::PathPoint> generateGlobalPath(
        const Eigen::Vector3d& start,
        const Eigen::Vector3d& target);

private:
    // EgoPlanner管理器
    std::shared_ptr<EgoPlannerManager> ego_planner_;

    // 规划结果服务端接口
    std::shared_ptr<adsfi::PlanningResultIntf_copyServer> planning_server_;

    // Radar数据客户端接口
    std::shared_ptr<adsfi::Object3dArrayIntfClient> object3d_client_;

    // 惯导数据解析器（可选，使用新版高精度解析器）
    std::shared_ptr<IntegratedInertialParser> inertial_parser_;

    // 主循环线程
    std::unique_ptr<std::thread> main_loop_thread_;
    std::atomic<bool> running_;

    // 车辆状态
    Eigen::Vector3d current_position_;
    Eigen::Vector3d current_velocity_;
    Eigen::Vector3d current_acceleration_;
    std::atomic<bool> state_initialized_;
    std::atomic<bool> target_set_;

    // 目标点
    Eigen::Vector3d target_position_;

    // ENU原点高度（起飞点高度，用于计算相对高度）
    double home_altitude_ = 0.0;

    // 上次发送结果的时间戳（避免重复发送）
    int64_t last_result_timestamp_ = 0;

    // 运行参数
    double loop_rate_hz_ = 10.0;  // 主循环频率 (Hz)
    double planning_interval_ms_ = 200.0;  // 规划间隔 (ms)

    // 地面站通信管理器
    std::shared_ptr<class GroundStationManager> gcs_manager_;

    // 遥测发送控制
    std::atomic<int64_t> last_telemetry_send_time_{0};
    static constexpr int64_t TELEMETRY_SEND_INTERVAL_US = 200000;  // 200ms = 5Hz
    int64_t last_planning_time_ = 0;

    // 配置：是否使用全局路径
    bool use_global_path_ = true;

    // 当前障碍物数据（用于数据导出）
    std::vector<ego_planner::Object3d> current_obstacles_;
    std::mutex obstacles_mutex_;

    // 缓存早期到达的障碍物数据（当EgoPlanner未准备好时）
    std::vector<adsfi::Object3dArray> cached_obstacle_arrays_;
    std::mutex cache_mutex_;
    std::atomic<bool> planner_initialized_ {false};

    // 多线程架构支持（EgoPlanner 9.2）
    std::shared_ptr<RealIOAdapterImpl> io_adapter_;
    std::atomic<bool> use_multi_threading_ {false};  // 是否启用多线程模式

    // 测试模式：发送固定测试数据（当前已禁用）
    // bool enable_test_mode_ = false;   // 是否启用测试模式
    // int test_data_count_ = 0;          // 已发送的测试数据数量
    // const int max_test_data_count_ = 10;  // 最大发送次数
};

}  // namespace planning_base_copy
}  // namespace mdc

#endif  // PLANNING_EXECUTOR_H
