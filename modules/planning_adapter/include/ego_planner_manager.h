/**
 * @file ego_planner_manager.h
 * @brief EgoPlanner管理类，封装EgoPlanner核心功能
 * @date 2025-11-20
 */

#ifndef EGO_PLANNER_MANAGER_H
#define EGO_PLANNER_MANAGER_H

#include <memory>
#include <vector>
#include <thread>
#include <mutex>
#include <atomic>
#include <chrono>
#include <fstream>
#include <queue>
#include <condition_variable>
#include <cstdint>

#include "real_time_planner.h"  // EgoPlanner 9.2 RealTimePlanner
#include "adsfi/impl_type_object3darray.h"  // SCFI雷达数据
#include "adsfi/impl_type_planningresultforcontrol.h"  // SCFI规划结果
#include "plan_manage/io_adapter.h"  // IOAdapter接口
#include "plan_manage/shared_data.h" // SharedContext和AutoFlightCmd定义
#include "plan_manage/evolution_system.h"  // 可进化状态机评估系统
#include "mdc/planning_base_copy/integrated_inertial_parser.h"  // 惯导解析器

namespace mdc {
namespace planning_base_copy {

/**
 * @brief EgoPlanner管理类
 * 管理EgoPlanner生命周期、数据转换、异步规划执行
 */
class EgoPlannerManager {
public:
    using Ptr = std::shared_ptr<EgoPlannerManager>;

    /**
     * @brief 构造函数
     */
    EgoPlannerManager();

    /**
     * @brief 析构函数
     */
    ~EgoPlannerManager();

    /**
     * @brief 初始化EgoPlanner
     * @return true: 成功, false: 失败
     */
    bool init();

    /**
     * @brief 停止EgoPlanner
     */
    void stop();

    /**
     * @brief 更新雷达障碍物数据
     * @param obstacles 雷达检测到的3D障碍物列表
     */
    void updateObstacles(const adsfi::Objec3dVector& obstacles);

    /**
     * @brief 设置全局路径点
     * @param waypoints 全局路径点
     */
    void setGlobalWaypoints(const std::vector<ego_planner::PathPoint>& waypoints);

    /**
     * @brief 异步执行规划（更新无人机状态）
     * @param position 当前位置
     * @param velocity 当前速度
     * @param acceleration 当前加速度
     */
    void asyncPlan(const Eigen::Vector3d& position,
                   const Eigen::Vector3d& velocity,
                   const Eigen::Vector3d& acceleration = Eigen::Vector3d::Zero());

    /**
     * @brief 获取最新的规划结果
     * @param result 输出的规划结果
     * @return true: 获取成功, false: 暂无有效结果
     */
    bool getLatestResult(adsfi::PlanningResultForControl& result);

    /**
     * @brief 检查是否有新的规划结果
     * @return true: 有新的结果, false: 无新结果
     */
    bool hasNewResult() const;

    /**
     * @brief 标记当前结果为已处理
     */
    void markResultAsProcessed();

    /**
     * @brief 获取局部规划轨迹结果
     * @param traj 输出的轨迹点向量
     */
    void getLocalPlanTrajResults(std::vector<ego_planner::PathPoint>& traj);

    /**
     * @brief 导出轨迹和障碍物数据用于Python可视化
     * @param traj 局部规划轨迹
     * @param obstacles 障碍物列表
     * @param export_dir 导出目录路径（默认为/opt/usr/uav_ws/plan_log/planning_data）
     */
    void exportDataForVisualization(
        const std::vector<ego_planner::PathPoint>& traj,
        const std::vector<ego_planner::Object3d>& obstacles,
        const std::string& export_dir = "/opt/usr/uav_ws/plan_log/planning_data");

    /**
     * @brief 将SCFI障碍物转换为EgoPlanner格式
     * @param scfi_obstacle SCFI格式障碍物
     * @return EgoPlanner格式障碍物
     */
    ego_planner::Object3d convertObstacle(const adsfi::Object3d& scfi_obstacle);

    /**
     * @brief 检查是否到达目标
     * @return true: 已到达, false: 未到达
     */
    bool isGoalReached() const;

    /**
     * @brief 获取规划状态
     * @return 规划状态（IDLE/PLANNING/EXECUTING/FAILED/GOAL_REACHED）
     */
    ego_planner::PlanningStatus getPlanningStatus() const;

    // === 滚动地图接口 (EgoPlanner 9.2) ===

    /**
     * @brief 检查是否需要更新地图位置
     * @param robot_position 无人机当前位置
     * @return true: 需要更新, false: 不需要更新
     */
    bool needMapUpdate(const Eigen::Vector3d& robot_position);

    /**
     * @brief 更新地图位置（滚动窗口）
     * @param robot_position 无人机当前位置
     */
    void updateMapPosition(const Eigen::Vector3d& robot_position);

    /**
     * @brief 重新初始化地图到新位置
     */
    void reinitializeLocalMap();

    /**
     * @brief 更新可见范围内的障碍物
     * @param robot_position 无人机当前位置
     */
    void updateObstaclesInView(const Eigen::Vector3d& robot_position);

    /**
     * @brief 检查点是否在本地地图范围内
     * @param point 要检查的点
     * @return true: 在范围内, false: 不在范围内
     */
    bool isInLocalMap(const Eigen::Vector3d& point) const;

    // === 多线程架构接口 (EgoPlanner 9.2) ===

    /**
     * @brief 初始化多线程架构（PlanningLoop + ControlLoop）
     * @param io_adapter IO适配器实例，用于硬件数据交互
     * @return true: 成功, false: 失败
     */
    bool initializeEgoPlannerThreads(std::shared_ptr<::IOAdapter> io_adapter);

    /**
     * @brief 启动EgoPlanner多线程架构
     * @return true: 成功, false: 失败
     */
    bool startEgoPlannerThreads();

    /**
     * @brief 停止所有线程
     */
    void stopThreads();

    /**
     * @brief 获取共享上下文（用于DDS输出）
     * @return 共享上下文指针
     */
    std::shared_ptr<SharedContext> getSharedContext();

    /**
     * @brief 设置惯导数据解析器（用于ENU→Body转换）
     * @param inertial_parser 惯导解析器指针
     */
    void setInertialParser(std::shared_ptr<IntegratedInertialParser> inertial_parser) {
        inertial_parser_ = std::move(inertial_parser);
    }

    // === 地面站指令控制接口 ===

    /**
     * @brief 设置地面站指令
     * @param command_id 指令ID (24=开启避障, 25=关闭避障)
     * @param target_pos 目标位置 (ENU坐标系, 单位:米)
     * @param expect_speed 期望速度 (m/s)
     */
    void setServerCommand(int32_t command_id,
                         const Eigen::Vector3d& target_pos,
                         double expect_speed);

    /**
     * @brief 检查是否有新的地面站指令
     * @return true: 有新指令, false: 无新指令
     */
    bool hasServerCommand() const;

    /**
     * @brief 获取全局路径点（用于遥测发送）
     * @return 全局路径点向量
     */
    std::vector<ego_planner::PathPoint> getGlobalWaypoints() const;

    /**
     * @brief 获取当前障碍物列表（用于遥测发送）
     * @return 障碍物列表
     */
    std::vector<ego_planner::Object3d> getCurrentObstacles() const;

    // === 遥控器接管控制接口 ===

    /**
     * @brief 设置遥控器状态（最高优先级接管）
     * @param is_manual_mode true=遥控器手动模式, false=自动模式
     *
     * @note 当遥控器切入手动模式时，系统将立即停止规划并静默输出
     * @note 当遥控器切回自动模式时，系统将回到IDLE状态等待新指令
     */
    void setRemoteControlStatus(bool is_manual_mode);

private:
    /**
     * @brief 将EgoPlanner轨迹转换为SCFI控制数据
     * @param traj EgoPlanner规划轨迹
     * @param plan_success 规划是否成功 (true=成功, false=失败)
     * @return SCFI控制数据结构
     */
    adsfi::PlanningResultForControl convertToPlanningResult(
        const std::vector<ego_planner::PathPoint>& traj,
        bool plan_success = true);

public:
    /**
     * @brief 将AutoFlightCmd转换为PlanningResultForControl（精确映射）
     * @param flight_cmd EgoPlanner输出的AutoFlightCmd指令
     * @return SCFI PlanningResultForControl结构
     */
    adsfi::PlanningResultForControl convertAutoFlightCmdToPlanningResult(
        const AutoFlightCmd& flight_cmd);

    uint8_t getLidarValidFlag() const;
    uint8_t getCurrentFlyStatus() const;

    /**
     * @brief 从轨迹中采样指定时间点的状态（线性插值）
     * @param trajectory 轨迹点向量
     * @param t_rel 相对时间（秒）
     * @param pos 输出位置
     * @param vel 输出速度
     * @param acc 输出加速度
     * @return true: 成功, false: 失败
     */
    bool getStateFromTrajectory(const std::vector<ego_planner::PathPoint>& trajectory,
                               double t_rel,
                               Eigen::Vector3d& pos,
                               Eigen::Vector3d& vel,
                               Eigen::Vector3d& acc);

private:
    // EgoPlanner 9.2 多线程架构组件
    std::shared_ptr<SharedContext> shared_context_;  // 共享上下文
    std::shared_ptr<::IOAdapter> io_adapter_;                      // IO适配器

    // 线程管理
    std::thread planning_thread_;    // PlanningLoop线程 (2Hz)
    std::thread control_thread_;     // ControlLoop线程 (100Hz)
    std::atomic<bool> threads_running_{false};

    // EgoPlanner 9.2 RealTimePlanner实例（带轨迹拼接和智能避障）
    std::shared_ptr<ego_planner::RealTimePlanner> planner_;

    // 数据互斥锁
    mutable std::mutex data_mutex_;

    // 飞控数据日志记录器
    std::ofstream flight_log_file_;
    std::string flight_log_path_;
    bool flight_log_enabled_{false};

    // 异步日志系统（避免阻塞控制循环）
    struct FlightLogData {
        double timestamp;
        FlightState state;
        Eigen::Vector3d target_pos;
        Eigen::Vector3d traj_vel = Eigen::Vector3d::Zero();
        Eigen::Vector3d target_vel = Eigen::Vector3d::Zero();
        Eigen::Vector3d target_acc;
        double target_yaw;
        int command_id;
        int32_t dds_body_xspeed = 0;
        int32_t dds_body_yspeed = 0;
        int32_t dds_body_zspeed = 0;
        PlanningInertialData_t ins_data;
    };
    std::queue<FlightLogData> log_queue_;
    std::mutex log_queue_mutex_;
    std::condition_variable log_queue_cv_;
    std::thread logging_thread_;
    std::atomic<bool> logging_running_{false};
    void loggingThreadFunc();

    // === 轨迹拼接状态保持变量 (EgoPlanner-8.8核心特性) ===
    std::vector<ego_planner::PathPoint> last_traj_;                    // 上一条生成的轨迹
    std::chrono::steady_clock::time_point last_traj_start_time_;      // 上一条轨迹生效时间
    bool has_traj_ = false;                                           // 是否有有效轨迹

    // === 时间和延迟补偿参数 ===
    static constexpr double PLANNING_DELAY_PREDICTION = 0.1;          // 100ms预测延迟补偿
    std::atomic<double> planning_delay_estimate_sec_{PLANNING_DELAY_PREDICTION};
    double planning_delay_lpf_alpha_ = 0.20;
    double planning_delay_min_sec_ = 0.05;
    double planning_delay_max_sec_ = 0.30;
    double trajectory_stale_drop_abs_sec_ = 0.25;
    double trajectory_stale_drop_ratio_ = 0.60;

    // === 轨迹拼接增强状态：轻速度滤波 + 双阈值滞回 + 真实恢复 ===
    bool sensor_recovery_active_ = false;
    int stitch_exit_stable_count_ = 0;
    Eigen::Vector3d filtered_sensor_velocity_ = Eigen::Vector3d::Zero();
    bool sensor_velocity_filter_initialized_ = false;
    double stitch_error_enter_threshold_m_ = 0.60;
    double stitch_error_exit_threshold_m_ = 0.30;
    int stitch_exit_stable_cycles_required_ = 2;
    double stitch_velocity_lpf_alpha_ = 0.40;
    double stitch_velocity_deadband_mps_ = 0.08;

    // 障碍物数据
    std::vector<ego_planner::Object3d> obstacles_;
    bool obstacles_updated_;

    // 全局路径点
    std::vector<ego_planner::PathPoint> global_waypoints_;

    // 规划结果
    adsfi::PlanningResultForControl latest_result_;
    std::atomic<bool> result_available_;
    std::atomic<bool> result_processed_;

    // 规划参数
    double max_vel_ = 5.0;        // 最大速度 (m/s)
    double max_acc_ = 2.0;        // 最大加速度 (m/s²)
    double max_jerk_ = 1.0;       // 最大加加速度 (m/s³)
    double esdf_resolution_ = 0.5;  // ESDF地图分辨率 (m) - 0.5m兼顾精度与算力
    double esdf_inflate_ = 1.5;   // 障碍物膨胀值 (m) - 机身半径(1.0)+安全余量(0.5)

    // === 滚动地图支持 (EgoPlanner-9.2) ===
    bool map_initialized_ = false;              // 地图是否已初始化

    // 地图参数（严格按需配置，适配2m六旋翼 + 高空飞行）
    // 【修复】resolution=1.0 + inflate=3.0 导致场景16的1.5m缝隙完全被封死，
    // UAV看到的是一堵实墙(有效gap=-4.5m)，无法规划穿越路径→绕行卡死→HS始终>60→进化不触发。
    // 调整为 resolution=0.5 + inflate=1.5 (机身半径1.0+余量0.5)，
    // 场景16同步将gap从1.5m增大到5.0m → 有效gap=2.0m，可穿越。
    double map_resolution_ = 0.5;              // 0.5m: 可分辨2m以上间隙，算力可接受
    double map_inflate_ = 1.5;                  // 1.5m: 机身半径(1.0) + 安全余量(0.5)
    double map_x_size_ = 60.0;                 // 稍微减小范围以节省算力
    double map_y_size_ = 80.0;                 // [FIX-R6] 60→80: 初始地图Y∈[-40,40],
                                               // 确保底壁(Y=31)在首帧即进入ESDF,
                                               // 避免A*在"无墙"假设下规划直线→墙突现
                                               // →B-spline在4体素窄缝中优化失败→穿墙
    double map_z_size_ = 20.0;                  // 关键：20m扁平盒子，准备做Z轴浮动
    double map_roll_threshold_ = 0.2;          // 滚动阈值（飞出35%即更新地图）
    double map_global_min_ = -2000.0;           // 全局范围最小值 (m) - 支持负坐标区域
    double map_global_max_ = 2000.0;            // 全局范围最大值 (m)
    double map_min_move_distance_ = 5.0;       // 最小移动距离（避免频繁更新）

    Eigen::Vector3d map_origin_ = Eigen::Vector3d(0.0, 0.0, 0.0);  // 地图原点

    // 重规划频率
    double replan_rate_ = 2.0;    // 重规划频率 (Hz)

    // 惯导数据解析器（用于获取真实姿态进行ENU→Body转换）
    std::shared_ptr<class IntegratedInertialParser> inertial_parser_;

    // === 地面站指令相关成员变量 ===

    // 地面站指令数据
    std::atomic<int32_t> server_command_id_{-1};          // 地面站指令ID (默认-1)
    Eigen::Vector3d server_target_pos_;                   // 期望目标点 (ENU, m)
    std::atomic<double> server_expect_speed_{0.0};        // 期望速度 (m/s)
    std::atomic<bool> server_cmd_updated_{false};         // 指令更新标志
    std::atomic<int> current_fly_status_{0};              // 持久化记录FlyStatus (0=正常, 1=避障)

    // 保护 server_target_pos_ 的互斥锁
    mutable std::mutex server_cmd_mutex_;

    // === 遥控器接管相关成员变量 ===
    std::atomic<bool> rc_manual_override_{false};        // 遥控器手动接管标志 (最高优先级)

    // === 规划失败标志相关成员变量 ===
    std::atomic<bool> last_plan_success_{true};          // 记录上一次规划是否成功 (默认true)

    // 新增指令ID定义（简化版本：只保留避障开关）
    static constexpr int32_t CMD_EXTERNAL_CONTROL = 1;     // 外控模式（对应io_adapter.h中的定义）
    static constexpr int32_t CMD_PROGRAM_CONTROL = 3;      // 程控模式（自主飞行用这个）
    static constexpr int32_t CMD_ENGINE_STOP = 13;         // 停车/停机
    static constexpr int32_t CMD_AUTO_TAKEOFF = 14;        // 自动起飞（已废弃，飞控自行管理）
    static constexpr int32_t CMD_AUTO_LAND = 15;           // 自动降落（已废弃，飞控自行管理）
    static constexpr int32_t CMD_PRE_CONTROL = 18;         // 预控模式
    static constexpr int32_t CMD_ENABLE_AVOIDANCE = 24;    // 开启避障（进入 PLANNING 状态）
    static constexpr int32_t CMD_DISABLE_AVOIDANCE = 25;   // 关闭避障（进入 STANDBY 状态）

    // 简化后的状态枚举
    enum class PlannerState {
        STANDBY,   // 待机模式：不进行路径规划，不输出控制指令
        PLANNING   // 避障规划模式：利用雷达和惯导数据进行实时重规划
    };

    // 当前规划器状态
    std::atomic<PlannerState> planner_state_{PlannerState::STANDBY};

    // === 可进化状态机评估系统 ===
    std::shared_ptr<evolution::EvolutionSystem> evolution_system_;
    bool evolution_initialized_ = false;
    bool evolution_enabled_ = true;  // 进化系统使能标志
    std::chrono::steady_clock::time_point last_evolution_tick_time_;  // 上一次tick时间

    // === 辅助函数 ===
    /**
     * @brief 重置规划器状态（清空轨迹、目标点、规划数据）
     */
    void resetPlanner();

    /**
     * @brief 对真实速度做轻滤波、死区和限幅，供真实恢复模式使用
     */
    Eigen::Vector3d filterSensorVelocity(const Eigen::Vector3d& raw_velocity);

    /**
     * @brief 重置轨迹拼接恢复状态机和速度滤波状态
     */
    void resetStitchRecoveryState();

    // === 飞控日志功能 ===
    void initFlightLog();
    void closeFlightLog();
    void logFlightControlData(
        FlightState current_state,
        const Eigen::Vector3d& target_pos,
        const Eigen::Vector3d& traj_vel,
        const Eigen::Vector3d& target_vel,
        const Eigen::Vector3d& target_acc,
        double target_yaw,
        int command_id,
        const AutoFlightCmd& flight_cmd,
        const PlanningInertialData_t& ins_data);

public:
    // === 可进化状态机评估系统公共接口 ===

    /**
     * @brief 获取进化系统实例（用于外部查询/配置）
     */
    std::shared_ptr<evolution::EvolutionSystem> getEvolutionSystem() { return evolution_system_; }

    /**
     * @brief 使能/禁用进化系统
     */
    void setEvolutionEnabled(bool enabled);

    /**
     * @brief 进化状态是否正在激活（此时EgoPlanner让位于进化执行器）
     */
    bool isEvolutionActive() const {
        if (!evolution_system_ || !evolution_enabled_) return false;
        return evolution_system_->isEvolutionActive();
    }
};

}  // namespace planning_base_copy
}  // namespace mdc

#endif  // EGO_PLANNER_MANAGER_H
