/**
 * @file ego_planner_manager.cpp
 * @brief EgoPlanner管理类实现（使用RealTimePlanner）
 * @date 2025-12-02
 */

#include "mdc/planning_base_copy/ego_planner_manager.h"
#include <cstring>
#include <iostream>
#include <algorithm>
#include <unistd.h>
#include <stdio.h>
#include <cstdint>
#include <chrono>
#include <cmath>
#include <thread>
#include <mutex>
#include <fstream>
#include <sys/stat.h>
#include <Eigen/Eigen>
#include <iomanip>
#include <sstream>
#include <ctime>

#include "mdc/planning_base_copy_logger.h"

namespace {
constexpr uint8_t kDataValidAttitude = 0x08;
}

// 前向声明（避免直接包含）
namespace mdc {
namespace planning_base_copy {
class IOAdapter;
}
}

struct BodyControlCommand_t {
    double vx_body, vy_body, vz_body;  // 目标速度（Body Frame）
    double yaw_error;                  // 目标航向角误差
    int32_t command_id;                 // 指令ID/模式
    uint64_t timestamp;                 // 时间戳
};

// ===== Body控制转换函数 =====

/**
 * @brief 计算ENU到Body Frame的旋转矩阵
 * @param roll 横滚角 (rad)
 * @param pitch 俯仰角 (rad)
 * @param yaw 偏航角 (rad)
 * @return 旋转矩阵R_N_to_B
 */
Eigen::Matrix3d get_R_N_to_B(double roll, double pitch, double yaw) {
    double cr = cos(roll), sr = sin(roll);
    double cp = cos(pitch), sp = sin(pitch);
    double cy = cos(yaw), sy = sin(yaw);

    // 计算 Body to Navigation (R_B_to_N) 矩阵
    Eigen::Matrix3d R_B_to_N;
    R_B_to_N(0, 0) = cy*cp;
    R_B_to_N(0, 1) = cy*sp*sr - sy*cr;
    R_B_to_N(0, 2) = cy*sp*cr + sy*sr;
    R_B_to_N(1, 0) = sy*cp;
    R_B_to_N(1, 1) = sy*sp*sr + cy*cr;
    R_B_to_N(1, 2) = sy*sp*cr - cy*sr;
    R_B_to_N(2, 0) = -sp;
    R_B_to_N(2, 1) = cp*sr;
    R_B_to_N(2, 2) = cp*cr;

    // 返回其转置 Navigation to Body (R_N_to_B)
    return R_B_to_N.transpose();
}

/**
 * @brief 角度归一化到[-PI, PI]
 * @param angle 输入角度 (rad)
 * @return 归一化后的角度
 */
double normalizeAngle(double angle) {
    while (angle > M_PI) angle -= 2 * M_PI;
    while (angle < -M_PI) angle += 2 * M_PI;
    return angle;
}

/**
 * @brief INS航向角(北为0,右偏航为正) → ENU yaw(东为0,逆时针为正)
 */
double headingNorthToEnuYaw(double heading_north) {
    return normalizeAngle(M_PI / 2.0 - heading_north);
}

/**
 * @brief ENU yaw(东为0,逆时针为正) → INS航向角(北为0,右偏航为正)
 */
double enuYawToHeadingNorth(double yaw_enu) {
    return normalizeAngle(M_PI / 2.0 - yaw_enu);
}

namespace {
enum class EvaluationProfile {
    EfficiencyFirst,
    SafetyFirst,
    Balanced,
};

// 默认值，当配置文件不存在时使用
static const EvaluationProfile kDefaultProfile = EvaluationProfile::SafetyFirst;
static const char* kDefaultScenarioId = "scenarioC";
static const bool kDefaultEvolutionTrigger = true;
static const double kDefaultHsWindowSec = 1.5;
constexpr double kTrackPositionFeedbackKpXy = 0.2;
constexpr double kTrackPositionFeedbackKpZ = 0.3;
constexpr int kTrackPositionFeedbackLogIntervalCycles = 100;

// 运行时配置文件路径（部署到MDC板上后的路径）
static const char* kEvolutionConfigPath = "/opt/usr/uav_ws/config/evolution_config.txt";
// 本地开发备用路径
static const char* kEvolutionConfigPathLocal = "/opt/uav_ws/conf/evolution_config.txt";

struct DdsBodySpeedInfo {
    double yaw_ned = 0.0;
    double vx_ned = 0.0;
    double vy_ned = 0.0;
    double vz_ned = 0.0;
    double longitudinal_velocity = 0.0;
    double lateral_velocity = 0.0;
    double upward_velocity = 0.0;
    int32_t xspeed_mmps = 0;
    int32_t yspeed_mmps = 0;
    int32_t zspeed_mmps = 0;
};

DdsBodySpeedInfo BuildDdsBodySpeedInfo(
    const AutoFlightCmd& flight_cmd,
    const std::shared_ptr<mdc::planning_base_copy::IntegratedInertialParser>& inertial_parser) {
    DdsBodySpeedInfo info;

    double yaw_ned = 0.0;
    if (inertial_parser && inertial_parser->IsDataValid()) {
        const mdc::planning_base_copy::IntegratedInertialData_t& inertial_data =
            inertial_parser->GetCurrentData();
        if ((inertial_data.data_valid & kDataValidAttitude) != 0) {
            const double yaw_enu = inertial_data.yaw;
            yaw_ned = normalizeAngle(M_PI_2 - yaw_enu);
        }
    }

    info.yaw_ned = yaw_ned;
    info.vx_ned = flight_cmd.x_speed;
    info.vy_ned = flight_cmd.y_speed;
    info.vz_ned = flight_cmd.z_speed;

    const double cos_yaw_ned = std::cos(yaw_ned);
    const double sin_yaw_ned = std::sin(yaw_ned);

    info.longitudinal_velocity =
        info.vx_ned * cos_yaw_ned + info.vy_ned * sin_yaw_ned;
    info.lateral_velocity =
        -info.vx_ned * sin_yaw_ned + info.vy_ned * cos_yaw_ned;
    info.upward_velocity = -flight_cmd.z_speed;

    info.xspeed_mmps = static_cast<int32_t>(info.longitudinal_velocity * 1000.0);
    info.yspeed_mmps = static_cast<int32_t>(info.lateral_velocity * 1000.0);
    info.zspeed_mmps = static_cast<int32_t>(info.upward_velocity * 1000.0);

    return info;
}

/**
 * @brief 从简单key=value配置文件读取运行时参数
 * @return tuple<EvaluationProfile, string scenario_id, bool trigger_enabled>
 */
std::tuple<EvaluationProfile, std::string, bool, double, int> loadEvolutionConfig() {
    EvaluationProfile profile = kDefaultProfile;
    std::string scenario_id = kDefaultScenarioId;
    bool trigger = kDefaultEvolutionTrigger;
    double hs_window_sec = kDefaultHsWindowSec;
    int max_evolution_count = 1;  // 默认单次任务最多1次进化

    // 尝试两个路径：先MDC部署路径，再本地路径
    std::ifstream ifs(kEvolutionConfigPath);
    if (!ifs.is_open()) {
        ifs.open(kEvolutionConfigPathLocal);
    }
    if (!ifs.is_open()) {
        return {profile, scenario_id, trigger, hs_window_sec, max_evolution_count};
    }

    std::string line;
    while (std::getline(ifs, line)) {
        // 跳过注释和空行
        if (line.empty() || line[0] == '#') continue;
        auto eq = line.find('=');
        if (eq == std::string::npos) continue;
        std::string key = line.substr(0, eq);
        std::string val = line.substr(eq + 1);
        // trim whitespace
        while (!key.empty() && key.back() == ' ') key.pop_back();
        while (!val.empty() && val.front() == ' ') val.erase(val.begin());
        while (!val.empty() && (val.back() == ' ' || val.back() == '\n' || val.back() == '\r')) val.pop_back();

        if (key == "evaluation_profile") {
            if (val == "SafetyFirst") profile = EvaluationProfile::SafetyFirst;
            else if (val == "Balanced") profile = EvaluationProfile::Balanced;
            else if (val == "EfficiencyFirst") profile = EvaluationProfile::EfficiencyFirst;
        } else if (key == "scenario_id") {
            scenario_id = val;
        } else if (key == "evolution_trigger") {
            trigger = (val == "true" || val == "1");
        } else if (key == "hs_window_sec") {
            double parsed = std::stod(val);
            if (parsed > 0.0 && parsed < 30.0) hs_window_sec = parsed;
        } else if (key == "max_evolution_count") {
            int parsed = std::stoi(val);
            if (parsed >= 0) max_evolution_count = parsed;
        }
    }
    return {profile, scenario_id, trigger, hs_window_sec, max_evolution_count};
}

const char* getEvaluationProfileName(EvaluationProfile profile) {
    switch (profile) {
        case EvaluationProfile::EfficiencyFirst:
            return "EfficiencyFirst";
        case EvaluationProfile::SafetyFirst:
            return "SafetyFirst";
        case EvaluationProfile::Balanced:
            return "Balanced";
        default:
            return "Unknown";
    }
}

evolution::EvaluationWeights buildHilEvaluationWeights(EvaluationProfile profile, double hs_window_sec = 1.5) {
    evolution::EvaluationWeights weights;

    switch (profile) {
        case EvaluationProfile::SafetyFirst:
            weights.w_safety = 0.55;
            weights.w_robust = 0.15;
            weights.w_realtime = 0.10;
            weights.w_logistics = 0.10;
            weights.w_task = 0.10;
            weights.w_evolve_speed = 0.05;
            break;

        case EvaluationProfile::Balanced:
            weights.w_safety = 0.32;
            weights.w_robust = 0.26;
            weights.w_realtime = 0.18;
            weights.w_logistics = 0.14;
            weights.w_task = 0.10;
            weights.w_evolve_speed = 0.05;
            break;

        case EvaluationProfile::EfficiencyFirst:
        default:
            weights.w_safety = 0.20;
            weights.w_robust = 0.15;
            weights.w_realtime = 0.25;
            weights.w_logistics = 0.30;
            weights.w_task = 0.10;
            weights.w_evolve_speed = 0.05;
            break;
    }

    // HIL 3m UAV 通用参数
    weights.evolution_threshold = 60.0;
    weights.collision_radius = 1.50;
    // [FIX-HIL R4] 沙箱评分安全基准从5.0降至3.0，对齐SIL比例关系。
    // SIL: baseline=2.0, T_CLIMB clearance=1.2(0.6×baseline) → 安全惩罚;
    //      T_CONSERVATIVE clearance≥2.0(1.0×baseline) → 安全满分。
    // baseline=2.25: T_CLIMB 3D_min_dist=3.40>baseline→S_Dmin=1.0 (安全满分)
    //                T_CONS  min_dist=2.19<baseline→S_Dmin=0.97 (微罚)
    //                差值刚好让SafetyFirst选CLIMB, Balanced选CONS(物流分补偿), Effic选NARROW
    //                三路分裂区间: baseline∈[2.23, 2.27], 当前取中心值
    weights.safe_dmin_baseline = 2.25;
    weights.risk_dist_threshold = 1.5;
    weights.evolution_max_vel = 5.0;
    weights.evolution_max_acc = 3.0;

    // 适配 2Hz PlanningLoop（从配置文件读取，默认1.5s）
    weights.hs_window_sec = hs_window_sec;
    weights.evolve_stable_frames_required = 2;
    weights.evolve_cooldown_sec = 3.0;
    weights.max_evolution_count = 1;  // 单次任务只允许进化1次

    return weights;
}
}

namespace mdc {
namespace planning_base_copy {

using LOG_SPACE = PlanningBaseCopyLogger;

// ===== 地面站指令控制接口实现 =====

void EgoPlannerManager::setServerCommand(int32_t command_id,
                                        const Eigen::Vector3d& target_pos,
                                        double expect_speed) {
    if (command_id == CMD_ENABLE_AVOIDANCE) {
        // ID 24: 开启避障，切换到 PLANNING 状态

        // ✅【新增】安全性检查：防止目标点为(0,0,0)导致意外返航
        double target_distance = target_pos.norm();
        if (target_distance < 0.1) {
            LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogError()
                << "🚨 [REJECT] Received CMD 24 but Target is Zero (Origin)! "
                << "target=[" << target_pos.x() << "," << target_pos.y() << "," << target_pos.z() << "]m"
                << " distance=" << target_distance << "m < 0.1m threshold. "
                << "Ignoring unsafe command to prevent accidental flyback.";
            return;  // 拒绝执行，不进行状态切换
        }

        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
            << "=========================================";
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
            << "🟢🟢🟢 [GCS CMD] 收到地面站指令：开启避障规划模式 🟢🟢🟢";
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
            << "    目标点: [" << target_pos.x() << "," << target_pos.y() << "," << target_pos.z() << "]m"
            << "  速度: " << expect_speed << "m/s";
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
            << "=========================================";

        // 更新目标位置 (需要互斥锁保护)
        {
            std::lock_guard<std::mutex> lock(server_cmd_mutex_);
            server_target_pos_ = target_pos;
        }

        // 更新期望速度
        server_expect_speed_.store(expect_speed);

        // 【重要】更新规划器的巡航速度
        if (planner_ && expect_speed > 0.1) {
            planner_->updateCruiseSpeed(expect_speed);
            LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
                << "🚀 [PLANNER SPEED] Updated cruise speed to " << expect_speed << "m/s";
        }

        // 每次收到CMD 24都重置规划器并刷新路径（不管是否已在PLANNING）
        // 防止目标变化时滤波器拖着旧方向，保证新目标立即生效
        resetPlanner();

        // 更新全局路径点（使用新的目标点）
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            global_waypoints_.clear();
            ego_planner::PathPoint goal;
            goal.x = target_pos.x();
            goal.y = target_pos.y();
            goal.z = target_pos.z();
            global_waypoints_.push_back(goal);

            // 将目标点传递给规划器（setGlobalPath内部会重置目标滤波器）
            if (planner_) {
                planner_->setGlobalPath(global_waypoints_);
            }
        }

        bool was_planning = (planner_state_.load() == PlannerState::PLANNING);

        // 切换到 PLANNING 状态
        planner_state_.store(PlannerState::PLANNING);
        current_fly_status_.store(1);  // 避障模式

        // 通知进化系统任务开始（创建实验目录、快照state_pool、重置指标）
        if (evolution_system_ && evolution_initialized_) {
            evolution_system_->notifyMissionStart();
        }

        if (was_planning) {
            LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
                << "🔄 [REPLANNING] Target updated, replanning from scratch → ["
                << target_pos.x() << "," << target_pos.y() << "," << target_pos.z() << "]m";
        } else {
            LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
                << "🔄 [STATE] STANDBY → PLANNING (避障开启)";
        }

    } else if (command_id == CMD_DISABLE_AVOIDANCE) {
        // ID 25: 关闭避障，切换到 STANDBY 状态
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
            << "✅ [CMD 25] 关闭避障，进入待机模式";

        if (planner_state_.load() != PlannerState::STANDBY) {
            // ✅ 【关键】关闭避障时立即落盘本次实验数据（防止中途停止导致数据丢失）
            if (evolution_system_ && evolution_initialized_) {
                evolution_system_->saveMetrics();
                evolution_system_->saveStatePoolYaml();
                LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
                    << "📊 [CMD 25] Metrics & state_pool saved before STANDBY";
            }
            // 切换到 STANDBY 状态
            planner_state_.store(PlannerState::STANDBY);
            current_fly_status_.store(0);  // 正常模式

            // 清空轨迹和目标点
            resetPlanner();

            LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
                << "🔄 [STATE] PLANNING → STANDBY (避障关闭)";
        }
    } else {
        // 其他指令（起飞、降落等）不处理，飞控自行管理
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogWarn()
            << "⚠️ [IGNORED CMD] Command ID " << command_id << " ignored (only 24/25 supported)";
    }
}

bool EgoPlannerManager::hasServerCommand() const {
    return server_cmd_updated_.load();
}

uint8_t EgoPlannerManager::getLidarValidFlag() const {
    if (!io_adapter_) {
        return 0U;
    }
    return io_adapter_->IsSensorActive() ? 1U : 0U;
}

uint8_t EgoPlannerManager::getCurrentFlyStatus() const {
    return static_cast<uint8_t>(current_fly_status_.load() != 0 ? 1U : 0U);
}

std::vector<ego_planner::PathPoint> EgoPlannerManager::getGlobalWaypoints() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return global_waypoints_;
}

std::vector<ego_planner::Object3d> EgoPlannerManager::getCurrentObstacles() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return obstacles_;
}

// ===== 遥控器接管控制接口实现 =====

void EgoPlannerManager::setRemoteControlStatus(bool is_manual_mode) {
    rc_manual_override_.store(is_manual_mode);

    if (is_manual_mode) {
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogWarn()
            << "🎮 [RC OVERRIDE] Remote control switched to MANUAL mode! Planner will be suspended.";
    } else {
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
            << "✅ [RC OVERRIDE] Remote control switched to AUTO mode. System ready for new commands.";
    }
}

// ===== 辅助函数实现 =====

Eigen::Vector3d EgoPlannerManager::filterSensorVelocity(
    const Eigen::Vector3d& raw_velocity) {
    Eigen::Vector3d sanitized_velocity = raw_velocity;
    if (!sanitized_velocity.allFinite()) {
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogWarn()
            << "[STITCH] Non-finite sensor velocity detected, reset to zero. raw=["
            << raw_velocity.x() << "," << raw_velocity.y() << "," << raw_velocity.z() << "]";
        sanitized_velocity.setZero();
    }

    const double alpha = std::max(0.0, std::min(1.0, stitch_velocity_lpf_alpha_));
    if (!sensor_velocity_filter_initialized_) {
        filtered_sensor_velocity_ = sanitized_velocity;
        sensor_velocity_filter_initialized_ = true;
    } else {
        filtered_sensor_velocity_ =
            alpha * sanitized_velocity + (1.0 - alpha) * filtered_sensor_velocity_;
    }

    for (int axis = 0; axis < 3; ++axis) {
        if (std::abs(filtered_sensor_velocity_[axis]) < stitch_velocity_deadband_mps_) {
            filtered_sensor_velocity_[axis] = 0.0;
        }
    }

    const double filtered_speed_norm = filtered_sensor_velocity_.norm();
    if (max_vel_ > 1e-6 && filtered_speed_norm > max_vel_) {
        filtered_sensor_velocity_ =
            filtered_sensor_velocity_ / filtered_speed_norm * max_vel_;
    }

    return filtered_sensor_velocity_;
}

void EgoPlannerManager::resetStitchRecoveryState() {
    sensor_recovery_active_ = false;
    stitch_exit_stable_count_ = 0;
    filtered_sensor_velocity_.setZero();
    sensor_velocity_filter_initialized_ = false;
}

void EgoPlannerManager::resetPlanner() {
    // 清空轨迹和目标点
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        global_waypoints_.clear();
        last_traj_.clear();
        has_traj_ = false;
        resetStitchRecoveryState();
    }

    // 清空共享上下文中的轨迹
    if (shared_context_) {
        std::lock_guard<std::mutex> lock(shared_context_->mtx);
        shared_context_->new_trajectory.clear();
        shared_context_->has_new_trajectory = false;
    }

    // ✅ Fix隐患6：重置地面站指令缓存，防止切回自动时意外执行旧指令
    server_command_id_.store(-1);
    server_cmd_updated_.store(false);

    LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
        << "🔄 [PLANNER RESET] All trajectories, waypoints, stitch recovery state, and GCS commands cleared.";
}

// 定义静态常量
constexpr double EgoPlannerManager::PLANNING_DELAY_PREDICTION;

EgoPlannerManager::EgoPlannerManager()
    : obstacles_updated_(false),
      result_available_(false),
      result_processed_(true),
      server_target_pos_(Eigen::Vector3d::Zero()) {  // Fix #3: 显式初始化目标位置
}

EgoPlannerManager::~EgoPlannerManager() {
    stop();        // 停止单线程规划器
    stopThreads(); // 停止多线程架构
}

bool EgoPlannerManager::init() {
    // 创建RealTimePlanner实例（EgoPlanner 8.8完整版）
    planner_ = std::make_shared<ego_planner::RealTimePlanner>();
    if (!planner_) {
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogError() << "Failed to create RealTimePlanner instance";
        return false;
    }

    try {
        // === 参数对齐EgoPlanner-8.8 (与planning_thread.cpp保持一致) ===
        double max_vel = 5.0;   // 最大速度 (m/s) - 实机建议先设小一点
        double max_acc = 1.0;   // 最大加速度 (m/s²)
        double max_jerk = 2.0;  // 最大加加速度 (m/s³)

        // EgoPlanner 9.2 版本初始化 - 使用更高的性能参数
        planner_->init(max_vel, max_acc, max_jerk);
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
            << "EgoPlanner-9.2 params initialized: vel=" << max_vel
            << ", acc=" << max_acc << ", jerk=" << max_jerk;

        // 地图参数初始化 - 3D 浮动滚动地图配置
        // 使用头文件中定义的成员变量，严禁硬编码
        Eigen::Vector3d origin = map_origin_;
        planner_->initEsdfMap(map_x_size_, map_y_size_, map_z_size_,
                              map_resolution_, origin, map_inflate_);
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
            << "ESDF map initialized (3D Rolling Map): size=[" << map_x_size_ << "," << map_y_size_ << "," << map_z_size_ << "]m"
            << ", resolution=" << map_resolution_ << "m, inflate=" << map_inflate_ << "m";

        // 设置全局路径 (如果有的话)
        if (!global_waypoints_.empty()) {
            planner_->setGlobalPath(global_waypoints_);
            LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
                << "Global path set: " << global_waypoints_.size() << " waypoints";
        }

        // 初始化机器人状态
        planner_->updateRobotState(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());

        // 注意：8.8版本不再需要手动启动规划线程，通过asyncPlan函数直接调用performReplanning
        // 这使得轨迹拼接逻辑更加可控和精确

        result_processed_ = true;

        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
            << "🚀 EgoPlanner-8.8 integration complete with trajectory stitching support";

        // === 初始化可进化状态机评估系统 ===
        evolution_system_ = std::make_shared<evolution::EvolutionSystem>();
        if (evolution_system_->init("/opt/usr/uav_ws/plan_log/evolution")) {
            evolution_initialized_ = true;
            evolution_system_->setPlannerInitialized(true);
            last_evolution_tick_time_ = std::chrono::steady_clock::now();

            // 运行时从配置文件加载profile/scenario/trigger，无需重编译
            auto [rt_profile, rt_scenario, rt_trigger, rt_hs_window, rt_max_evo] = loadEvolutionConfig();
            evolution_system_->setEvolutionTriggerEnabled(rt_trigger);

            const char* profile_name = getEvaluationProfileName(rt_profile);
            evolution::EvaluationWeights custom_weights = buildHilEvaluationWeights(rt_profile, rt_hs_window);
            custom_weights.max_evolution_count = rt_max_evo;

            evolution_system_->setWeights(custom_weights);
            evolution_system_->setExperimentTags(rt_scenario.c_str(), profile_name);

            LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
                << "🧬 EvolutionSystem initialized successfully"
                << " | trigger=" << (rt_trigger ? "ON" : "OFF(evaluate-only)")
                << " | scenario=" << rt_scenario
                << " | profile=" << profile_name
                << " | hs_window=" << rt_hs_window << "s"
                << " | max_evo_count=" << rt_max_evo
                << " | weights=[safe=" << custom_weights.w_safety
                << ", robust=" << custom_weights.w_robust
                << ", realtime=" << custom_weights.w_realtime
                << ", logistics=" << custom_weights.w_logistics
                << "]";
        } else {
            LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogWarn()
                << "⚠️ EvolutionSystem initialization failed (non-fatal)";
        }

    } catch (const std::exception& e) {
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogError()
            << "Failed to initialize EgoPlanner-8.8: " << e.what();
        return false;
    }

    return true;
}

void EgoPlannerManager::stop() {
    if (planner_) {
        planner_->stopPlanning();
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo() << "RealTime planner stopped";
    }

    LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo() << "EgoPlanner manager stopped";
}

void EgoPlannerManager::updateObstacles(const adsfi::Objec3dVector& obstacles) {
    std::lock_guard<std::mutex> lock(data_mutex_);
        // ==================== 【P2-1修复】障碍物数量骤降保护 ====================
    // 问题：雷达某一帧可能只返回1个目标（正常帧40-50个），
    //       如果恰好在地图滚动前发生，会导致ESDF重建后几乎没有障碍物。
    // 修复：当新数据量 < 上一帧的30% 且上一帧有足够数据时，跳过本次更新。
    size_t prev_count = obstacles_.size();
    size_t new_count = obstacles.size();
    
    if (prev_count >= 5 && new_count > 0 && new_count < prev_count * 0.3) {
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogWarn()
            << "⚠️ Obstacle count dropped sharply: " << prev_count 
            << " → " << new_count << ", keeping previous frame (anti-flicker protection)";
        // 不更新obstacles_，保留上一帧的完整数据
        // 但仍然标记已更新，避免卡住
        obstacles_updated_ = true;
        return;
    }
    // ==================== 【修复结束】 ====================

    obstacles_.clear();
    for (const auto& obj : obstacles) {
        obstacles_.push_back(convertObstacle(obj));
    }
    obstacles_updated_ = true;

    // 更新到RealTimePlanner
    planner_->updateObstacles(obstacles_);

    // 更新到进化系统（转换为BoxObstacle格式）
    if (evolution_system_ && evolution_initialized_) {
        std::vector<evolution::BoxObstacle> evo_boxes;
        evo_boxes.reserve(obstacles_.size());
        for (const auto& obj : obstacles_) {
            evolution::BoxObstacle box;
            box.x = obj.rect3d.center.x;
            box.y = obj.rect3d.center.y;
            box.z = obj.rect3d.center.z;
            box.width = obj.rect3d.size.x;
            box.length = obj.rect3d.size.y;
            box.height = obj.rect3d.size.z;
            evo_boxes.push_back(box);
        }
        evolution_system_->updateObstacles(evo_boxes);
    }

    LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
        << "Updated " << obstacles_.size() << " obstacles to RealTimePlanner";
}

void EgoPlannerManager::setGlobalWaypoints(const std::vector<ego_planner::PathPoint>& waypoints) {
    std::lock_guard<std::mutex> lock(data_mutex_);

    // 保存全局路径
    global_waypoints_ = waypoints;

    // 设置到RealTimePlanner（支持滚动地图的长距离路径）
    planner_->setGlobalPath(global_waypoints_);

    LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
        << "Set " << global_waypoints_.size() << " global waypoints to RealTimePlanner (rolling map ready)";
}

void EgoPlannerManager::asyncPlan(const Eigen::Vector3d& position,
                                  const Eigen::Vector3d& velocity,
                                  const Eigen::Vector3d& acceleration) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    (void)acceleration;

    auto now = std::chrono::steady_clock::now();

    // 计算未来生效时间 (关键：补偿执行延迟)
    auto future_valid_time = now + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(PLANNING_DELAY_PREDICTION)
    );

    // === 核心改进：轨迹拼接逻辑 (移植自EgoPlanner-8.8 planning_thread.cpp) ===
    Eigen::Vector3d start_pos, start_vel, start_acc;
    Eigen::Vector3d traj_start_pos, traj_start_vel, traj_start_acc;
    const Eigen::Vector3d filtered_velocity = filterSensorVelocity(velocity);
    bool use_stitching = false;
    double tracking_error = 0.0;
    bool tracking_error_valid = false;
    double t_rel = 0.0;

    if (has_traj_) {
        // 计算相对时间
        t_rel = std::chrono::duration<double>(future_valid_time - last_traj_start_time_).count();

        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogDebug()
            << "Attempting trajectory stitching: t_rel=" << t_rel << "s";

        // 尝试从上一条轨迹采样 (实现平滑拼接的关键)
        if (getStateFromTrajectory(last_traj_, t_rel, traj_start_pos, traj_start_vel, traj_start_acc)) {
            tracking_error = (traj_start_pos - position).norm();
            tracking_error_valid = true;

            if (!sensor_recovery_active_ &&
                tracking_error > stitch_error_enter_threshold_m_) {
                sensor_recovery_active_ = true;
                stitch_exit_stable_count_ = 0;
                LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogWarn()
                    << "[STITCH] switch -> SENSOR_RECOVERY, err=" << tracking_error
                    << "m, enter_threshold=" << stitch_error_enter_threshold_m_
                    << "m, filtered_vel=[" << filtered_velocity.x() << ","
                    << filtered_velocity.y() << "," << filtered_velocity.z() << "]";
            }

            if (sensor_recovery_active_) {
                if (tracking_error < stitch_error_exit_threshold_m_) {
                    ++stitch_exit_stable_count_;
                    if (stitch_exit_stable_count_ >= stitch_exit_stable_cycles_required_) {
                        sensor_recovery_active_ = false;
                        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
                            << "[STITCH] switch -> TRAJ_STITCH, err=" << tracking_error
                            << "m, stable_cycles=" << stitch_exit_stable_count_
                            << "/" << stitch_exit_stable_cycles_required_
                            << ", exit_threshold=" << stitch_error_exit_threshold_m_ << "m";
                        stitch_exit_stable_count_ = 0;
                    }
                } else {
                    stitch_exit_stable_count_ = 0;
                }
            } else {
                stitch_exit_stable_count_ = 0;
            }

            if (!sensor_recovery_active_) {
                start_pos = traj_start_pos;
                start_vel = traj_start_vel;
                start_acc = traj_start_acc;
                use_stitching = true;

                static int stitch_mode_log_cnt = 0;
                if (++stitch_mode_log_cnt % 10 == 0) {
                    LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
                        << "[STITCH] using trajectory stitch, err=" << tracking_error
                        << "m, t_rel=" << t_rel << "s, start_pos=["
                        << start_pos.x() << "," << start_pos.y() << "," << start_pos.z() << "]";
                }
            }
        } else {
            LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogWarn()
                << "[STITCH] Failed to sample previous trajectory at t_rel="
                << t_rel << "s, fallback to sensor recovery";
        }
    }

    // 无法拼接时使用真实恢复兜底
    if (!use_stitching) {
        start_pos = position + filtered_velocity * PLANNING_DELAY_PREDICTION;
        start_vel = filtered_velocity;
        start_acc = Eigen::Vector3d::Zero();

        static int sensor_recovery_log_cnt = 0;
        if (++sensor_recovery_log_cnt % 10 == 0) {
            LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
                << "[STITCH] using sensor recovery, start_pos=[" << start_pos.x() << ","
                << start_pos.y() << "," << start_pos.z() << "], vel=["
                << start_vel.x() << "," << start_vel.y() << "," << start_vel.z()
                << "], acc=0, recovery_active=" << (sensor_recovery_active_ ? 1 : 0)
                << ", tracking_error=" << (tracking_error_valid ? tracking_error : -1.0)
                << "m, delay=" << PLANNING_DELAY_PREDICTION << "s";
        }
    }

    // === 滚动地图更新 (EgoPlanner 9.2) ===
    // 【验证模式】使用理论拼接起点 start_pos 更新地图，让障碍物加载跟随规划路径
    if (needMapUpdate(start_pos)) {
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
            << "🗺️ Updating rolling map (Verification Mode): center_pos=[" << start_pos.x() << "," << start_pos.y() << "," << start_pos.z() << "]";
        updateMapPosition(start_pos);
    }

    // 更新规划器内部状态
    planner_->updateRobotState(start_pos, start_vel, start_acc);

    // 执行重规划 (注意：新版RealTimePlanner支持直接传入起始状态)
    bool plan_success = planner_->performReplanning(start_pos, start_vel, start_acc);

    // 🆕 更新规划成功状态（用于control_thread_动态设置fail_flag）
    last_plan_success_.store(plan_success);

    // 处理规划结果
    std::vector<ego_planner::PathPoint> trajectory;
    if (plan_success && planner_->getCurrentTrajectory(trajectory)) {
        // === 更新拼接状态用于下一次规划 (轨迹拼接的关键状态管理) ===
        last_traj_ = trajectory;
        last_traj_start_time_ = future_valid_time;
        has_traj_ = true;

        // 转换并保存结果供外部获取
        latest_result_ = convertToPlanningResult(trajectory);
        result_available_ = true;
        result_processed_ = false;

        // 导出调试数据
        exportDataForVisualization(trajectory, obstacles_);

        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
            << "-----------------------------------------";
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
            << "✅✅✅ [REPLAN OK] 重规划成功！轨迹点数=" << trajectory.size()
            << "  stitch_mode=" << (use_stitching ? "TRAJ_STITCH" : "SENSOR_RECOVERY")
            << "  耗时=" << std::chrono::duration<double>(std::chrono::steady_clock::now() - now).count() * 1000 << "ms";
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
            << "-----------------------------------------";
    } else {
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogError()
            << "❌ Planning FAILED: plan_success=" << plan_success
            << ", trajectory_size=" << trajectory.size();

        // 规划失败时必须清空旧轨迹，避免控制线程继续跟随过期轨迹
        last_traj_.clear();
        has_traj_ = false;
        resetStitchRecoveryState();
        result_available_ = false;
        result_processed_ = true;
        latest_result_ = adsfi::PlanningResultForControl{};

        if (shared_context_) {
            std::lock_guard<std::mutex> shared_lock(shared_context_->mtx);
            shared_context_->new_trajectory.clear();
            shared_context_->has_new_trajectory = false;
        }

        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogWarn()
            << "Stale trajectory cache cleared after planning failure, stitch recovery state reset";
    }
}

bool EgoPlannerManager::getLatestResult(adsfi::PlanningResultForControl& result) {
    // 检查是否有新数据可用且未被处理
    if (!result_available_.load() || result_processed_.load()) {
        return false;
    }

    std::lock_guard<std::mutex> lock(data_mutex_);
    result = latest_result_;
    return true;
}

// === 多线程架构实现 (EgoPlanner 9.2) ===

bool EgoPlannerManager::initializeEgoPlannerThreads(std::shared_ptr<::IOAdapter> io_adapter) {
    // 保存IO适配器引用
    io_adapter_ = io_adapter;

    // 创建共享上下文
    shared_context_ = std::make_shared<SharedContext>();
    if (!shared_context_) {
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogError() << "Failed to create SharedContext";
        return false;
    }

    // 初始化共享参数
    shared_context_->is_simulation = false;  // 实机模式
    shared_context_->program_running = true;
    shared_context_->trajectory_valid_time = std::chrono::steady_clock::now();

    LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
        << "🚀 EgoPlanner 9.2 multi-thread architecture initialized successfully";

    return true;
}

bool EgoPlannerManager::startEgoPlannerThreads() {
    if (threads_running_.load()) {
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogWarn() << "Threads already running";
        return true;
    }

    if (!shared_context_) {
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogError() << "SharedContext not initialized";
        return false;
    }

    try {
        // 启动PlanningLoop线程 (2Hz)
        planning_thread_ = std::thread([this]() {
            LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo() << "📡 PlanningLoop thread started (2Hz)";

            auto next_time = std::chrono::steady_clock::now();
            const std::chrono::milliseconds planning_interval(500); // 2Hz = 500ms

            while (threads_running_.load() && shared_context_->program_running.load()) {
                auto loop_start = std::chrono::steady_clock::now();

                // 1. 读取IOAdapter数据（实际硬件数据）
                Eigen::Vector3d robot_pos, robot_vel, robot_acc;
                FlightState current_state;

                {
                    std::lock_guard<std::mutex> lock(shared_context_->mtx);
                    robot_pos = shared_context_->robot_pos;
                    robot_vel = shared_context_->robot_vel;
                    robot_acc = shared_context_->robot_acc;
                    current_state = shared_context_->flight_state;
                }

                // 2. 只在EXECUTING状态下执行规划
                if (current_state == FlightState::EXECUTING) {
                    // 检查是否到达目标
                    // [FIX-HIL] 与ControlLoop一致: XY<2.0 && Z<0.6, 避免T_CLIMB后Z偏差导致任务永远失败
                    if (!global_waypoints_.empty()) {
                        auto& goal = global_waypoints_.back();
                        Eigen::Vector3d goal_pos_v(goal.x, goal.y, goal.z);
                        double xy_err_plan = (robot_pos.head<2>() - goal_pos_v.head<2>()).norm();
                        double z_err_plan  = std::abs(robot_pos.z() - goal_pos_v.z());

                        if (xy_err_plan < 2.0 && z_err_plan < 0.6) {
                            LOG_SPACE::GetLoggerIns("PLANNING_LOOP")->LogInfo()
                                << "🏁 Goal reached (xy=" << xy_err_plan << "m, z=" << z_err_plan << "m)";
                            shared_context_->goal_reached = true;

                            if (evolution_system_ && evolution_enabled_) {
                                evolution_system_->notifyMissionSuccess();
                                evolution_system_->saveMetrics();
                                evolution_system_->saveStatePoolYaml();
                            }
                        } else {
                            // 执行规划
                            auto plan_start_time = std::chrono::steady_clock::now();
                            asyncPlan(robot_pos, robot_vel, robot_acc);
                            auto plan_end_time = std::chrono::steady_clock::now();
                            double plan_time_ms = std::chrono::duration<double, std::milli>(
                                plan_end_time - plan_start_time).count();

                            // 获取规划结果并更新到SharedContext
                            std::vector<ego_planner::PathPoint> trajectory;
                            getLocalPlanTrajResults(trajectory);

                            bool plan_ok = last_plan_success_.load() && !trajectory.empty();

                            // 通知进化系统规划结果
                            if (evolution_system_ && evolution_enabled_) {
                                evolution_system_->notifyPlanResult(plan_ok, plan_time_ms);
                            }

                            if (plan_ok) {
                                std::lock_guard<std::mutex> lock(shared_context_->mtx);
                                shared_context_->new_trajectory = trajectory;
                                shared_context_->has_new_trajectory = true;
                                // 关键时序修复：使用规划时计算的未来生效时间，不能用 now()
                                // asyncPlan 在 future_valid_time(=now+100ms) 处规划，控制线程也需从该时刻起吃轨迹
                                shared_context_->trajectory_valid_time = last_traj_start_time_;

                                LOG_SPACE::GetLoggerIns("PLANNING_LOOP")->LogDebug()
                                    << "✅ New trajectory generated with " << trajectory.size() << " points";
                            } else {
                                // 规划失败或轨迹为空，清掉共享缓存，防止控制线程复用旧轨迹
                                std::lock_guard<std::mutex> lock(shared_context_->mtx);
                                shared_context_->new_trajectory.clear();
                                shared_context_->has_new_trajectory = false;

                                LOG_SPACE::GetLoggerIns("PLANNING_LOOP")->LogWarn()
                                    << "⚠️ Planning failed or empty trajectory, cleared shared trajectory cache";
                            }
                        }
                    }

                    // === 可进化状态机 tick (Evolution System) ===
                    if (evolution_system_ && evolution_enabled_) {
                        auto now_evo = std::chrono::steady_clock::now();
                        double dt_evo = std::chrono::duration<double>(
                            now_evo - last_evolution_tick_time_).count();
                        last_evolution_tick_time_ = now_evo;

                        evolution_system_->updatePosition(robot_pos, robot_vel);

                        {
                            std::lock_guard<std::mutex> lock(data_mutex_);
                            if (!global_waypoints_.empty()) {
                                auto& g = global_waypoints_.back();
                                evolution_system_->updateGoal(Eigen::Vector3d(g.x, g.y, g.z));
                            }
                        }

                        // 记录 tick 前的进化状态，用于检测 active→inactive 转换
                        bool evo_was_active = evolution_system_->isEvolutionActive();

                        evolution_system_->tick(dt_evo);

                        bool evo_now_active = evolution_system_->isEvolutionActive();

                        // 【关键修复】进化退出后强制清除旧轨迹，防止EgoPlanner从进化前的位置拼接
                        // 对齐 sloth-core StateObjPlanner::enter() 中 has_active_traj_=false 的逻辑：
                        // 进化完成后UAV已在新位置，旧轨迹起点在进化前的位置，
                        // 必须丢弃旧轨迹让下次 asyncPlan 从当前位置重新规划
                        if (evo_was_active && !evo_now_active) {
                            {
                                std::lock_guard<std::mutex> lock(data_mutex_);
                                last_traj_.clear();
                                has_traj_ = false;
                                resetStitchRecoveryState();
                            }
                            {
                                std::lock_guard<std::mutex> lock(shared_context_->mtx);
                                shared_context_->new_trajectory.clear();
                                shared_context_->has_new_trajectory = false;
                            }
                            // 通知控制线程清除局部轨迹缓存
                            shared_context_->evolution_trajectory_invalidated.store(true);
                            evolution_system_->activateReplanGracePeriod();
                            LOG_SPACE::GetLoggerIns("PLANNING_LOOP")->LogInfo()
                                << "🧬 [EVO→OBJ_PLANNER] Evolution deactivated, "
                                << "cleared stale trajectory to force replan from current pos=["
                                << robot_pos.x() << "," << robot_pos.y() << "," << robot_pos.z() << "]";
                        }

                        static int evo_log_cnt = 0;
                        if (++evo_log_cnt % 20 == 0) {
                            LOG_SPACE::GetLoggerIns("PLANNING_LOOP")->LogInfo()
                                << "🧬 [EVOLUTION] state=" << evolution_system_->getCurrentStateName()
                                << ", active=" << evolution_system_->isEvolutionActive()
                                << ", HS=" << evolution_system_->getLastHealthScore()
                                << ", tick_dt=" << dt_evo << "s";
                        }
                    }
                } else {
                    // 非EXECUTING状态，不执行规划
                    static int log_count = 0;
                    if (log_count++ % 40 == 0) {  // 每20秒打印一次
                        LOG_SPACE::GetLoggerIns("PLANNING_LOOP")->LogDebug()
                            << "⏸️ Not in EXECUTING state, skipping planning";
                    }
                }

                // 等待下一个周期
                next_time += planning_interval;
                std::this_thread::sleep_until(next_time);
            }

            LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo() << "📡 PlanningLoop thread stopped";
        });

        // 启动ControlLoop线程 (100Hz)
        control_thread_ = std::thread([this]() {
            LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo() << "🎮 ControlLoop thread started (100Hz)";

            // FSM状态机初始化
            FlightState current_state = FlightState::IDLE;

            // 轨迹相关变量
            std::vector<ego_planner::PathPoint> local_trajectory;
            auto trajectory_start_time = std::chrono::steady_clock::now();
            const double TRAJECTORY_TIME_STEP = 0.01;  // 10ms = 100Hz

            // 起飞降落相关参数
            const double LAND_CHECK_HEIGHT = 0.3;  // 判定已落地的地面高度 (米)
            Eigen::Vector3d initial_takeoff_pos;    // 记录起飞点

            // 自动解锁相关参数
            int auto_arm_counter = 0;
            const int AUTO_ARM_DELAY = 200;  // 2秒延时 (10ms * 200)

            // 目标位置（从全局路径获取）
            Eigen::Vector3d goal_pos;

            auto next_time = std::chrono::steady_clock::now();
            const std::chrono::milliseconds control_interval(10); // 100Hz = 10ms

            while (threads_running_.load() && shared_context_->program_running.load()) {
                auto loop_start = std::chrono::steady_clock::now();

                // 1. 获取传感器数据（获取数据时会更新 last_ins_update_ 时间戳）
                PlanningInertialData_t ins_data;
                if (io_adapter_) {
                    ins_data = io_adapter_->GetInertialData();
                }

                // 2. 惯导超时熔断检查（分状态安全保护）
                // 注意：IsINSActive() 检查的是上一次 GetInertialData() 之后的时间间隔
                if (io_adapter_ && !io_adapter_->IsINSActive()) {
                    static int ins_fatal_warn_count = 0;
                    if (ins_fatal_warn_count++ % 10 == 0) {
                        LOG_SPACE::GetLoggerIns("CONTROL_LOOP")->LogError()
                            << "🚨 [FATAL] INS TIMEOUT! Analyzing flight state for failsafe...";
                    }

                    int safe_command_id = CMD_ENGINE_STOP;

                    // ✅【修改后】简化为只判断是否处于 EXECUTING (PLANNING模式) 状态
                    // 在新的简化逻辑中，只要是 EXECUTING，就认为是在执行任务(空中)
                    bool is_in_air = (current_state == FlightState::EXECUTING);

                    if (is_in_air) {
                        // === 空中保护策略 ===
                        safe_command_id = CMD_AUTO_LAND; // 触发自动降落

                        // 关键：强制复位FlyStatus为0 (退出避障模式，回归基础控制)
                        current_fly_status_.store(0);

                        if (ins_fatal_warn_count % 10 == 1) {
                            LOG_SPACE::GetLoggerIns("CONTROL_LOOP")->LogWarn()
                                << "⚠️ [AIR FAILSAFE] INS Timeout detected in air! "
                                << "Action: CMD_AUTO_LAND (15) & FlyStatus=0";
                        }
                    } else {
                        // === 地面保护策略 ===
                        safe_command_id = CMD_ENGINE_STOP; // 直接停机

                        if (ins_fatal_warn_count % 10 == 1) {
                            LOG_SPACE::GetLoggerIns("CONTROL_LOOP")->LogWarn()
                                << "⚠️ [GROUND FAILSAFE] INS Timeout detected on ground. "
                                << "Action: CMD_ENGINE_STOP";
                        }
                    }

                    // 发送保护指令 (位置速度加速度给0，由飞控处理降落逻辑)
                    io_adapter_->SendCommand(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
                                           Eigen::Vector3d::Zero(), 0.0, safe_command_id);

                    std::this_thread::sleep_for(std::chrono::milliseconds(50));
                    continue;
                }

                if (!ins_data.position_valid) {
                    if (current_state != FlightState::IDLE) {
                        static int log_count = 0;
                        if (log_count++ % 100 == 0) {
                            LOG_SPACE::GetLoggerIns("CONTROL_LOOP")->LogWarn()
                                << "⚠️ INS Invalid during flight!";
                        }
                    }
                    std::this_thread::sleep_for(std::chrono::milliseconds(10));
                    continue;
                }

                Eigen::Vector3d current_pos(ins_data.position_x, ins_data.position_y, ins_data.position_z);
                Eigen::Vector3d current_vel = Eigen::Vector3d::Zero();
                if (ins_data.velocity_valid) {
                    current_vel << ins_data.velocity_x, ins_data.velocity_y, ins_data.velocity_z;
                }

                // 获取姿态数据
                double current_roll = 0.0, current_pitch = 0.0;
                double current_heading_raw = 0.0;   // INS原始航向角(ENU)：东为0,逆时针为正
                double current_yaw_enu = 0.0;       // ENU yaw：东为0,逆时针为正
                if (ins_data.attitude_valid) {
                    current_roll = ins_data.roll;
                    current_pitch = ins_data.pitch;
                    current_heading_raw = ins_data.yaw;  // ParseAttitude已在底层完成NED→ENU转换
                    current_yaw_enu = current_heading_raw;  // 已是ENU yaw，无需再次转换
                }

                // 3. 更新共享数据给规划线程
                {
                    std::lock_guard<std::mutex> lock(shared_context_->mtx);
                    shared_context_->robot_pos = current_pos;
                    shared_context_->robot_vel = current_vel;
                    shared_context_->robot_roll = current_roll;
                    shared_context_->robot_pitch = current_pitch;
                    shared_context_->robot_yaw = current_yaw_enu;  // 存ENU yaw
                    shared_context_->flight_state = current_state;
                }

                // 4. 获取目标位置（从全局路径）
                {
                    std::lock_guard<std::mutex> lock(data_mutex_);  // ✅ 加锁保护（Fix隐患3）
                    if (!global_waypoints_.empty()) {
                        auto& goal = global_waypoints_.back();
                        goal_pos = Eigen::Vector3d(goal.x, goal.y, goal.z);
                    }
                }

                // ===== 🆕 遥控器最高优先级接管逻辑 (在FSM之前执行) =====
                if (rc_manual_override_.load()) {
                    // 遥控器切入手动模式
                    if (current_state != FlightState::MANUAL_CTRL) {
                        // 刚检测到接管，立即切换状态
                        LOG_SPACE::GetLoggerIns("CONTROL_LOOP")->LogWarn()
                            << "🎮 [RC OVERRIDE DETECTED] Force switching to MANUAL_CTRL! Previous state: "
                            << (static_cast<int>(current_state));

                        current_state = FlightState::MANUAL_CTRL;

                        // 关键：清空规划数据、重置目标点、将 FlyStatus 设为 0
                        current_fly_status_.store(0);
                        resetPlanner();

                        // 清空本地轨迹
                        local_trajectory.clear();

                        // ✅ Fix隐患2：立即同步状态到 SharedContext，防止下一帧出现 Race Condition
                        {
                            std::lock_guard<std::mutex> lock(shared_context_->mtx);
                            shared_context_->flight_state = FlightState::MANUAL_CTRL;
                        }

                        LOG_SPACE::GetLoggerIns("CONTROL_LOOP")->LogWarn()
                            << "🔄 [RC OVERRIDE] All planning data cleared. FlyStatus=0. Planner suspended. SharedContext state synced.";
                    }

                    // 在 MANUAL_CTRL 状态下，持续发送零速度指令（确保不产生残留控制量）
                    // 遥控器接管期间，FSM被完全绕过
                    AutoFlightCmd autoflight_cmd;
                    autoflight_cmd.x_speed = 0.0;
                    autoflight_cmd.y_speed = 0.0;
                    autoflight_cmd.z_speed = 0.0;
                    autoflight_cmd.yaw_error = 0.0;
                    autoflight_cmd.yaw_rate = 0.0;
                    autoflight_cmd.fly_status = 0;  // 正常模式
                    autoflight_cmd.fail_flag = 0;
                    autoflight_cmd.command_id = CMD_EXTERNAL_CONTROL;  // 外控模式
                    autoflight_cmd.timestamp = std::chrono::duration_cast<std::chrono::duration<double>>(
                        std::chrono::steady_clock::now().time_since_epoch()).count();

                    // 写入 SharedContext（零速度，让遥控器完全接管）
                    {
                        std::lock_guard<std::mutex> lock(shared_context_->mtx);
                        shared_context_->final_cmd = autoflight_cmd;
                        shared_context_->has_new_cmd = true;
                    }

                    // 记录日志
                    logFlightControlData(current_state, current_pos, Eigen::Vector3d::Zero(),
                                        Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), current_yaw_enu,
                                        CMD_EXTERNAL_CONTROL, autoflight_cmd, ins_data);

                    // 跳过后续的 FSM switch 语句，直接进入下一个循环
                    next_time += control_interval;
                    std::this_thread::sleep_until(next_time);
                    continue;
                } else {
                    // 遥控器未接管（处于自动模式档位）
                    if (current_state == FlightState::MANUAL_CTRL) {
                        // 刚从手动切回自动 -> 必须进入 IDLE 等待重新下发指令，绝不能自动恢复任务
                        LOG_SPACE::GetLoggerIns("CONTROL_LOOP")->LogInfo()
                            << "✅ [RC OVERRIDE RELEASED] RC switched to AUTO mode. Resetting to STANDBY.";

                        current_state = FlightState::IDLE;

                        // ✅【新增】强制重置内部规划状态为 STANDBY，等待地面站再次发送 ID 24 激活
                        // 这样更安全，防止切回瞬间飞机突然按照旧目标冲出去
                        planner_state_.store(PlannerState::STANDBY);
                        current_fly_status_.store(0);  // 正常模式
                        resetPlanner();  // 确保清空数据

                        // ✅ 同步状态到 SharedContext
                        {
                            std::lock_guard<std::mutex> lock(shared_context_->mtx);
                            shared_context_->flight_state = FlightState::IDLE;
                        }

                        LOG_SPACE::GetLoggerIns("CONTROL_LOOP")->LogInfo()
                            << "🔄 [STATE RESET] Planner state reset to STANDBY, waiting for CMD 24.";
                    }
                }

                // 5. 简化的FSM状态机（仅 STANDBY 和 PLANNING 两个状态）
                Eigen::Vector3d target_pos = current_pos;
                Eigen::Vector3d target_vel = Eigen::Vector3d::Zero();
                Eigen::Vector3d target_acc = Eigen::Vector3d::Zero();
                double target_yaw = current_yaw_enu;
                double target_yaw_rate = 0.0;  // 轨迹前馈偏航角速度(ENU逆时针为正)
                int command_id = CMD_EXTERNAL_CONTROL;  // 默认外控模式

                // 检查当前规划器状态
                PlannerState current_planner_state = planner_state_.load();

                if (current_planner_state == PlannerState::PLANNING) {
                    // ===== PLANNING 状态：执行避障规划 =====

                    command_id = CMD_PROGRAM_CONTROL;

                    // ✅【修正 1】必须更新局部变量 current_state，否则 Step 6 会误判
                    current_state = FlightState::EXECUTING;

                    // 检查并切换新轨迹
                    {
                        std::lock_guard<std::mutex> lock(shared_context_->mtx);

                        // 【关键修复】进化退出时清除控制线程的局部轨迹缓存
                        // 防止控制线程继续跟踪进化前EgoPlanner生成的旧轨迹
                        if (shared_context_->evolution_trajectory_invalidated.exchange(false)) {
                            local_trajectory.clear();
                            LOG_SPACE::GetLoggerIns("CONTROL_LOOP")->LogInfo()
                                << "🧬 [EVO EXIT] Cleared local trajectory cache, hovering until new replan";
                        }

                        if (shared_context_->has_new_trajectory) {
                            auto now = std::chrono::steady_clock::now();

                            if (now >= shared_context_->trajectory_valid_time) {
                                local_trajectory = shared_context_->new_trajectory;
                                shared_context_->has_new_trajectory = false;

                                // 对齐轨迹时间
                                double lag = std::chrono::duration_cast<std::chrono::duration<double>>(
                                    now - shared_context_->trajectory_valid_time).count();
                                if (lag > 0.03) {
                                    trajectory_start_time = now;
                                    LOG_SPACE::GetLoggerIns("CONTROL_LOOP")->LogWarn()
                                        << "⚠️ Trajectory lag detected (" << lag << "s). Re-aligning.";
                                } else {
                                    trajectory_start_time = shared_context_->trajectory_valid_time;
                                }

                                LOG_SPACE::GetLoggerIns("CONTROL_LOOP")->LogDebug()
                                    << "✅ New trajectory loaded: " << local_trajectory.size() << " points";
                            }
                        }

                        // 更新共享上下文状态为 EXECUTING（保持与原有逻辑兼容）
                        shared_context_->flight_state = FlightState::EXECUTING;
                    }

                    // 采样轨迹
                    // 关键：规划失败时禁止继续沿旧轨迹飞，直接清空悬停，等待下次成功重规划
                    if (!last_plan_success_.load()) {
                        local_trajectory.clear();
                        target_pos = current_pos;
                        target_vel.setZero();
                        target_acc.setZero();
                        target_yaw = current_yaw_enu;
                        target_yaw_rate = 0.0;

                        // 【对齐sloth-core】规划失败时重置跟踪目标为哨兵值，
                        // 避免悬停状态下的"零误差"被计入RMSE统计
                        if (evolution_system_ && evolution_initialized_) {
                            evolution_system_->updateTrackingTarget(
                                Eigen::Vector3d(99999.0, 99999.0, 99999.0));
                        }
                    } else if (!local_trajectory.empty()) {
                        auto now = std::chrono::steady_clock::now();
                        double elapsed = std::chrono::duration_cast<std::chrono::duration<double>>(
                            now - trajectory_start_time).count();
                        double t = elapsed / TRAJECTORY_TIME_STEP;
                        int idx = (int)t;
                        double alpha = t - idx;

                        if (idx < static_cast<int>(local_trajectory.size()) - 1) {
                            const auto& p0 = local_trajectory[idx];
                            const auto& p1 = local_trajectory[idx + 1];

                            // 线性插值
                            target_pos = (1-alpha)*Eigen::Vector3d(p0.x,p0.y,p0.z) +
                                        alpha*Eigen::Vector3d(p1.x,p1.y,p1.z);
                            target_vel = (1-alpha)*Eigen::Vector3d(p0.vx,p0.vy,p0.vz) +
                                        alpha*Eigen::Vector3d(p1.vx,p1.vy,p1.vz);
                            target_acc = (1-alpha)*Eigen::Vector3d(p0.ax,p0.ay,p0.az) +
                                        alpha*Eigen::Vector3d(p1.ax,p1.ay,p1.az);
                            // yaw使用最短角度插值，避免跨±π跳变
                            double dyaw = normalizeAngle(p1.yaw - p0.yaw);
                            target_yaw = normalizeAngle(p0.yaw + alpha * dyaw);
                            target_yaw_rate = (1-alpha)*p0.yaw_rate + alpha*p1.yaw_rate;
                        } else {
                            // 轨迹结束，悬停在终点
                            const auto& last = local_trajectory.back();
                            target_pos = Eigen::Vector3d(last.x, last.y, last.z);
                            target_vel.setZero();
                            target_acc.setZero();
                            target_yaw = last.yaw;
                            target_yaw_rate = 0.0;
                        }
                    } else {
                        // 无轨迹，悬停在当前位置
                        target_pos = current_pos;
                        target_vel.setZero();
                        target_acc.setZero();
                        target_yaw = current_yaw_enu;
                        target_yaw_rate = 0.0;

                        // 【对齐sloth-core】无轨迹时重置跟踪目标为哨兵值
                        if (evolution_system_ && evolution_initialized_) {
                            evolution_system_->updateTrackingTarget(
                                Eigen::Vector3d(99999.0, 99999.0, 99999.0));
                        }
                    }

                    // === 可进化状态机设定点覆盖 (Evolution Setpoint Override) ===
                    if (evolution_system_ && evolution_enabled_ &&
                        evolution_system_->isEvolutionActive()) {
                        auto evo_sp = evolution_system_->getEvolutionSetpoint();
                        target_pos = evo_sp.head<3>();

                        // 使用B-spline原生速度/加速度（替代P控制，保留轨迹平滑性）
                        Eigen::Vector3d evo_vel = evolution_system_->getEvolutionVel();
                        Eigen::Vector3d evo_acc = evolution_system_->getEvolutionAcc();
                        double max_evo_vel = evolution_system_->getWeights().evolution_max_vel;

                        if (evo_vel.norm() > 1e-3) {
                            // B-spline原生速度有效，直接使用（带限幅）
                            target_vel = evo_vel;
                            if (target_vel.norm() > max_evo_vel) {
                                target_vel = target_vel.normalized() * max_evo_vel;
                            }
                            target_acc = evo_acc;
                        } else {
                            // B-spline速度接近零（悬停/等待），回退到P控制
                            Eigen::Vector3d pos_err = target_pos - current_pos;
                            double kp_evo = evolution_system_->getWeights().evolution_kp;
                            target_vel = kp_evo * pos_err;
                            if (target_vel.norm() > max_evo_vel) {
                                target_vel = target_vel.normalized() * max_evo_vel;
                            }
                            target_acc.setZero();
                        }

                        Eigen::Vector3d pos_err = target_pos - current_pos;
                        if (pos_err.head<2>().norm() > 0.5) {
                            target_yaw = std::atan2(pos_err.y(), pos_err.x());
                        }
                        target_yaw_rate = 0.0;

                        static int evo_ctrl_log_cnt = 0;
                        if (++evo_ctrl_log_cnt % 100 == 0) {
                            LOG_SPACE::GetLoggerIns("CONTROL_LOOP")->LogInfo()
                                << "🧬 [EVO OVERRIDE] sp=["
                                << target_pos.x() << "," << target_pos.y() << "," << target_pos.z()
                                << "], vel_cmd=" << target_vel.norm() << "m/s"
                                << ", acc_cmd=" << target_acc.norm() << "m/s²";
                        }
                    }

                    // === 【关键修复】同步更新进化系统的跟踪目标点，用于 RMSE 计算 ===
                    // 对齐 sloth-core state_obj_planner.cpp 中 metrics->current_target_pos 的更新逻辑：
                    // 每帧将当前控制目标点同步给 EvolutionSystem，确保 recordMetrics() 中的
                    // 跟踪误差 E_RMS 计算正确（而非始终用哨兵值 99999 导致不参与统计）
                    if (evolution_system_ && evolution_initialized_) {
                        evolution_system_->updateTrackingTarget(target_pos);
                    }

                    // 检查是否到达目标
                    {
                        std::lock_guard<std::mutex> lock(data_mutex_);
                        if (!global_waypoints_.empty()) {
                            auto& goal = global_waypoints_.back();
                            goal_pos = Eigen::Vector3d(goal.x, goal.y, goal.z);
                        }
                    }

                    double dist_to_goal = (current_pos - goal_pos).norm();
                    double xy_err = (current_pos.head<2>() - goal_pos.head<2>()).norm();
                    double z_err  = std::abs(current_pos.z() - goal_pos.z());

                    if (xy_err < 2.0 && z_err < 0.6) {
                        static int goal_reached_count = 0;
                        if (goal_reached_count == 0) {
                            LOG_SPACE::GetLoggerIns("CONTROL_LOOP")->LogInfo()
                                << "🏁 [PLANNING] Goal reached (xy=" << xy_err << "m, z=" << z_err << "m). Hovering...";
                            goal_reached_count = 1;
                        }

                        // 到达目标后，保持悬停
                        target_pos = current_pos;
                        target_vel.setZero();
                        target_acc.setZero();
                        target_yaw_rate = 0.0;
                    }

                } else {
                    // ===== STANDBY 状态：不进行路径规划 =====

                    command_id = CMD_PRE_CONTROL;
                    target_pos = current_pos;      // 悬停在当前位置

                    // ✅【新增】强制清零，防止计算残留导致漂移
                    target_vel.setZero();          // 零速度
                    target_acc.setZero();          // 零加速度
                    target_yaw = current_yaw_enu;  // 保持当前航向(ENU)
                    target_yaw_rate = 0.0;

                    // ✅【修正 2】STANDBY 模式下更新为 IDLE
                    current_state = FlightState::IDLE;

                    // 更新共享上下文状态为 IDLE
                    {
                        std::lock_guard<std::mutex> lock(shared_context_->mtx);
                        shared_context_->flight_state = FlightState::IDLE;
                    }

                    // 添加频率控制：每2秒打印一次
                    static int standby_log_cnt = 0;
                    if (standby_log_cnt++ % 200 == 0) {
                        LOG_SPACE::GetLoggerIns("CONTROL_LOOP")->LogInfo()
                            << "⏸️ [STANDBY] Waiting for CMD 24 (Enable Avoidance)...";
                    }
                }

                Eigen::Vector3d command_vel_enu = target_vel;

                // 100Hz 速度指令补偿：在轨迹速度前馈基础上叠加位置误差反馈
                // 仅在常规轨迹跟踪时启用，不干扰进化模式下已有的设定点逻辑。
                if (current_state == FlightState::EXECUTING && !local_trajectory.empty()) {
                    const bool evolution_active =
                        (evolution_system_ && evolution_enabled_ &&
                         evolution_system_->isEvolutionActive());
                    if (!evolution_active) {
                        Eigen::Vector3d pos_err = target_pos - current_pos;
                        command_vel_enu.x() += kTrackPositionFeedbackKpXy * pos_err.x();
                        command_vel_enu.y() += kTrackPositionFeedbackKpXy * pos_err.y();
                        command_vel_enu.z() += kTrackPositionFeedbackKpZ * pos_err.z();

                        const double command_speed = command_vel_enu.norm();
                        if (max_vel_ > 1e-6 && command_speed > max_vel_) {
                            command_vel_enu =
                                command_vel_enu / command_speed * max_vel_;
                        }

                        static int track_feedback_log_cnt = 0;
                        if (++track_feedback_log_cnt %
                            kTrackPositionFeedbackLogIntervalCycles == 0) {
                            LOG_SPACE::GetLoggerIns("CONTROL_LOOP")->LogInfo()
                                << "[VEL_FB] kp_xy=" << kTrackPositionFeedbackKpXy
                                << " kp_z=" << kTrackPositionFeedbackKpZ
                                << " pos_err=[" << pos_err.x() << ","
                                << pos_err.y() << "," << pos_err.z() << "]m"
                                << " traj_vel=[" << target_vel.x() << ","
                                << target_vel.y() << "," << target_vel.z() << "]m/s"
                                << " cmd_vel=[" << command_vel_enu.x() << ","
                                << command_vel_enu.y() << "," << command_vel_enu.z()
                                << "]m/s";
                        }
                    }
                }

                // 6. 转换ENU控制指令到AutoFlightCmd (NED Frame 全局坐标系)
                AutoFlightCmd autoflight_cmd;

                if (current_state == FlightState::EXECUTING && !local_trajectory.empty()) {
                    // === 屏蔽旧的 ENU → Body Frame 转换 ===
                    /*
                    // a. 速度转换: ENU → Body (使用ENU yaw做旋转)
                    Eigen::Matrix3d R_N_to_B = get_R_N_to_B(current_roll, current_pitch, current_yaw_enu);
                    Eigen::Vector3d target_vel_body = R_N_to_B * target_vel;

                    autoflight_cmd.x_speed = target_vel_body.x();   // 前向速度 (m/s) - Body Frame
                    autoflight_cmd.y_speed = -target_vel_body.y();  // 右向速度 (m/s) - FLU→FRU: 取反
                    autoflight_cmd.z_speed = target_vel.z();        // 垂直升降速度 (m/s) - ENU Z轴,防俯仰耦合
                    */

                    // === 新增：ENU → NED 全局坐标系转换 ===
                    // ENU: X=东, Y=北, Z=上  -->  NED: X=北, Y=东, Z=下
                    autoflight_cmd.x_speed = command_vel_enu.y();   // NED 北向速度 (m/s) = ENU的 Y
                    autoflight_cmd.y_speed = command_vel_enu.x();   // NED 东向速度 (m/s) = ENU的 X (方向相同，无需取反)
                    autoflight_cmd.z_speed = -command_vel_enu.z();  // NED 地向速度 (m/s) = ENU的 -Z (向下为正：起飞是负，降落是正)

                    // b. 航向角误差：两者均为ENU yaw，差值与原NED差值数学等价
                    // yaw_err = current_yaw_enu - target_yaw，等价于原 (target_NED - current_NED)
                    // 正值→顺时针误差→飞控右偏航为正，符号约定与飞控一致
                    double yaw_err = normalizeAngle(current_yaw_enu - target_yaw);
                    autoflight_cmd.yaw_error = 0.0;  // 飞控不用yaw_error，清0避免干扰

                    // c. 偏航角速度：前馈 + 闭环P控
                    // 轨迹yaw_rate是ENU逆时针为正，NED(飞控)顺时针为正。由于公式中的-target_yaw_rate及误差计算特性，
                    // 结果自动符合NED(CW+)约定，无需额外取反
                    const double kYawKp = 1.2;
                    const double kMaxYawRate = 0.8;  // rad/s
                    double yaw_rate_cmd = -target_yaw_rate + kYawKp * yaw_err;
                    yaw_rate_cmd = std::max(-kMaxYawRate, std::min(kMaxYawRate, yaw_rate_cmd));
                    autoflight_cmd.yaw_rate = yaw_rate_cmd;

                    // 🆕 新逻辑: 使用持久化的current_fly_status_变量
                    autoflight_cmd.fly_status = current_fly_status_.load();  // 避障模式(1)或正常模式(0)

                    // 🆕 动态设置fail_flag：EXECUTING状态下规划失败时置1
                    autoflight_cmd.fail_flag = (last_plan_success_.load() == false) ? 1 : 0;

                    // e. 指令ID (已在FSM中设置)
                    autoflight_cmd.command_id = command_id;

                    // f. 时间戳
                    autoflight_cmd.timestamp = std::chrono::duration_cast<std::chrono::duration<double>>(
                        std::chrono::steady_clock::now().time_since_epoch()).count();

                    // === 写入 SharedContext ===
                    {
                        std::lock_guard<std::mutex> lock(shared_context_->mtx);
                        shared_context_->final_cmd = autoflight_cmd;
                        shared_context_->has_new_cmd = true;
                    }
                } else {
                    // 非EXECUTING状态或无轨迹，发送零速度指令
                    autoflight_cmd.x_speed = 0.0;
                    autoflight_cmd.y_speed = 0.0;
                    autoflight_cmd.z_speed = 0.0;
                    autoflight_cmd.yaw_error = 0.0;
                    autoflight_cmd.yaw_rate = 0.0;

                    // 🆕 新逻辑: 使用持久化的current_fly_status_变量
                    autoflight_cmd.fly_status = current_fly_status_.load();  // 保持当前状态

                    // 🆕 动态设置fail_flag：在EXECUTING状态下，即使无轨迹也根据规划失败状态设置
                    // - 如果是EXECUTING状态且规划连续失败，应该报错(fail_flag=1)
                    // - 如果是IDLE/PREPARING等正常状态，不发错误(fail_flag=0)
                    if (current_state == FlightState::EXECUTING && last_plan_success_.load() == false) {
                        autoflight_cmd.fail_flag = 1;
                    } else {
                        autoflight_cmd.fail_flag = 0;
                    }
                    autoflight_cmd.command_id = command_id;
                    autoflight_cmd.timestamp = std::chrono::duration_cast<std::chrono::duration<double>>(
                        std::chrono::steady_clock::now().time_since_epoch()).count();

                    // === 写入 SharedContext ===
                    {
                        std::lock_guard<std::mutex> lock(shared_context_->mtx);
                        shared_context_->final_cmd = autoflight_cmd;
                        shared_context_->has_new_cmd = true;
                    }
                }

                // 7. 发送控制指令（保持原有ENU控制方式）
                // Fix #4: 注释掉双重发送（已通过SharedContext→DDS发送，避免重复）
                // if (io_adapter_) {
                //     io_adapter_->SendCommand(target_pos, target_vel, target_acc,
                //                            target_yaw, command_id);
                // }

                // 8. 记录飞控数据到日志
                logFlightControlData(current_state, target_pos, target_vel, command_vel_enu, target_acc,
                                    target_yaw, command_id, autoflight_cmd, ins_data);

                // 等待下一个周期 (100Hz)
                next_time += control_interval;
                std::this_thread::sleep_until(next_time);
            }

            LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo() << "🎮 ControlLoop thread stopped";
        });

        // 启动异步日志线程
        logging_running_ = true;
        logging_thread_ = std::thread([this]() {
            LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo() << "📝 Logging thread started";
            loggingThreadFunc();
        });

        threads_running_ = true;

        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
            << "✅ EgoPlanner 9.2 threads started: PlanningLoop(2Hz) + ControlLoop(100Hz)";

        return true;

    } catch (const std::exception& e) {
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogError()
            << "Failed to start threads: " << e.what();
        return false;
    }
}

void EgoPlannerManager::stopThreads() {
    if (!threads_running_.load()) {
        return;
    }

    LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo() << "🛑 Stopping EgoPlanner threads...";

    // === 保存进化系统数据 ===
    if (evolution_system_) {
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo() << "🧬 Saving evolution metrics to CSV...";
        evolution_system_->saveMetrics();
        evolution_system_->saveStatePoolYaml();
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo() << "🧬 Evolution data saved.";
    }

    // 停止线程运行标志
    threads_running_ = false;
    if (shared_context_) {
        shared_context_->program_running = false;
    }

    // 停止异步日志线程
    logging_running_ = false;
    log_queue_cv_.notify_all();
    if (logging_thread_.joinable()) {
        logging_thread_.join();
    }

    // 等待线程结束
    if (planning_thread_.joinable()) {
        planning_thread_.join();
    }
    if (control_thread_.joinable()) {
        control_thread_.join();
    }

    LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo() << "✅ All threads stopped successfully";
}

std::shared_ptr<SharedContext> EgoPlannerManager::getSharedContext() {
    return shared_context_;
}

void EgoPlannerManager::setEvolutionEnabled(bool enabled) {
    evolution_enabled_ = enabled;
    LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
        << "🧬 Evolution system " << (enabled ? "ENABLED" : "DISABLED");
}

bool EgoPlannerManager::hasNewResult() const {
    return result_available_.load() && !result_processed_.load();
}

void EgoPlannerManager::markResultAsProcessed() {
    result_processed_ = true;
}

void EgoPlannerManager::getLocalPlanTrajResults(std::vector<ego_planner::PathPoint>& traj) {
    // 添加互斥锁保护，防止与 asyncPlan 发生数据竞争
    std::lock_guard<std::mutex> lock(data_mutex_);

    // 只要 planner 为空或获取失败，强制清空，防止调用端误用旧 vector 内容（脏数据）
    if (planner_ && planner_->getCurrentTrajectory(traj)) {
        return;
    }
    traj.clear();
}

void EgoPlannerManager::exportDataForVisualization(
    const std::vector<ego_planner::PathPoint>& traj,
    const std::vector<ego_planner::Object3d>& obstacles,
    const std::string& export_dir)
{
    // 使用毫秒级时间戳（与原始EgoPlanner保持一致）
    auto now = std::chrono::system_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::milliseconds>(
        now.time_since_epoch()).count();

    std::string timestamp_str = std::to_string(timestamp);
    std::string actual_export_dir = export_dir + "/replan_" + timestamp_str + "/";

    // 创建导出目录（如果不存在）
    std::string cmd = "mkdir -p " + actual_export_dir;
    int ret = system(cmd.c_str());
    if (ret != 0) {
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogWarn()
            << "Failed to create export directory: " << actual_export_dir
            << ", will use /tmp/ instead";
    // 保存路径在导出完成日志中体现，不再每次stdout输出避免刷屏
        system("mkdir -p /tmp/");
    }

    std::cout << "💾 Saving planning data to: " << actual_export_dir << std::endl;

    // 1. 导出全局轨迹（只在第一次导出）- 与原始EgoPlanner保持一致
    static bool global_exported = false;
    if (!global_exported && !global_waypoints_.empty()) {
        std::string global_file = export_dir + "/global_trajectory.txt";
        std::ofstream global_stream(global_file);
        if (global_stream.is_open()) {
            for (const auto& point : global_waypoints_) {
                global_stream << point.x << " " << point.y << " " << point.z << std::endl;
            }
            global_stream.close();
            global_exported = true;
            std::cout << "✅ Global trajectory saved" << std::endl;
        }
    }

    // 2. 导出本次局部轨迹（包含完整运动信息）- 添加时间戳注释
    std::string local_file = actual_export_dir + "local_trajectory.txt";
    std::ofstream local_stream(local_file);
    if (!local_stream.is_open()) {
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogError()
            << "Failed to open trajectory file: " << local_file;
        return;
    }

    // 添加时间戳信息作为文件头（与原始EgoPlanner保持一致）
    local_stream << "# Replanning timestamp: " << timestamp << std::endl;
    local_stream << "# Format: x y z vx vy vz speed yaw pitch ax ay az" << std::endl;

    for (const auto& point : traj) {
        local_stream << point.x << " " << point.y << " " << point.z << " "
                    << point.vx << " " << point.vy << " " << point.vz << " "
                    << point.speed << " "
                    << point.yaw << " " << point.pitch << " "
                    << point.ax << " " << point.ay << " " << point.az << std::endl;
    }
    local_stream.close();

    // 3. 导出本次障碍物信息
    std::string obstacle_file = actual_export_dir + "obstacles.txt";
    std::ofstream obstacle_stream(obstacle_file);
    if (!obstacle_stream.is_open()) {
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogError()
            << "Failed to open obstacle file: " << obstacle_file;
        return;
    }

    // 添加局部地图边界信息（使用头文件中定义的成员变量）
    if (!traj.empty()) {
        const auto& current_pos = traj.front();
        obstacle_stream << "##LOCAL_MAP_BOUNDARY## "
                       << current_pos.x << " " << current_pos.y << " " << current_pos.z << " "
                       << map_x_size_ << " " << map_y_size_ << " " << map_z_size_ << std::endl;
    }

    // 添加当前地图边界信息
    obstacle_stream << "##LOCAL_MAP_BOUNDARY## "
                   << map_origin_.x() << " " << map_origin_.y() << " " << map_origin_.z() << " "
                   << map_x_size_ << " " << map_y_size_ << " " << map_z_size_ << std::endl;

    for (const auto& obj : obstacles) {
        obstacle_stream << obj.rect3d.center.x << " "
                       << obj.rect3d.center.y << " "
                       << obj.rect3d.center.z << " "
                       << obj.rect3d.size.x << " "
                       << obj.rect3d.size.y << " "
                       << obj.rect3d.size.z << std::endl;
    }
    obstacle_stream.close();

    // 4. 导出规划状态信息（新增，与原始EgoPlanner保持一致）
    std::string status_file = actual_export_dir + "planning_status.txt";
    std::ofstream status_stream(status_file);

    if (!traj.empty()) {
        const auto& start = traj.front();
        const auto& end = traj.back();

        status_stream << "Replanning Timestamp: " << timestamp << std::endl;
        status_stream << "Local Trajectory Info:" << std::endl;
        status_stream << "Start: " << start.x << " " << start.y << " " << start.z << std::endl;
        status_stream << "End: " << end.x << " " << end.y << " " << end.z << std::endl;
        status_stream << "Length: " << traj.size() << " points" << std::endl;

        double distance = sqrt(pow(end.x - start.x, 2) + pow(end.y - start.y, 2) + pow(end.z - start.z, 2));
        status_stream << "Distance: " << distance << "m" << std::endl;

        if (traj.size() > 1) {
            double total_time = traj.size() * 0.1;
            status_stream << "Estimated duration: " << total_time << "s" << std::endl;
        }

        // 添加运动学信息
        if (traj.size() >= 7) {
            double max_speed = 0.0;
            double max_acc = 0.0;
            for (const auto& point : traj) {
                if (point.speed > max_speed) max_speed = point.speed;
                double acc = sqrt(point.ax * point.ax + point.ay * point.ay + point.az * point.az);
                if (acc > max_acc) max_acc = acc;
            }
            status_stream << "Max Speed: " << max_speed << " m/s" << std::endl;
            status_stream << "Max Acceleration: " << max_acc << " m/s²" << std::endl;
        }
    }

    status_stream.close();

    // 每100次导出打印一次，避免刷屏
    static uint32_t export_log_cnt = 0;
    if (++export_log_cnt % 100 == 1) {
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
            << "[Export] " << actual_export_dir
            << "  traj=" << traj.size() << "pts  obstacles=" << obstacles.size()
            << "  (cnt=" << export_log_cnt << ")";
    }
}

bool EgoPlannerManager::isGoalReached() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return planner_ ? planner_->isGoalReached() : false;
}

ego_planner::PlanningStatus EgoPlannerManager::getPlanningStatus() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return planner_ ? planner_->getPlanningStatus() : ego_planner::PlanningStatus::IDLE;
}

ego_planner::Object3d EgoPlannerManager::convertObstacle(const adsfi::Object3d& scfi_obstacle) {
    ego_planner::Object3d ego_obstacle;

    // 复制基本属性
    ego_obstacle.existProb = static_cast<float>(scfi_obstacle.existProb);
    ego_obstacle.id = scfi_obstacle.id;
    ego_obstacle.cls = scfi_obstacle.cls;
    ego_obstacle.clsDescription = scfi_obstacle.clsDescription.c_str();
    ego_obstacle.clsConfidence = static_cast<float>(scfi_obstacle.clsConfidence);

    // 复制速度信息
    ego_obstacle.velocity.x = scfi_obstacle.velocity.x;
    ego_obstacle.velocity.y = scfi_obstacle.velocity.y;
    ego_obstacle.velocity.z = scfi_obstacle.velocity.z;

    ego_obstacle.absVelocity.x = scfi_obstacle.absVelocity.x;
    ego_obstacle.absVelocity.y = scfi_obstacle.absVelocity.y;
    ego_obstacle.absVelocity.z = scfi_obstacle.absVelocity.z;

    // 复制加速度
    ego_obstacle.acceleration.x = scfi_obstacle.acceleration.x;
    ego_obstacle.acceleration.y = scfi_obstacle.acceleration.y;
    ego_obstacle.acceleration.z = scfi_obstacle.acceleration.z;

    // 复制3D边界框信息（关键！）
    ego_obstacle.rect3d.center.x = scfi_obstacle.rect3d.center.x;
    ego_obstacle.rect3d.center.y = scfi_obstacle.rect3d.center.y;
    ego_obstacle.rect3d.center.z = scfi_obstacle.rect3d.center.z;

    ego_obstacle.rect3d.size.x = scfi_obstacle.rect3d.size.x;
    ego_obstacle.rect3d.size.y = scfi_obstacle.rect3d.size.y;
    ego_obstacle.rect3d.size.z = scfi_obstacle.rect3d.size.z;

    // 复制朝向信息
    ego_obstacle.rect3d.orientation.x = scfi_obstacle.rect3d.orientation.x;
    ego_obstacle.rect3d.orientation.y = scfi_obstacle.rect3d.orientation.y;
    ego_obstacle.rect3d.orientation.z = scfi_obstacle.rect3d.orientation.z;

    // 复制角点信息
    for (const auto& corner : scfi_obstacle.rect3d.corners) {
        ego_planner::Point point;
        point.x = corner.x;
        point.y = corner.y;
        point.z = corner.z;
        ego_obstacle.rect3d.corners.push_back(point);
    }

    return ego_obstacle;
}

adsfi::PlanningResultForControl EgoPlannerManager::convertToPlanningResult(
    const std::vector<ego_planner::PathPoint>& traj,
    bool plan_success) {
    adsfi::PlanningResultForControl result{};

    if (traj.empty()) {
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogWarn() << "Empty trajectory, return zero result";
        return result;
    }

    // === 第1步：获取当前无人机姿态 ===
    double current_roll = 0.0;   // 当前横滚角
    double current_pitch = 0.0;  // 当前俯仰角
    double current_yaw = 0.0;    // 当前偏航角

    // ✅ 使用真实惯导姿态数据（如果可用）
    if (inertial_parser_ && inertial_parser_->IsDataValid()) {
        const IntegratedInertialData_t& inertial_data = inertial_parser_->GetCurrentData();

        // 检查姿态数据有效性
        if ((inertial_data.data_valid & kDataValidAttitude) != 0) {
            current_roll = inertial_data.roll;
            current_pitch = inertial_data.pitch;
            // ParseAttitude已在底层完成NED→ENU转换，直接使用ENU yaw
            current_yaw = inertial_data.yaw;

            // 每100次打印一次姿态，避免刷屏
            static uint32_t ins_att_log_cnt = 0;
            if (++ins_att_log_cnt % 100 == 1) {
                LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
                    << "[INS] attitude: roll=" << current_roll
                    << "° pitch=" << current_pitch << "° yaw_enu=" << current_yaw
                    << "° (ENU, rad)"
                    << "  (cnt=" << ins_att_log_cnt << ")";
            }
        } else {
            LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogWarn()
                << "⚠️ INS data valid but attitude flag not set, using default (0,0,0)";
        }
    } else {
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogWarn()
            << "⚠️ No valid INS data available, using default attitude (0,0,0)";
    }

    // === 第2步：从轨迹第一个点获取ENU速度和目标航向 ===
    const auto& first_point = traj.front();
    Eigen::Vector3d target_vel_enu(first_point.vx, first_point.vy, first_point.vz);
    double target_yaw_abs = first_point.yaw;

    // === 第3步：ENU → NED 转换 ===

    // === 屏蔽旧的 ENU → Body Frame 转换 ===
    /*
    // a. 速度指令：ENU → Body Frame 转换 (使用已转换的ENU yaw)
    Eigen::Matrix3d R_N_to_B = get_R_N_to_B(current_roll, current_pitch, current_yaw);
    Eigen::Vector3d target_vel_body = R_N_to_B * target_vel_enu;
    */

    // === 新增：ENU → NED 转换 ===
    Eigen::Vector3d target_vel_ned;
    target_vel_ned.x() = target_vel_enu.y();  // NED 北向 = ENU 北向(Y)
    target_vel_ned.y() = target_vel_enu.x();  // NED 东向 = ENU 东向(X)
    target_vel_ned.z() = -target_vel_enu.z(); // NED 地向 = ENU 上向(-Z)

    // b. 航向角误差：统一改为 "当前减目标" 以适配 NED 顺时针为正的飞控逻辑
    double target_yaw_error = normalizeAngle(current_yaw - target_yaw_abs);

    // === 第4步：将NED控制数据映射到PlanningResultForControl ===

    // coordinate 字段在当前链路中复用为 LidarValid：0=无效, 1=有效
    result.coordinate = getLidarValidFlag();

    // === 屏蔽旧的 Body 映射 ===
    /*
    // 将Body速度映射到位置字段（重用现有字段传输Body速度）
    result.xposition = static_cast<::Int32>(target_vel_body.x() * 1000.0);   // vx_body (mm/s)
    result.yposition = static_cast<::Int32>(-target_vel_body.y() * 1000.0);  // vy_body (mm/s) - FLU→FRU: 取反
    result.zposition = static_cast<::Int32>(target_vel_enu.z() * 1000.0);    // vz (mm/s) - ENU Z, 防俯仰耦合掉高

    // 将Body速度也映射到速度字段（保持一致）
    result.xspeed = static_cast<::Int32>(target_vel_body.x() * 1000.0);       // vx_body (mm/s)
    result.yspeed = static_cast<::Int32>(-target_vel_body.y() * 1000.0);      // vy_body (mm/s) - FLU→FRU: 取反
    result.zspeed = static_cast<::Int32>(target_vel_enu.z() * 1000.0);        // vz (mm/s) - ENU Z, 防俯仰耦合掉高
    */

    // === 新增：将NED速度映射到位置和速度字段 ===
    result.xposition = static_cast<::Int32>(target_vel_ned.x() * 1000.0);   // 北向 vn (mm/s)
    result.yposition = static_cast<::Int32>(target_vel_ned.y() * 1000.0);   // 东向 ve (mm/s)
    result.zposition = static_cast<::Int32>(target_vel_ned.z() * 1000.0);   // 地向 vd (mm/s)

    result.xspeed = static_cast<::Int32>(target_vel_ned.x() * 1000.0);       // 北向 vn (mm/s)
    result.yspeed = static_cast<::Int32>(target_vel_ned.y() * 1000.0);       // 东向 ve (mm/s)
    result.zspeed = static_cast<::Int32>(-target_vel_ned.z() * 1000.0);      // 飞控要求上向为正，因此对 NED 的 vd 取反

    // 航向角误差映射到heading字段
    result.heading = static_cast<::Int32>(target_yaw_error * 1000.0);        // yaw_error (mrad)

    // 设置其他必要字段
    result.pitch = static_cast<::Int32>(current_pitch * 1000.0);             // 当前俯仰角
    result.YawRate = 0;                                                      // 偏航率（暂时设为0）
    result.XDis = 0;                                                         // 位置偏差
    result.YDis = 0;
    result.ZDis = 0;

    // === 状态信息（符合您的定义） ===
    // 规划状态：0=成功, 1=失败
    result.DevStatus = plan_success ? 0 : 1;                                  // 设置规划状态

    // 飞行状态：只由持久化 FlyStatus 决定
    result.FlightStatus = getCurrentFlyStatus();
// 每100次打印一次NED控制转换结果，避免刷屏
    static uint32_t ned_ctrl_log_cnt = 0;
    if (++ned_ctrl_log_cnt % 100 == 1) {
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
            << "[NEDCtrl] vel=[" << target_vel_ned.x() << "," << target_vel_ned.y() << "," << target_vel_ned.z() << "]m/s (NED: 北,东,地)"
            << " yaw_err=" << target_yaw_error * 180.0 / M_PI << "deg"
            << "  (cnt=" << ned_ctrl_log_cnt << ")";
    } // 障碍物信息

    LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
        << "🚀 Converted trajectory to NED Control: "
        << "vel_ned=[" << target_vel_ned.x() << ", " << target_vel_ned.y() << ", " << target_vel_ned.z() << "]m/s (北,东,地)"
        << ", yaw_err=" << target_yaw_error << "rad (" << target_yaw_error * 180.0 / M_PI << "deg)";

    return result;
}

adsfi::PlanningResultForControl EgoPlannerManager::convertAutoFlightCmdToPlanningResult(
    const AutoFlightCmd& flight_cmd) {
    adsfi::PlanningResultForControl result{};
    const auto dds_speed_info = BuildDdsBodySpeedInfo(flight_cmd, inertial_parser_);

    // === 精确映射：AutoFlightCmd → PlanningResultForControl ===
    // 参考修改指令.txt中的详细转换说明

    // 1. 速度数据映射 (m/s → mm/s，SCFI标准) - Body坐标系速度
    result.xspeed = static_cast<::Int32>(dds_speed_info.xspeed_mmps);    // 纵向速度
    result.yspeed = static_cast<::Int32>(dds_speed_info.yspeed_mmps);    // 横向速度
    result.zspeed = static_cast<::Int32>(dds_speed_info.zspeed_mmps);    // 垂向速度（上为正）

    // 2. 偏航角速度映射 (rad/s → mrad/s)
    result.YawRate = static_cast<::Int32>(flight_cmd.yaw_rate * 1000.0);

    // 航向角误差映射 (rad → mrad)
    result.heading = static_cast<::Int32>(flight_cmd.yaw_error * 1000.0);

    // 3. 位置数据（重用位置字段传输机体系速度，保持与速度字段一致）
    result.xposition = result.xspeed;    // 纵向速度 (mm/s)
    result.yposition = result.yspeed;    // 横向速度 (mm/s)
    result.zposition = result.zspeed;    // 垂向速度 (mm/s)

    // 4. 姿态信息（暂时保持为0或默认值）
    result.pitch = 0;                   // 俯仰角 (mrad，暂不使用)

    // 5. 位置偏差
    // XDis用于传递时间戳 (double秒 → Int32毫秒)
    result.XDis = static_cast<::Int32>(flight_cmd.timestamp * 1000.0);  // 时间戳 (ms)
    result.YDis = 0;  // 暂不使用
    result.ZDis = 0;  // 暂不使用

    // 6. 状态信息映射（关键状态标志）
    result.coordinate = getLidarValidFlag();  // 当前链路复用为 LidarValid: 0=无效, 1=有效

    // DevStatus: 设备状态，0=正常，1=故障
    // 根据用户要求：fail_flag=1表示规划失败，映射到DevStatus=1
    result.DevStatus = flight_cmd.fail_flag;    // 直接映射

    // FlightStatus: 飞行状态，0=正常飞行，1=避障飞行
    result.FlightStatus = flight_cmd.fly_status; // 直接映射

    // 7. 其他字段映射
    result.MrRadius = 0U;              // 最小转弯半径（暂不使用）
    result.MKAngle = flight_cmd.command_id;  // 指令ID (直接映射int32_t)
    result.ObstacleInfo = 0U;          // 障碍物信息（暂不使用）

    // 8. 时间戳字段不存在，跳过设置
    // PlanningResultForControl结构中没有timestamp字段

    // 9. 调试日志输出
    // 每300次打印一次转换结果，避免刷屏
    static uint32_t auto_cmd_log_cnt = 0;
    if (++auto_cmd_log_cnt % 300 == 1) {
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
            << "[AutoCmd->Ctrl] NED_vel=[" << dds_speed_info.vx_ned << ","
            << dds_speed_info.vy_ned << "," << dds_speed_info.vz_ned << "]m/s"
            << " yaw_ned=" << dds_speed_info.yaw_ned << "rad ("
            << dds_speed_info.yaw_ned * 180.0 / M_PI << "deg)"
            << " Body_vel=[" << dds_speed_info.longitudinal_velocity << ","
            << dds_speed_info.lateral_velocity << ","
            << dds_speed_info.upward_velocity << "]m/s"
            << " yaw_rate=" << flight_cmd.yaw_rate << "rad/s"
            << " yaw_err=" << flight_cmd.yaw_error << "rad"
            << " cmd_id=" << flight_cmd.command_id
            << " fly_status=" << static_cast<int>(flight_cmd.fly_status)
            << " lidar_valid=" << static_cast<int>(result.coordinate)
            << "  (cnt=" << auto_cmd_log_cnt << ")";
    }

    return result;
}

bool EgoPlannerManager::getStateFromTrajectory(const std::vector<ego_planner::PathPoint>& trajectory,
                                              double t_rel,
                                              Eigen::Vector3d& pos,
                                              Eigen::Vector3d& vel,
                                              Eigen::Vector3d& acc) {
    if (trajectory.empty()) {
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogWarn() << "Empty trajectory in getStateFromTrajectory";
        return false;
    }

    // 与planner_interface.cpp中的time_step保持一致
    double dt = 0.01;
    double max_time = (trajectory.size() - 1) * dt;

    // 时间边界检查
    if (t_rel < 0.0) t_rel = 0.0;
    if (t_rel > max_time) {
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogWarn()
            << "Requested time " << t_rel << "s exceeds trajectory duration " << max_time << "s";
        return false;
    }

    int idx = static_cast<int>(t_rel / dt);
    if (idx >= trajectory.size() - 1) idx = trajectory.size() - 2;

    double alpha = (t_rel - idx * dt) / dt;

    const auto& p0 = trajectory[idx];
    const auto& p1 = trajectory[idx + 1];

    // 线性插值位置、速度、加速度 (实现C0/C1连续的关键)
    pos = Eigen::Vector3d(p0.x, p0.y, p0.z) * (1 - alpha) + Eigen::Vector3d(p1.x, p1.y, p1.z) * alpha;
    vel = Eigen::Vector3d(p0.vx, p0.vy, p0.vz) * (1 - alpha) + Eigen::Vector3d(p1.vx, p1.vy, p1.vz) * alpha;
    acc = Eigen::Vector3d(p0.ax, p0.ay, p0.az) * (1 - alpha) + Eigen::Vector3d(p1.ax, p1.ay, p1.az) * alpha;

    LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogDebug()
        << "Trajectory sampling: t_rel=" << t_rel << "s, idx=" << idx
        << ", alpha=" << alpha << ", pos=[" << pos.x() << "," << pos.y() << "," << pos.z() << "]";

    return true;
}

// ============================================================================
// 滚动地图实现 (EgoPlanner-9.2)
// ============================================================================

bool EgoPlannerManager::needMapUpdate(const Eigen::Vector3d& robot_position) {
    if (!map_initialized_) {
        return true;  // 首次初始化
    }

    // 计算无人机到地图中心的距离
    Eigen::Vector3d map_center = map_origin_ +
        Eigen::Vector3d(map_x_size_ / 2, map_y_size_ / 2, map_z_size_ / 2);
    double distance_to_center = (robot_position - map_center).norm();

    // 如果距离超过地图半径的阈值（40%），需要更新地图
    bool need_update = distance_to_center > (map_x_size_ * map_roll_threshold_);

    if (need_update) {
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
            << "🗺️ Map update needed: distance to center=" << distance_to_center
            << "m, threshold=" << (map_x_size_ * map_roll_threshold_) << "m";
    }

    return need_update;
}

void EgoPlannerManager::updateMapPosition(const Eigen::Vector3d& robot_position) {
    // === 3D浮动滚动地图核心逻辑 ===
    // 计算新的地图原点，使无人机位于地图盒子的几何中心
    Eigen::Vector3d new_origin = robot_position -
        Eigen::Vector3d(map_x_size_ / 2, map_y_size_ / 2, map_z_size_ / 2);

    // 确保地图不超出全局范围（支持负坐标区域: -2000m 到 2000m）
    new_origin.x() = std::max(map_global_min_, std::min(map_global_max_ - map_x_size_, new_origin.x()));
    new_origin.y() = std::max(map_global_min_, std::min(map_global_max_ - map_y_size_, new_origin.y()));

    // 地面保护：设置Z轴下限保护，防止地图钻入地下太深
    // 但允许随飞机上升到无限高度（支持高空飞行任务）
    new_origin.z() = std::max(-2.0, new_origin.z());

    // 只有移动距离超过阈值才更新（避免频繁重初始化）
    double move_distance = (new_origin - map_origin_).norm();
    if (move_distance > map_min_move_distance_) {
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
            << "🔄 Rolling 3D floating map to new position";
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
            << "   Old map: X[" << map_origin_.x() << " to " << (map_origin_.x() + map_x_size_)
            << "] Y[" << map_origin_.y() << " to " << (map_origin_.y() + map_y_size_)
            << "] Z[" << map_origin_.z() << " to " << (map_origin_.z() + map_z_size_) << "]";

        map_origin_ = new_origin;

        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
            << "   New map: X[" << map_origin_.x() << " to " << (map_origin_.x() + map_x_size_)
            << "] Y[" << map_origin_.y() << " to " << (map_origin_.y() + map_y_size_)
            << "] Z[" << map_origin_.z() << " to " << (map_origin_.z() + map_z_size_) << "]";
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
            << "   Robot at: (" << robot_position.x() << ", " << robot_position.y() << ", " << robot_position.z() << ")";

        // 重新初始化地图到新位置
        reinitializeLocalMap();

        // 更新可见障碍物
        updateObstaclesInView(robot_position);

        map_initialized_ = true;
    }
}

void EgoPlannerManager::reinitializeLocalMap() {
    if (!planner_) {
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogError() << "Planner not initialized";
        return;
    }

    LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
        << "   Reinitializing ESDF map at origin: ("
        << map_origin_.x() << ", " << map_origin_.y() << ", " << map_origin_.z() << ")";

    planner_->initEsdfMap(
        map_x_size_,
        map_y_size_,
        map_z_size_,
        map_resolution_,
        map_origin_,
        map_inflate_
    );
}

void EgoPlannerManager::updateObstaclesInView(const Eigen::Vector3d& robot_position) {
    if (!planner_) {
        return;
    }

    // 过滤出当前地图范围内的障碍物
    std::vector<ego_planner::Object3d> local_obstacles;
    int added_count = 0;

    for (const auto& obstacle : obstacles_) {
        Eigen::Vector3d obs_center(
            obstacle.rect3d.center.x,
            obstacle.rect3d.center.y,
            obstacle.rect3d.center.z
        );

        // 检查障碍物是否在当前地图范围内
        if (isInLocalMap(obs_center)) {
            local_obstacles.push_back(obstacle);
            added_count++;
        }
    }

    LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
        << "   Added " << local_obstacles.size() << " obstacles to local map (out of "
        << obstacles_.size() << " total) at robot position ("
        << robot_position.x() << ", " << robot_position.y() << ", " << robot_position.z() << ")";

    // 更新规划器的障碍物
    planner_->updateObstacles(local_obstacles);
}

bool EgoPlannerManager::isInLocalMap(const Eigen::Vector3d& point) const {
    return point.x() >= map_origin_.x() && point.x() <= map_origin_.x() + map_x_size_ &&
           point.y() >= map_origin_.y() && point.y() <= map_origin_.y() + map_y_size_ &&
           point.z() >= map_origin_.z() && point.z() <= map_origin_.z() + map_z_size_;
}

// === 飞控数据日志功能实现 ===

void EgoPlannerManager::initFlightLog() {
    // 创建日志目录（MDC设备路径）
    std::string log_dir = "/opt/usr/uav_ws/plan_log";

    // 创建目录 (如果不存在)
    struct stat st = {0};
    if (stat(log_dir.c_str(), &st) == -1) {
        mkdir(log_dir.c_str(), 0755);
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
            << "📁 Created log directory: " << log_dir;
    }

    // 生成文件名: flight_cmd_log_YYYYMMDD_HHMMSS.csv
    auto now_time = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
    std::stringstream ss;
    ss << log_dir << "/flight_cmd_log_"
       << std::put_time(std::localtime(&now_time), "%Y%m%d_%H%M%S") << ".csv";
    flight_log_path_ = ss.str();

    // 打开文件
    flight_log_file_.open(flight_log_path_);
    if (!flight_log_file_.is_open()) {
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogError()
            << "❌ Failed to open flight log: " << flight_log_path_;
        flight_log_enabled_ = false;
        return;
    }

    // 写入CSV表头
    flight_log_file_ << "timestamp,state,target_pos_x,target_pos_y,target_pos_z,"
                     << "traj_vel_x,traj_vel_y,traj_vel_z,"
                     << "target_vel_x,target_vel_y,target_vel_z,target_acc_x,target_acc_y,target_acc_z,"
                     << "target_yaw,command_id,current_pos_x,current_pos_y,current_pos_z,"
                     << "current_yaw,dds_body_xspeed,dds_body_yspeed,dds_body_zspeed" << std::endl;

    flight_log_enabled_ = true;
    LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
        << "📝 Flight control logging enabled: " << flight_log_path_;
}

void EgoPlannerManager::closeFlightLog() {
    if (flight_log_file_.is_open()) {
        flight_log_file_.close();
        LOG_SPACE::GetLoggerIns("EGO_PLANNER")->LogInfo()
            << "📝 Flight log closed: " << flight_log_path_;
    }
}

void EgoPlannerManager::logFlightControlData(
    FlightState current_state,
    const Eigen::Vector3d& target_pos,
    const Eigen::Vector3d& traj_vel,
    const Eigen::Vector3d& target_vel,
    const Eigen::Vector3d& target_acc,
    double target_yaw,
    int command_id,
    const AutoFlightCmd& flight_cmd,
    const PlanningInertialData_t& ins_data) {

    if (!flight_log_enabled_ || !logging_running_.load()) {
        return;
    }

    // 构建日志数据
    const auto dds_speed_info = BuildDdsBodySpeedInfo(flight_cmd, inertial_parser_);
    FlightLogData data;
    data.timestamp = std::chrono::duration<double>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    data.state = current_state;
    data.target_pos = target_pos;
    data.traj_vel = traj_vel;
    data.target_vel = target_vel;
    data.target_acc = target_acc;
    data.target_yaw = target_yaw;
    data.command_id = command_id;
    data.dds_body_xspeed = dds_speed_info.xspeed_mmps;
    data.dds_body_yspeed = dds_speed_info.yspeed_mmps;
    data.dds_body_zspeed = dds_speed_info.zspeed_mmps;
    data.ins_data = ins_data;

    // 非阻塞推入队列
    {
        std::lock_guard<std::mutex> lock(log_queue_mutex_);
        // 限制队列大小，防止内存溢出
        if (log_queue_.size() > 1000) {
            log_queue_.pop();  // 丢弃最旧的日志
        }
        log_queue_.push(data);
    }
    // 通知消费者线程
    log_queue_cv_.notify_one();
}

// 异步日志线程实现
void EgoPlannerManager::loggingThreadFunc() {
    // 初始化日志文件
    initFlightLog();

    // 辅助函数：状态枚举转字符串
    auto stateToString = [](FlightState state) -> const char* {
        switch (state) {
            case FlightState::IDLE:       return "IDLE";
            case FlightState::PREPARING:  return "PREPARING";
            case FlightState::TAKEOFF:    return "TAKEOFF";
            case FlightState::EXECUTING:  return "EXECUTING";
            case FlightState::LANDING:    return "LANDING";
            case FlightState::FINISHED:   return "FINISHED";
            case FlightState::MANUAL_CTRL: return "MANUAL_CTRL";
            default: return "UNKNOWN";
        }
    };

    // 批量写入计数器
    static int flush_counter = 0;

    while (logging_running_.load()) {
        std::unique_lock<std::mutex> lock(log_queue_mutex_);

        // 等待数据或停止信号（超时机制防止死锁）
        log_queue_cv_.wait_for(lock, std::chrono::milliseconds(100), [this] {
            return !log_queue_.empty() || !logging_running_.load();
        });

        // 批量取出数据，减小锁粒度
        std::queue<FlightLogData> local_queue;
        while (!log_queue_.empty()) {
            local_queue.push(log_queue_.front());
            log_queue_.pop();
        }
        lock.unlock();  // 释放锁，开始耗时写文件

        // 写入文件
        while (!local_queue.empty()) {
            const auto& d = local_queue.front();

            if (flight_log_file_.is_open()) {
                flight_log_file_ << std::fixed << std::setprecision(6)
                                 << d.timestamp << ","
                                 << stateToString(d.state) << ","
                                 << d.target_pos.x() << "," << d.target_pos.y() << "," << d.target_pos.z() << ","
                                 << d.traj_vel.x() << "," << d.traj_vel.y() << "," << d.traj_vel.z() << ","
                                 << d.target_vel.x() << "," << d.target_vel.y() << "," << d.target_vel.z() << ","
                                 << d.target_acc.x() << "," << d.target_acc.y() << "," << d.target_acc.z() << ","
                                 << d.target_yaw << ","
                                 << d.command_id << ","
                                 << d.ins_data.position_x << "," << d.ins_data.position_y << "," << d.ins_data.position_z << ","
                                 << d.ins_data.yaw << ","
                                 << d.dds_body_xspeed << ","
                                 << d.dds_body_yspeed << ","
                                 << d.dds_body_zspeed
                                 << std::endl;

                // 每 100 条记录 flush 一次，减少 I/O 开销
                if (++flush_counter % 100 == 0) {
                    flight_log_file_.flush();
                }
            }
            local_queue.pop();
        }
    }

    // 退出前把剩余的写完并 flush
    if (flight_log_file_.is_open()) {
        flight_log_file_.flush();
    }

    closeFlightLog();
}

}  // namespace planning_base_copy
}  // namespace mdc
