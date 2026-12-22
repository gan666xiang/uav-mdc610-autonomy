/**
 * @file planning_executor.cpp
 * @brief 规划执行器实现
 * @date 2025-11-20
 * @update 2025-12-23 整合高精度惯导解析模块
 */

// ============================================================
// 🎛️ 数据源模式选择开关
// ============================================================
// true  = 使用真实CAN惯导数据
// false = 使用模拟数据
const bool USE_REAL_INS_DATA = true;
// ============================================================

#include "mdc/planning_base_copy/planning_executor.h"
#include "mdc/planning_base_copy_logger.h"
#include "mdc/planning_base_copy/integrated_inertial_parser.h"  // 新版高精度惯导解析器
#include "mdc/planning_base_copy/high_precision_coordinate_transformer.h"  // 高精度坐标转换

namespace mdc {
namespace planning_base_copy {

using LOG_SPACE = PlanningBaseCopyLogger;

PlanningExecutor::PlanningExecutor(
    std::shared_ptr<EgoPlannerManager> ego_planner,
    std::shared_ptr<adsfi::PlanningResultIntf_copyServer> planning_server,
    std::shared_ptr<adsfi::Object3dArrayIntfClient> object3d_client,
    std::shared_ptr<IntegratedInertialParser> inertial_parser)
    : ego_planner_(std::move(ego_planner)),
      planning_server_(std::move(planning_server)),
      object3d_client_(std::move(object3d_client)),
      inertial_parser_(std::move(inertial_parser)),
      running_(false),
      state_initialized_(false),
      target_set_(false) {

    // 版本标识：确认新代码被部署
    LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo() << "=== PLANNING EXECUTOR VERSION: 2025-12-23-INTEGRATED-HIGH-PRECISION-INERTIAL ===";

    // 初始化车辆状态为默认值（7.5版本配置）
    current_position_ = Eigen::Vector3d::Zero();
    current_velocity_ = Eigen::Vector3d::Zero();
    current_acceleration_ = Eigen::Vector3d::Zero();
    target_position_ = Eigen::Vector3d(20.0, 0.0, 0.0);  // 【修改2】设置一个合理的局部目标点 (例如前方 20 米)
}

PlanningExecutor::~PlanningExecutor() {
    stop();
}

bool mdc::planning_base_copy::PlanningExecutor::init() {
    if (!ego_planner_ || !planning_server_ || !object3d_client_) {
        LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogError()
            << "Missing required components for initialization";
        return false;
    }

    // 初始化EgoPlanner
    if (!ego_planner_->init()) {
        LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogError()
            << "Failed to initialize EgoPlanner manager";
        return false;
    }

    // 注册雷达数据回调（如果可用）
    if (object3d_client_) {
        object3d_client_->RegisterObject3dArrayNotifyHandler(
            [this](const adsfi::Object3dArray& data) {
                this->onRadarData(data);
            }
        );
        LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
            << "Registered radar data callback";
    } else {
        LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
            << "No radar client available - will use simulated obstacles";
    }

    // 初始化惯导数据解析器（如果提供）
    if (inertial_parser_) {
        // 注意：CAN接口已在planning_base_copy_swc中初始化
        // 这里只读取数据，不重复打开CAN接口
        LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
            << "Inertial data will be read from shared CAN interface";
        LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
            << "CAN interface is managed by planning_base_copy_swc";
    }

    // 🔄 初始化：等待地面站指令（不预设任何目标点）
    // 车辆状态由惯导数据初始化，目标点由 ID 24 指令指定
    setVehicleState(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
    LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
        << "✅ System initialized. Waiting for ground station command (ID 24)...";

    // ========== 【已注释】原测试代码：预设目标点和生成全局路径 ==========
    // 【修改1】将车辆初始化在 (0, 0, 0) - 从原点起飞
    // X=0, Y=0: 地图原点，Z=0: 地面高度
    // setVehicleState(Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Vector3d(0.0, 0.0, 0.0));
    // LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo() << "!!! SIMULATION MODE: Vehicle State Reset to (0,0,0) ORIGIN !!!";
    //
    // // 设置目标点 (200, 200, 0)
    // setTarget(Eigen::Vector3d(200.0, 200.0, 0.0));
    // LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo() << "!!! SIMULATION MODE: Target Set to (200,200,0) - Testing Obstacle Avoidance !!!";
    //
    // // 【重要】在设置完车辆状态和目标点后，重新生成全局路径
    // // 现在路径是从 (0,0,0) 到 (200,200,0)，会经过障碍物(300,300,10)附近
    // if (use_global_path_) {
    //     auto global_path = generateGlobalPath(current_position_, target_position_);
    //     ego_planner_->setGlobalWaypoints(global_path);
    //     LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
    //         << "Generated global path from (" << current_position_.x()
    //         << ", " << current_position_.y() << ", " << current_position_.z()
    //         << ") to (" << target_position_.x() << ", " << target_position_.y()
    //         << ", " << target_position_.z() << ")";
    // }
    // ========================================================

    state_initialized_ = true;  // 标记状态已初始化

    // EgoPlanner初始化完成，处理缓存的障碍物数据
    planner_initialized_ = true;
    {
        std::lock_guard<std::mutex> lock(cache_mutex_);
        if (!cached_obstacle_arrays_.empty()) {
            LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
                << "Processing " << cached_obstacle_arrays_.size() << " cached obstacle arrays";

            for (const auto& cached_data : cached_obstacle_arrays_) {
                ego_planner_->updateObstacles(cached_data.object);

                // 保存到current_obstacles_
                std::lock_guard<std::mutex> obs_lock(obstacles_mutex_);
                current_obstacles_.clear();
                for (const auto& scfi_obstacle : cached_data.object) {
                    current_obstacles_.push_back(ego_planner_->convertObstacle(scfi_obstacle));
                }
            }
            cached_obstacle_arrays_.clear();
        }
    }

    LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
        << "Planning executor initialized successfully";
    LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
        << "Vehicle state initialized: pos=[0,0,0], target=[200,200,0]";

    // 🆕 初始化多线程架构（EgoPlanner 9.2）
    if (inertial_parser_) {
        LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
            << "🚀 Initializing EgoPlanner 9.2 multi-threading architecture...";

        // 1. 创建RealIOAdapter
        io_adapter_ = std::make_shared<RealIOAdapterImpl>(inertial_parser_);
        if (!io_adapter_) {
            LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogError()
                << "❌ Failed to create RealIOAdapter";
            return false;
        }

        // 2. 初始化多线程架构
        if (!ego_planner_->initializeEgoPlannerThreads(io_adapter_)) {
            LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogError()
                << "❌ Failed to initialize EgoPlanner threads";
            return false;
        }

        // 3. 启动多线程架构
        if (!ego_planner_->startEgoPlannerThreads()) {
            LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogError()
                << "❌ Failed to start EgoPlanner threads";
            return false;
        }

        use_multi_threading_ = true;
        LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
            << "✅ Multi-threading mode enabled: PlanningLoop(2Hz) + ControlLoop(100Hz)";
    } else {
        LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogWarn()
            << "⚠️ No inertial parser provided, using single-threading mode";
        use_multi_threading_ = false;
    }

    // 🆕 初始化地面站通信
    LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
        << "📡 Initializing ground station communication...";
    gcs_manager_ = std::make_shared<GroundStationManager>(ego_planner_);

    if (gcs_manager_->initialize("192.168.16.116", 18510, "192.168.16.13", 18511)) {
        gcs_manager_->start();
        LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
            << "✅ Ground station communication initialized";
    } else {
        LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogWarn()
            << "⚠️ Failed to initialize ground station communication";
        gcs_manager_.reset();
    }

    // // 启用测试模式：发送固定测试数据
    // enable_test_mode_ = true;
    // LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
    //     << "🧪 TEST MODE ENABLED: Will send " << max_test_data_count_ << " test data packets";

    return true;
}

void mdc::planning_base_copy::PlanningExecutor::stop() {
    running_ = false;

    // 🆕 停止地面站通信
    if (gcs_manager_) {
        LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
            << "🛑 Stopping ground station communication...";
        gcs_manager_->stop();
    }

    // 🆕 停止多线程架构
    if (use_multi_threading_ && ego_planner_) {
        LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
            << "🛑 Stopping multi-threading architecture...";
        ego_planner_->stopThreads();
    }

    if (main_loop_thread_ && main_loop_thread_->joinable()) {
        main_loop_thread_->join();
    }

    if (ego_planner_) {
        ego_planner_->stop();
    }

    LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
        << "Planning executor stopped";
}

void mdc::planning_base_copy::PlanningExecutor::setVehicleState(const Eigen::Vector3d& position,
                                       const Eigen::Vector3d& velocity) {
    current_position_ = position;
    current_velocity_ = velocity;
    // 加速度保持不变（由外部更新或保持为零）
    state_initialized_ = true;
}

void mdc::planning_base_copy::PlanningExecutor::setTarget(const Eigen::Vector3d& target_position) {
    target_position_ = target_position;
    target_set_ = true;

    LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
        << "Target set to: [" << target_position_(0) << "," << target_position_(1) << "," << target_position_(2) << "]";

    // 重新生成全局路径（使用7.5的长距离路径生成）
    if (use_global_path_) {
        auto global_path = generateGlobalPath(current_position_, target_position_);
        ego_planner_->setGlobalWaypoints(global_path);
    }
}

void mdc::planning_base_copy::PlanningExecutor::startMainLoop() {
    if (running_) {
        LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogWarn()
            << "Main loop is already running";
        return;
    }

    running_ = true;
    main_loop_thread_ = std::make_unique<std::thread>(
        &PlanningExecutor::mainLoop, this);

    LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
        << "Main loop started";
}

void PlanningExecutor::onRadarData(const adsfi::Object3dArray& data) {
    // 添加回调入口日志，确认函数被调用
    LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
        << "=== PLANNING RECEIVED RADAR DATA ==="
        << " object_count=" << data.object.size();

    try {
        for (size_t i = 0; i < data.object.size(); ++i) {
            const auto& obj = data.object[i];
            LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
                << "  Obstacle[" << i << "]: id=" << obj.id
                << " pos=[" << obj.rect3d.center.x << ","
                << obj.rect3d.center.y << ","
                << obj.rect3d.center.z << "]"
                << " size=[" << obj.rect3d.size.x << ","
                << obj.rect3d.size.y << ","
                << obj.rect3d.size.z << "]"
                << " cls=" << obj.cls
                << " confidence=" << obj.clsConfidence;
        }

        // 检查EgoPlanner是否准备好
        if (!ego_planner_) {
            LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogError()
                << "EgoPlanner is null, cannot update obstacles!";
            return;
        }

        // 如果EgoPlanner还未初始化完成，缓存数据
        if (!planner_initialized_.load()) {
            LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogWarn()
                << "EgoPlanner not initialized yet, caching " << data.object.size() << " obstacles";
            std::lock_guard<std::mutex> lock(cache_mutex_);
            cached_obstacle_arrays_.push_back(data);
            return;
        }

        // 更新EgoPlanner障碍物数据
        ego_planner_->updateObstacles(data.object);

        // 🆕 多线程模式：同时更新RealIOAdapter的障碍物数据
        if (use_multi_threading_ && io_adapter_) {
            io_adapter_->UpdateObstacles(data.object);
        }

        // 保存当前障碍物用于数据导出
        {
            std::lock_guard<std::mutex> lock(obstacles_mutex_);
            current_obstacles_.clear();
            for (const auto& scfi_obstacle : data.object) {
                current_obstacles_.push_back(ego_planner_->convertObstacle(scfi_obstacle));
            }
        }

        LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
            << "Updated " << data.object.size() << " radar obstacles";

    } catch (const std::exception& e) {
        LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogError()
            << "Exception in onRadarData: " << e.what();
    } catch (...) {
        LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogError()
            << "Unknown exception in onRadarData";
    }
}

void PlanningExecutor::mainLoop() {
    LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
        << "Main loop thread started";
    LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo() << "🚀 MAIN LOOP STARTED - NEW VERSION CODE RUNNING";

    // === 检查是否有EgoPlanner 9.2多线程架构可用 ===
    bool use_multithreaded_architecture = false;
    std::shared_ptr<SharedContext> shared_context;

    LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
        << "🔍 [DEBUG 1] Checking ego_planner_ pointer...";

    if (ego_planner_) {
        LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
            << "🔍 [DEBUG 2] ego_planner_ is valid, calling getSharedContext()...";

        shared_context = ego_planner_->getSharedContext();

        LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
            << "🔍 [DEBUG 3] getSharedContext() returned, shared_context="
            << (shared_context ? "VALID" : "NULL");

        if (shared_context) {
            use_multithreaded_architecture = true;
            LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
                << "✅ EgoPlanner 9.2 multi-thread architecture detected, using SharedContext for DDS output";
        } else {
            LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
                << "ℹ️ SharedContext is null, using single-thread architecture";
        }
    } else {
        LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogError()
            << "❌ ego_planner_ is NULL!";
    }

    LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
        << "🔍 [DEBUG 4] Proceeding to state initialization check...";

    // 等待状态初始化
    while (running_ && !state_initialized_.load()) {
        LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
            << "Waiting for vehicle state initialization...";
        std::this_thread::sleep_for(std::chrono::seconds(1));
    }

    // 检查是否已经设置目标
    if (!target_set_.load()) {
        LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogWarn()
            << "No target set, using default target: ["
            << target_position_(0) << "," << target_position_(1) << "," << target_position_(2) << "]";
    }

    while (running_) {
        auto loop_start = std::chrono::high_resolution_clock::now();

        // 更新惯导数据（如果可用）
        updateInertialDataToPlanner();

        // 每10秒打印一次CAN状态检查
        static uint64_t last_can_status_print = 0;
        auto current_time_us = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();

        if (last_can_status_print == 0) {
            last_can_status_print = current_time_us;
        }

        // 每10秒检查一次CAN状态
        if (current_time_us - last_can_status_print > 10000000) {  // 10秒
            if (inertial_parser_) {
                // 新版解析器:尝试接收数据来检查CAN状态
                bool received = inertial_parser_->ReceiveAndParse();
                if (received) {
                    LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
                        << "✓ High-precision CAN data received!";
                } else {
                    LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogWarn()
                        << "✗ No CAN data received in last 10 seconds";
                    LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
                        << "Note: Using WGS84+UTM high-precision coordinate transformer";
                }
            } else {
                LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogWarn()
                    << "CAN Status: Inertial parser not initialized";
            }
            last_can_status_print = current_time_us;
        }

        // 检查是否需要执行规划
        int64_t current_time = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count();

        bool should_plan = (current_time - last_planning_time_) > planning_interval_ms_;

        // 触发规划（仅在单线程模式下，避免与 PlanningLoop 冲突）
        if (should_plan && !use_multi_threading_) {
            last_planning_time_ = current_time;

            LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
                << "Triggering planning: pos=[" << current_position_(0) << "," << current_position_(1) << "," << current_position_(2)
                << "], vel=[" << current_velocity_(0) << "," << current_velocity_(1) << "," << current_velocity_(2) << "]";

            ego_planner_->asyncPlan(current_position_, current_velocity_, current_acceleration_);
        }

        // 检查是否有新的规划结果
        bool has_new_result = ego_planner_->hasNewResult();

        // === 数据发送频率控制：避免发送过于频繁 ===
        static int64_t last_data_send_time_us_ = 0;
        const int64_t data_send_interval_us_ = 100000; // 100ms间隔 = 10Hz数据发送频率
        auto data_send_time_us = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();

        bool should_send_data = (data_send_time_us - last_data_send_time_us_) > data_send_interval_us_;

        // 强制启用数据发送（调试模式）
        should_send_data = true;  // 临时：强制发送数据
        last_data_send_time_us_ = data_send_time_us - data_send_interval_us_;  // 确保下次还能发送

        if (should_send_data) {
            last_data_send_time_us_ = data_send_time_us;
            // 添加频率控制：每50次循环（1秒）打印一次
            static int data_send_cycle_log_cnt = 0;
            if (++data_send_cycle_log_cnt % 50 == 0) {
                LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
                    << "🔍 Data send cycle: hasNewResult=" << (has_new_result ? "TRUE" : "FALSE")
                    << " time_us=" << data_send_time_us;
            }
        }

        // // ===== 已禁用：测试模式代码块 (如需测试请恢复头文件和此处代码) =====
        // if (enable_test_mode_ && test_data_count_ < max_test_data_count_ && should_send_data) {
        //     test_data_count_++;
        //
        //     adsfi::PlanningResultForControl test_result{};
        //     test_result.coordinate = 1;
        //     test_result.xposition = 100000 + (test_data_count_ * 10000);
        //     test_result.yposition = 200000 + (test_data_count_ * 5000);
        //     test_result.zposition = 50000;
        //     test_result.xspeed = 15000;
        //     test_result.yspeed = 25000;
        //     test_result.zspeed = 5000;
        //     test_result.heading = 45000;
        //     test_result.pitch = 1000;
        //     test_result.YawRate = 2000;
        //     test_result.XDis = 10000;
        //     test_result.YDis = 15000;
        //     test_result.ZDis = 2000;
        //     test_result.DevStatus = 1;
        //     test_result.FlightStatus = 1;
        //     test_result.MrRadius = 5000;
        //     test_result.MKAngle = 3000;
        //     test_result.ObstacleInfo = 3;
        //
        //     LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
        //         << "TEST MODE [" << test_data_count_ << "/" << max_test_data_count_ << "]"
        //         << " pos=[" << test_result.xposition / 1000.0 << "," << test_result.yposition / 1000.0 << "," << test_result.zposition / 1000.0 << "]m"
        //         << " vel=[" << test_result.xspeed / 1000.0 << "," << test_result.yspeed / 1000.0 << "," << test_result.zspeed / 1000.0 << "]m/s";
        //
        //     if (planning_server_) {
        //         planning_server_->SendPlanningResultData(
        //             std::make_shared<adsfi::PlanningResultForControl>(test_result));
        //     }
        //
        //     if (test_data_count_ >= max_test_data_count_) {
        //         enable_test_mode_ = false;
        //     }
        //
        //     continue;
        // }

        adsfi::PlanningResultForControl result{};

        // ✅【修改点 C】架构互斥：多线程和单线程发送路径完全分离
        // === 分支 1: 多线程架构（SharedContext 发送）===
        if (use_multithreaded_architecture) {
            // 多线程模式：只执行 SharedContext 发送逻辑，彻底屏蔽单线程逻辑

            if (!should_send_data) {
                // 不需要发送数据，跳过本次循环
                goto data_export_section;
            }

            try {
                std::lock_guard<std::mutex> lock(shared_context->mtx);

                // 🛑 检查是否处于手动模式，如果是则完全静默输出
                if (shared_context->flight_state == FlightState::MANUAL_CTRL) {
                    static int silence_log_cnt = 0;
                    if (silence_log_cnt++ % 20 == 0) {
                        LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogWarn()
                            << "🔇 [SAFETY] MANUAL_CTRL mode active - PLANNING OUTPUT SILENCED (bus silence)";
                    }
                    // 跳过数据发送
                    goto data_export_section;
                }

                const auto& final_cmd = shared_context->final_cmd;

                // 使用 AutoFlightCmd → PlanningResultForControl 转换函数
                if (ego_planner_) {
                    result = ego_planner_->convertAutoFlightCmdToPlanningResult(final_cmd);
                } else {
                    LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogError()
                        << "EgoPlannerManager is null, cannot convert AutoFlightCmd";
                    goto data_export_section;
                }

                // 添加频率控制：每100次循环（2秒）打印一次详细转换日志
                static int conversion_log_cnt = 0;
                if (++conversion_log_cnt % 100 == 0) {
                    LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
                        << "🎯 [MULTI-THREAD] AutoFlightCmd → PlanningResultForControl (有效数据, 第" << conversion_log_cnt << "次)"
                        << "\n   📥 AutoFlightCmd输入:"
                        << "\n      vn=" << final_cmd.x_speed << "m/s (NED北向速度)"
                        << "\n      ve=" << final_cmd.y_speed << "m/s (NED东向速度)"
                        << "\n      vd=" << final_cmd.z_speed << "m/s (NED地向速度, 下为正)"
                        << "\n      yaw_rate=" << final_cmd.yaw_rate << "rad/s (NED顺时针为正)"
                        << "\n      yaw_error=" << final_cmd.yaw_error << "rad (航向角误差, " << (final_cmd.yaw_error * 180.0 / M_PI) << "deg)"
                        << "\n      command_id=" << final_cmd.command_id << " (指令ID: "
                            << (final_cmd.command_id == 1 ? "外控" :
                                final_cmd.command_id == 3 ? "程控" :
                                final_cmd.command_id == 13 ? "停车" :
                                final_cmd.command_id == 14 ? "起飞" :
                                final_cmd.command_id == 15 ? "降落" :
                                final_cmd.command_id == 18 ? "预控" : "未知") << ")"
                        << "\n      fly_status=" << static_cast<int>(final_cmd.fly_status) << " (0=正常, 1=避障)"
                        << "\n      fail_flag=" << static_cast<int>(final_cmd.fail_flag) << " (0=成功, 1=失败)"
                        << "\n      timestamp=" << final_cmd.timestamp << "s (Unix时间戳)"
                        << "\n   📤 PlanningResultForControl输出:"
                            << "\n      xspeed=" << result.xspeed << "mm/s (机体系前向速度×1000)"
                            << "\n      yspeed=" << result.yspeed << "mm/s (机体系右向速度×1000)"
                            << "\n      zspeed=" << result.zspeed << "mm/s (飞控接口上向速度×1000)"
                            << "\n      YawRate=" << result.YawRate << "mrad/s (NED偏航角速度×1000)"
                            << "\n      heading=" << result.heading << "mrad (yaw_error×1000, " << (result.heading / 1000.0 * 180.0 / M_PI) << "deg)"
                        << "\n      XDis=" << result.XDis << "ms (timestamp×1000, 时间戳)"
                        << "\n      MKAngle=" << result.MKAngle << " (command_id)"
                            << "\n      FlightStatus=" << static_cast<int>(result.FlightStatus) << " (fly_status)"
                            << "\n      DevStatus=" << static_cast<int>(result.DevStatus) << " (fail_flag)"
                            << "\n      coordinate=" << static_cast<int>(result.coordinate) << " (LidarValid载体:1=有效,0=无效)";
                }

                if (planning_server_) {
                    planning_server_->SendPlanningResultData(
                        std::make_shared<adsfi::PlanningResultForControl>(result));

                    // 添加频率控制：每100次循环（2秒）打印一次发送成功确认
                    static int send_success_log_cnt = 0;
                    if (++send_success_log_cnt % 100 == 0) {
                        LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
                            << "✅ [MULTI-THREAD] SHARED CONTEXT DATA SENT to server successfully (第" << send_success_log_cnt << "次)";
                    }
                } else {
                    LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogError()
                        << "Planning server is null, cannot send SharedContext result";
                }

                // ✅【关键】多线程模式处理完毕，直接跳转到数据导出部分
                // 彻底屏蔽下方的单线程逻辑，防止双重发送
                goto data_export_section;

            } catch (const std::exception& e) {
                LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogError()
                    << "Exception reading SharedContext: " << e.what();
                }
        }

        // === 分支 2: 单线程架构（传统发送逻辑）===
        // ⚠️ 此分支仅在 use_multithreaded_architecture == false 时执行
        // ✅【互斥保证】多线程模式不会进入此分支
        if (should_send_data && has_new_result && ego_planner_->getLatestResult(result)) {
            // 添加频率控制：每50次循环（1秒）打印一次控制数据日志
            static int control_data_log_cnt = 0;
            bool should_log_control_data = (++control_data_log_cnt % 50 == 0);

            if (should_log_control_data) {
                LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
                    << "🎯 SENDING CONTROL RESULT TO SERVER"
                    << " x=" << result.xspeed / 1000.0 << "m/s"
                    << " y=" << result.yspeed / 1000.0 << "m/s"
                    << " z=" << result.zspeed / 1000.0 << "m/s"
                    << " fly_status=" << static_cast<int>(result.FlightStatus)
                    << " fail=" << static_cast<int>(result.DevStatus)
                    << " lidar_valid=" << static_cast<int>(result.coordinate);
            }

            if (planning_server_) {
                planning_server_->SendPlanningResultData(
                    std::make_shared<adsfi::PlanningResultForControl>(result));

                // 添加频率控制：每100次循环（2秒）打印一次发送成功确认
                static int planning_data_sent_log_cnt = 0;
                if (++planning_data_sent_log_cnt % 100 == 0) {
                    LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
                        << "✅ PLANNING DATA SENT to server successfully (第" << planning_data_sent_log_cnt << "次)";
                }

                // 标记为已处理
                ego_planner_->markResultAsProcessed();
            } else {
                LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogError()
                    << "Planning server is null, cannot send result";
            }
        } else if (should_send_data) {
            // 没有新的规划结果时，按频率发送当前位置状态
            result.coordinate = ego_planner_ ? ego_planner_->getLidarValidFlag() : 0U;
            result.xposition = static_cast<int32_t>(current_position_(0) * 1000.0);  // 转换为毫米
            result.yposition = static_cast<int32_t>(current_position_(1) * 1000.0);
            result.zposition = static_cast<int32_t>(current_position_(2) * 1000.0);
            result.xspeed = static_cast<int32_t>(current_velocity_(0) * 1000.0);     // 转换为毫米/秒
            result.yspeed = static_cast<int32_t>(current_velocity_(1) * 1000.0);
            result.zspeed = static_cast<int32_t>(current_velocity_(2) * 1000.0);
            result.heading = 2000;     // 固定航向角（度×1000）
            result.pitch = 0;          // 俯仰角
            result.YawRate = 0;        // 偏航角速度
            result.XDis = static_cast<int32_t>((target_position_(0) - current_position_(0)) * 1000.0);  // 到目标的距离
            result.YDis = static_cast<int32_t>((target_position_(1) - current_position_(1)) * 1000.0);
            result.ZDis = static_cast<int32_t>((target_position_(2) - current_position_(2)) * 1000.0);
            result.DevStatus = 0;      // 规划状态：成功
            result.FlightStatus = ego_planner_ ? ego_planner_->getCurrentFlyStatus() : 0U;
            result.MrRadius = 1000;    // 最小转弯半径
            result.MKAngle = 3000;     // 角度参数
            result.ObstacleInfo = 0;   // 障碍物信息

            LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
                << "📍 SENDING CURRENT POSITION STATUS"
                << " pos=[" << result.xposition / 1000.0 << "," << result.yposition / 1000.0 << "," << result.zposition / 1000.0 << "]m"
                << " vel=[" << result.xspeed / 1000.0 << "," << result.yspeed / 1000.0 << "," << result.zspeed / 1000.0 << "]m/s"
                << " target_distance=[" << result.XDis / 1000.0 << "," << result.YDis / 1000.0 << "," << result.ZDis / 1000.0 << "]m";

            if (planning_server_) {
                planning_server_->SendPlanningResultData(
                    std::make_shared<adsfi::PlanningResultForControl>(result));

                LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
                    << "✅ POSITION STATUS DATA SENT to server successfully";
            } else {
                LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogError()
                    << "Planning server is null, cannot send position status";
            }
        }

        // 注释：已移除测试数据发送，现在只发送真实的规划数据和位置状态

data_export_section:
        // ✅ Fix隐患1：将遥测逻辑移到标签之后，确保无论如何都会执行
        // === 地面站遥测发送 (每 200ms = 5Hz) ===
        if (gcs_manager_ && gcs_manager_->isRunning()) {
            auto telemetry_time_us = std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::steady_clock::now().time_since_epoch()).count();

            if (telemetry_time_us - last_telemetry_send_time_.load() > TELEMETRY_SEND_INTERVAL_US) {
                last_telemetry_send_time_.store(telemetry_time_us);

                // 在发送前尝试更新一下最新的状态到GCS Manager (如果需要)
                // gcs_manager_->updateState(...);

                if (gcs_manager_->sendTelemetryUpdate()) {
                    // debug日志可以降频打印
                    static int tele_log_cnt = 0;
                    if (tele_log_cnt++ % 5 == 0) {
                        LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogDebug()
                            << "📡 Telemetry data sent to ground station";
                    }
                }
            }
        }

        // 导出数据用于Python可视化
        std::vector<ego_planner::PathPoint> traj;
        ego_planner_->getLocalPlanTrajResults(traj);

        if (!traj.empty()) {
            std::vector<ego_planner::Object3d> obstacles_to_export;
            {
                std::lock_guard<std::mutex> lock(obstacles_mutex_);
                obstacles_to_export = current_obstacles_;
            }

            // 调用导出函数
            ego_planner_->exportDataForVisualization(traj, obstacles_to_export);
        } else {
            LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogWarn()
                << "Empty trajectory, skip exporting";
        }

        // === 频率控制：保持主循环在固定频率运行 ===
        // 计算循环耗时，保持固定频率（50Hz = 20ms）
        auto loop_end = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> elapsed = loop_end - loop_start;
        int sleep_ms = 20 - static_cast<int>(elapsed.count());  // 50Hz = 20ms周期

        if (sleep_ms > 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(sleep_ms));
        } else {
            // 如果执行时间超过20ms，至少让出CPU时间片，避免死循环
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
}

std::vector<ego_planner::PathPoint> mdc::planning_base_copy::PlanningExecutor::generateGlobalPath(
    const Eigen::Vector3d& start, const Eigen::Vector3d& target) {
    // ✅ 修复：使用传入的start和target参数，而不是硬编码值
    std::vector<ego_planner::PathPoint> path;
    double start_x = start.x();
    double start_y = start.y();
    double start_z = start.z();
    double end_x = target.x();
    double end_y = target.y();
    double end_z = target.z();
    int num_points = 200;

    LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
        << "Generating 7.5 RealTimePlanner global path: start=(" << start_x << ", " << start_y << ", " << start_z
        << "), end=(" << end_x << ", " << end_y << ", " << end_z << "), points=" << num_points;

    for (int i = 0; i <= num_points; i++) {
        ego_planner::PathPoint point;
        double t = static_cast<double>(i) / num_points;
        point.x = start_x + (end_x - start_x) * t;
        point.y = start_y + (end_y - start_y) * t;
        point.z = start_z + (end_z - start_z) * t;

        // 速度和加速度默认设置为0（由规划器计算）
        point.vx = 0.0;
        point.vy = 0.0;
        point.vz = 0.0;
        point.speed = 0.0;
        point.ax = 0.0;
        point.ay = 0.0;
        point.az = 0.0;

        // 朝向角度
        Eigen::Vector3d direction(end_x - start_x, end_y - start_y, end_z - start_z);
        direction.normalize();
        point.yaw = std::atan2(direction.y(), direction.x());  // 偏航角
        point.pitch = std::atan2(direction.z(), std::sqrt(direction.x() * direction.x() +
                                                         direction.y() * direction.y()));  // 俯仰角

        path.push_back(point);
    }

    LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
        << "Generated 7.5 global path with " << path.size() << " points (" << (end_x - start_x)
        << "m x " << (end_y - start_y) << "m, total ~2121m)";

    return path;
}

// 初始化惯导数据解析器
bool PlanningExecutor::initInertialParser(const char* can_interface) {
    if (!inertial_parser_) {
        LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogError()
            << "Inertial parser is null";
        return false;
    }

    if (inertial_parser_->Init(can_interface)) {
        LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
            << "Inertial parser initialized on " << can_interface;
        return true;
    } else {
        LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogError()
            << "Failed to initialize inertial parser on " << can_interface;
        return false;
    }
}

// 更新惯导数据到规划器
void PlanningExecutor::updateInertialDataToPlanner() {
    // ============================================================
    // 🎛️ 根据开关选择数据源
    // ============================================================

    if (USE_REAL_INS_DATA) {
        // ========== 模式1：使用真实CAN惯导数据 ==========
        // 每300次打印一次，避免刷屏
        static uint32_t mode_log_cnt = 0;
        if (++mode_log_cnt % 300 == 1) {
            LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogInfo()
                << "[MODE] Using REAL CAN INS data  (cnt=" << mode_log_cnt << ")";
        }

        if (inertial_parser_ && inertial_parser_->IsDataValid()) {
            // 使用新版高精度惯导数据
            const IntegratedInertialData_t& inertial_data = inertial_parser_->GetCurrentData();

            // ✅ 获取ENU参考高度（起飞点高度）
            double reference_altitude = inertial_parser_->GetReferenceAltitude();

            // 更新车辆状态（使用惯导数据）
            bool state_updated = false;

            // 更新位置（使用高精度ENU坐标）
            if ((inertial_data.data_valid & 0x02) != 0) {  // 位置有效位
                // ✅ 修复：使用相对高度（相对于起飞点），而不是绝对高度（海平面以上）
                double relative_altitude = inertial_data.altitude_rad - reference_altitude;

                current_position_ = Eigen::Vector3d(
                    inertial_data.position_enu_x,  // 高精度ENU X (East)
                    inertial_data.position_enu_y,  // 高精度ENU Y (North)
                    relative_altitude              // ✅ 相对高度（相对于起飞点，单位：米）
                );
                state_updated = true;
            }

            // 更新速度（使用ENU速度）
            if ((inertial_data.data_valid & 0x01) != 0) {  // 速度有效位
                current_velocity_ = Eigen::Vector3d(
                    inertial_data.velocity_enu_x,  // ENU velocity X (East, m/s)
                    inertial_data.velocity_enu_y,  // ENU velocity Y (North, m/s)
                    inertial_data.vertical_velocity  // Vertical velocity (Up, m/s)
                );
                state_updated = true;
            }

            // 更新加速度（使用机体坐标系加速度）
            if ((inertial_data.data_valid & 0x10) != 0) {  // IMU有效位
                current_acceleration_ = Eigen::Vector3d(
                    inertial_data.accel_x,  // Body acceleration X (m/s²)
                    inertial_data.accel_y,  // Body acceleration Y (m/s²)
                    inertial_data.accel_z   // Body acceleration Z (m/s²)
                );
                state_updated = true;
            }

            // 如果状态有更新，触发规划（仅在单线程模式下）
            if (state_updated && ego_planner_ && !use_multi_threading_) {
                ego_planner_->asyncPlan(current_position_, current_velocity_, current_acceleration_);
            }
            return;
        } else {
            // 真实惯导数据无效
            LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogError()
                << "❌ [MODE] REAL INS selected but data INVALID! System cannot continue.";
            return;  // 不使用降级，直接返回
        }
    } else {
        // ========== 模式2：使用模拟数据 ==========
        // 【已注释】详细日志输出，简化为关键信息
        LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogWarn()
            << "🎮 [MODE] Using SIMULATED data (NOT recommended for production)";

        // 强制初始化状态（如果还没初始化）
        if (!state_initialized_.load()) {
            current_position_ = Eigen::Vector3d::Zero();
            current_velocity_ = Eigen::Vector3d::Zero();
            current_acceleration_ = Eigen::Vector3d::Zero();
            state_initialized_ = true;

            // 【已注释】原测试日志
            // LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogWarn() << "Sim: Init State set to (0, 0, 0) ORIGIN";
        }

        // 【核心】必须显式调用规划器的更新接口（仅在单线程模式下）
        if (ego_planner_ && !use_multi_threading_) {
            ego_planner_->asyncPlan(current_position_, current_velocity_, current_acceleration_);

            // 【已注释】详细模拟数据日志，改为 Debug 级别
            static int print_count = 0;
            if (print_count++ % 50 == 0) {
                 LOG_SPACE::GetLoggerIns("PLANNING_EXECUTOR")->LogDebug()
                     << "Simulated odom: [" << current_position_.x() << ", "
                     << current_position_.y() << ", " << current_position_.z() << "]";
            }
        }
    }
}

}  // namespace planning_base_copy
}  // namespace mdc
