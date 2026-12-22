/**
 * @file lidar_config.h
 * @brief LiDAR系统配置管理
 * 集中管理所有配置参数，支持从文件加载
 */

#pragma once

#include <string>
#include <Eigen/Dense>

namespace lidar_obstacle_detection {
namespace config {

/**
 * @brief LiDAR驱动配置
 */
struct LidarDriverConfig {
    // 网络配置
    std::string host_address = "192.168.1.115";
    std::string group_address = "239.255.0.1";
    uint16_t msop_port = 2368;
    uint16_t difop_port = 7788;

    // 驱动类型
    std::string lidar_type = "RSM1";  // RS-LiDAR-M1

    // 其他选项
    bool use_lidar_clock = true;  // 启用gPTP
};

/**
 * @brief LiDAR外参配置
 */
struct LidarExtrinsicsConfig {
    Eigen::Vector3f translation{0.0f, 0.0f, 0.1f};  // LiDAR相对Body平移 (�?
    Eigen::Matrix3f rotation = Eigen::Matrix3f::Identity();  // LiDAR相对Body旋转

    // 欧拉角配置（弧度制）
    float roll_rad = 0.0f;
    float pitch_rad = 0.0f;
    float yaw_rad = 0.0f;

    // 欧拉角配置（角度制，便于直接读取 YAML）
    float roll_deg = 0.0f;
    float pitch_deg = 0.0f;
    float yaw_deg = 0.0f;
};

/**
 * @brief 点云处理配置
 * 注意：算法参数的默认值定义在这里，实际运行时�?YAML 读取
 */
struct PointCloudProcessConfig {
    // ROI过滤参数
    float horizontal_range = 50.0f;   // 水平探测范围 (�?
    float vertical_range = 20.0f;     // 垂直探测范围 (�?

    // 体素滤波参数（实际值从 YAML 的 voxel_filter.tiers[].leaf_size 读取）
    bool enable_voxel_filter = true;
    float voxel_size = 0.2f;          // 默认值，实际�?YAML 读取

    // 地面分割参数
    bool enable_ground_segmentation = true;  // 实际�?YAML �?modules.enable_ransac_ground 读取
    int max_ransac_iterations = 100;
    float ransac_distance_threshold = 0.2f;

    // 运动补偿参数（实际从 YAML 的 motion_compensation.enabled 读取）
    bool enable_motion_compensation = true;
    double scan_duration = 0.1;       // 扫描时间 (�?
};

/**
 * @brief 聚类配置
 * 注意：聚类参数的实际值从 YAML �?clustering.tiers[] 读取
 * 此结构体保留仅为接口兼容
 */
struct ClusteringConfig {
    // 自适应聚类开关（保留，但实际聚类从 YAML 读取参数）
    bool enable_adaptive = true;

    // 以下字段已废弃，实际值从 YAML �?clustering.tiers[] 读取
    // 保留仅为接口兼容
    float cluster_tolerance = 0.5f;   // 已废弃：使用 YAML 的 tiers[].cluster_tolerance
    int min_cluster_size = 10;        // 已废弃：使用 YAML �?tiers[].min_cluster_size
    int max_cluster_size = 500;       // 已废弃：使用 YAML �?tiers[].max_cluster_size

    // SOR 参数已废弃，使用 YAML �?sor_filter �?modules.enable_sor
    bool enable_outlier_removal = false;
    int outlier_mean_k = 6;
    double outlier_stddev = 0.8;
};

/**
 * @brief 坐标系统配置
 */
struct CoordinateSystemConfig {
    // 起飞点原�?(将在运行时设�?
    double home_latitude = 0.0;
    double home_longitude = 0.0;
    double home_altitude = 0.0;

    // UTM配置
    bool use_fixed_utm_zone = true;
    int fixed_utm_zone = 0;

    // 坐标系转换选项
    bool output_enu_coordinates = true;
    bool output_map_coordinates = false;

    // ====== 为规划对接新�?======
    bool enable_planning_frame_transform = true;   // 是否启用 LiDAR -> 规划局�?ENU 变换
    std::string output_frame = "local_enu";        // 最终输出给规划的坐标系名称
};

/**
 * @brief 规划接口配置
 */
struct PlannerInterfaceConfig {
    bool enable_planning_interface = true;  // 启用规划接口
    uint64_t obstacle_timeout_us = 5000000; // 障碍物超�?(微秒)

    // 安全参数
    float default_safety_margin = 0.5f;     // 默认安全距离 (�?
    float min_confidence = 0.3f;            // 最小置信度
};

/**
 * @brief 系统配置
 */
struct SystemConfig {
    // 日志配置
    bool enable_debug_logging = false;
    bool enable_performance_stats = true;
    int stats_output_interval = 100;  // 每N帧输出一次统�?
    // ========== 测试模式配置 ==========
    bool use_default_ukf_data = false;    // 是否使用默认UKF数据（通过--test-mode开启）
    double default_latitude = 39.9042;     // 默认纬度（北京）
    double default_longitude = 116.4074;   // 默认经度
    double default_altitude = 10.0;        // 默认高度（米�? 地面测试�?0m
    // ===================================

    // 初始化配置
    double ukf_data_timeout_sec = 10.0;  // UKF 数据等待超时
    int max_ukf_wait_attempts = 100;     // UKF数据最大等待次�?
    // 性能配置
    bool enable_parallel_processing = true;  // 启用并行处理
    int num_threads = 0;                      // 线程�?(0=自动)
};

/**
 * @brief LiDAR系统总配置
 */
class LidarSystemConfig {
public:
    static LidarSystemConfig& getInstance() {
        static LidarSystemConfig instance;
        return instance;
    }

    // 各模块配置
    LidarDriverConfig driver;
    LidarExtrinsicsConfig extrinsics;
    PointCloudProcessConfig point_cloud;
    ClusteringConfig clustering;
    CoordinateSystemConfig coordinate;
    PlannerInterfaceConfig planner;
    SystemConfig system;

    /**
     * @brief 从欧拉角构建外参旋转矩阵
     */
    void buildExtrinsicsRotation() {
        extrinsics.rotation =
            Eigen::AngleAxisf(extrinsics.yaw_rad, Eigen::Vector3f::UnitZ()) *
            Eigen::AngleAxisf(extrinsics.pitch_rad, Eigen::Vector3f::UnitY()) *
            Eigen::AngleAxisf(extrinsics.roll_rad, Eigen::Vector3f::UnitX()).toRotationMatrix();
    }

    /**
     * @brief 验证配置有效性
     */
    bool validate() const {
        if (driver.host_address.empty()) return false;
        // 大部分算法参数已迁移到 YAML，这里只验证基础配置
        if (point_cloud.horizontal_range <= 0) return false;
        if (point_cloud.vertical_range <= 0) return false;
        return true;
    }

private:
    LidarSystemConfig() = default;
    ~LidarSystemConfig() = default;

    // 禁止拷贝
    LidarSystemConfig(const LidarSystemConfig&) = delete;
    LidarSystemConfig& operator=(const LidarSystemConfig&) = delete;
};

} // namespace config
} // namespace lidar_obstacle_detection
