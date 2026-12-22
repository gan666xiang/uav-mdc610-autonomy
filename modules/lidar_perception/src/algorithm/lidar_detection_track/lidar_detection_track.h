#pragma once
#include <vector>
#include <string>
#include <memory>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <pcl/common/transforms.h>
#include <string>

// 引入底层算法
#include "patchwork/patchwork.h"
#include "euclideanCluster/euclideanCluster.h"
#include "bounding_box/bounding_box.h"

#include "lidar_detection/navigation/planning_coordinate_transformer.h"
#include "lidar_detection/navigation/lidar_extrinsic.h"
#include "lidar_detection/navigation/nav_state.h"

// ================= 新增：跟踪输出结构体 =================
struct TrackedObstacle {
    int id = -1;

    // Raw obstacle state in lidar frame
    float x = 0.0f, y = 0.0f, z = 0.0f;
    float dx = 0.0f, dy = 0.0f, dz = 0.0f;
    float vx = 0.0f, vy = 0.0f, vz = 0.0f;
    float yaw = 0.0f;   // raw obstacle yaw in lidar frame

    // Transformed obstacle center in planner/nav local_enu
    float local_enu_x = 0.0f, local_enu_y = 0.0f, local_enu_z = 0.0f;

    // Transformed obstacle velocity in planner/nav local_enu
    // Current implementation does not expose this as a validated planner-facing velocity output.
    float local_enu_vx = 0.0f, local_enu_vy = 0.0f, local_enu_vz = 0.0f;

    // Transformed obstacle yaw in planner/nav local_enu
    // Current implementation does not compute a validated local_enu_yaw yet.
    float local_enu_yaw = 0.0f;

    // Whether transformed planner/nav local_enu fields are valid
    bool local_enu_valid = false;

    int type = 0;
};

// ================= 新增：卡尔曼滤波器状态 =================
struct TrackBox {
    int id;
    Eigen::Matrix<float, 6, 1> state; // 状态: [x, y, z, vx, vy, vz]
    Eigen::Matrix<float, 6, 6> P;     // 协方差矩阵
    float dx, dy, dz;                 // 尺寸 (使用指数滑动平均滤波)
    float yaw;
    int age;                          // 存活帧数
    int invisible_count;              // 连续未匹配上的帧数
};

struct CoordinateMonitorSnapshot {
    std::size_t total = 0;
    std::size_t valid_count = 0;
    bool transformer_ready = false;
    bool extrinsic_ready = false;
    bool transformer_nav_ready = false;
    bool nav_valid = false;
    bool sample_valid = false;
    Eigen::Vector3d sample_lidar = Eigen::Vector3d::Zero();
    Eigen::Vector3d sample_body = Eigen::Vector3d::Zero();
    Eigen::Vector3d sample_local_enu = Eigen::Vector3d::Zero();
    Eigen::Vector3d uav_position_local_enu = Eigen::Vector3d::Zero();
};

// LidarDetectionTrack converts tracked obstacles from lidar frame
// into planner/nav local_enu through a pure rotation-matrix chain:
// lidar -> body -> local_enu.
// Current implementation has a single supported output frame: local_enu.
class LidarDetectionTrack
{
public:
    LidarDetectionTrack();
    ~LidarDetectionTrack();

    void Init(const std::string& yaml_config_path);

    // 返回经过卡尔曼滤波的 TrackedObstacle
    std::vector<TrackedObstacle> processCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& in_cloud_ptr);

    void UpdateNavState(const lidar_detection::NavState& nav_state);

    CoordinateMonitorSnapshot GetCoordinateMonitorSnapshot() const;
    const std::vector<ObjectCluster>& GetLatestRawClusters() const;


private:

    // Convert tracked obstacles from lidar frame to planner/nav local_enu.
    // On success, local_enu_x/local_enu_y/local_enu_z and
    // local_enu_vx/local_enu_vy/local_enu_vz are updated,
    // and local_enu_valid is set accordingly.
    // Current implementation does not support alternative output frames.
    void ConvertTrackedObstaclesToPlanningFrame(std::vector<TrackedObstacle>* obstacles);

    std::shared_ptr<PatchWork> patchwork_;
    std::shared_ptr<EuclideanCluster> euclidean_cluster_;
    double sensor_height_;

    // [新增] 面向仿真/轻量化的预处理开关
    bool use_patchwork_ground_segmentation_ = true;
    bool use_external_bounds_filter_ = false;
    bool use_internal_bounds_filter_ = false;
    bool use_z_range_filter_ = false;
    bool use_prefilter_voxel_ = false;
    bool use_detection_voxel_downsample_ = true;
    float prefilter_voxel_leaf_size_ = 0.12f;
    float detection_voxel_leaf_size_ = 0.08f;
    float z_filter_min_ = -1.0f;
    float z_filter_max_ = 3.0f;
    float external_x_min_ = -15.0f, external_x_max_ = 15.0f;
    float external_y_min_ = -15.0f, external_y_max_ = 15.0f;
    float external_z_min_ = -1.0f, external_z_max_ = 4.0f;
    float internal_x_min_ = -4.2f, internal_x_max_ = 6.0f;
    float internal_y_min_ = -1.25f, internal_y_max_ = 1.25f;
    float internal_z_min_ = -0.4f, internal_z_max_ = 2.6f;

    // [新增] 运动畸变补偿参数
    bool use_motion_deskewing_ = false;
    float lidar_frame_duration_ = 0.1f;
    float deskew_max_body_speed_mps_ = 6.0f;
    float deskew_max_gyro_radps_ = 2.0f;
    float deskew_max_translation_per_frame_m_ = 0.5f;
    float deskew_max_rotation_per_frame_rad_ = 0.35f;
    float deskew_max_body_speed_jump_mps_ = 2.5f;
    float deskew_max_gyro_jump_radps_ = 1.0f;
    int deskew_fault_trip_frames_ = 3;
    int deskew_fault_recover_frames_ = 5;
    bool last_valid_deskew_motion_ = false;
    Eigen::Vector3f last_valid_body_velocity_ = Eigen::Vector3f::Zero();
    Eigen::Vector3f last_valid_body_gyro_ = Eigen::Vector3f::Zero();
    int deskew_consecutive_invalid_frames_ = 0;
    int deskew_consecutive_valid_frames_ = 0;
    bool deskew_fault_latched_ = false;
    
    // [新增] 机体 3D 滤波参数
    bool use_ego_body_filter_ = false;
    float ego_x_min_ = -0.5f, ego_x_max_ = 0.5f;
    float ego_y_min_ = -0.5f, ego_y_max_ = 0.5f;
    float ego_z_min_ = -0.5f, ego_z_max_ = 0.5f;

    // [新增] IMU 姿态补偿参数
    bool use_imu_attitude_compensation_ = false;
    float attitude_max_abs_roll_rad_ = 0.8f;
    float attitude_max_abs_pitch_rad_ = 0.8f;
    float attitude_max_delta_roll_rad_ = 0.25f;
    float attitude_max_delta_pitch_rad_ = 0.25f;
    int attitude_fault_trip_frames_ = 3;
    int attitude_fault_recover_frames_ = 5;
    bool last_valid_attitude_compensation_ = false;
    float last_valid_roll_rad_ = 0.0f;
    float last_valid_pitch_rad_ = 0.0f;
    int attitude_consecutive_invalid_frames_ = 0;
    int attitude_consecutive_valid_frames_ = 0;
    bool attitude_fault_latched_ = false;

    // ================= 新增：跟踪器参数与变量 =================
    bool use_tracking_filter_ = true;
    float track_match_dist_thresh_ = 2.0f;
    int track_max_invisible_ = 3;
    int track_min_hits_ = 2;
    float kf_q_pos_ = 0.05f;
    float kf_q_vel_ = 0.1f;
    float kf_r_pos_ = 0.5f;

    int next_track_id_ = 1;
    std::vector<TrackBox> tracks_;
    std::vector<ObjectCluster> latest_raw_clusters_;
    uint64_t last_timestamp_ms_ = 0;

    // ===== 坐标转换配置 =====
    bool enable_planning_frame_transform_ = true;
    std::string output_frame_ = "local_enu";
    bool use_takeoff_origin_ = true;

    // ===== LiDAR 外参（先存原始配置，后面再转矩阵）=====
    float lidar_tx_ = 0.0f;
    float lidar_ty_ = 0.0f;
    float lidar_tz_ = 0.0f;

    float lidar_roll_deg_ = 0.0f;
    float lidar_pitch_deg_ = 0.0f;
    float lidar_yaw_deg_ = 0.0f;

    lidar_detection::PlanningCoordinateTransformer planning_transformer_;
    lidar_detection::LidarExtrinsic lidar_extrinsic_;
    lidar_detection::NavState latest_nav_state_;
    CoordinateMonitorSnapshot coordinate_monitor_snapshot_;
    
};
