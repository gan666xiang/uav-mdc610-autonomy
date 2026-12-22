#include "lidar_detection_track.h"
#include <yaml-cpp/yaml.h>
#include <iostream>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/crop_box.h>
#include "lidar_detection/navigation/lidar_extrinsic.h"
#include "lidar_detection/navigation/nav_state.h"
#include "lidar_detection/navigation/integrated_inertial_parser.h"
#include "lidar_detection/navigation/planning_coordinate_transformer.h"
#include <Eigen/Dense>
#include <cmath>

namespace {

bool HasValidFlag(uint8_t data_valid, uint8_t mask) {
    return (data_valid & mask) != 0;
}

bool IsFiniteFloat(float value) {
    return std::isfinite(value);
}

bool IsFiniteVector3f(const Eigen::Vector3f& value) {
    return IsFiniteFloat(value.x()) && IsFiniteFloat(value.y()) && IsFiniteFloat(value.z());
}

Eigen::Matrix3f RotationFromAngularDelta(const Eigen::Vector3f& angular_delta) {
    const float angle = angular_delta.norm();
    if (angle < 1e-6f) {
        return Eigen::Matrix3f::Identity();
    }

    return Eigen::AngleAxisf(angle, angular_delta / angle).toRotationMatrix();
}

void ResetPlanningOutput(TrackedObstacle* obstacle) {
    obstacle->local_enu_x = 0.0f;
    obstacle->local_enu_y = 0.0f;
    obstacle->local_enu_z = 0.0f;
    obstacle->local_enu_vx = 0.0f;
    obstacle->local_enu_vy = 0.0f;
    obstacle->local_enu_vz = 0.0f;
    obstacle->local_enu_yaw = 0.0f;
    obstacle->local_enu_valid = false;
}

}  // namespace

LidarDetectionTrack::LidarDetectionTrack() {
    patchwork_ = std::make_shared<PatchWork>();
    euclidean_cluster_ = std::make_shared<EuclideanCluster>();
    lidar_extrinsic_ = lidar_detection::BuildLidarExtrinsicFromRPYDeg(
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    planning_transformer_.setExtrinsic(lidar_extrinsic_);
}

LidarDetectionTrack::~LidarDetectionTrack() {}

void LidarDetectionTrack::UpdateNavState(const lidar_detection::NavState& nav_state) {
    latest_nav_state_ = nav_state;
    planning_transformer_.setNavState(latest_nav_state_);
}

CoordinateMonitorSnapshot LidarDetectionTrack::GetCoordinateMonitorSnapshot() const {
    return coordinate_monitor_snapshot_;
}

const std::vector<ObjectCluster>& LidarDetectionTrack::GetLatestRawClusters() const {
    return latest_raw_clusters_;
}

// Current behavior:
// 1) transform obstacle center from lidar frame to body frame using lidar extrinsic
// 2) transform obstacle center from body frame to planner/nav local_enu
// 3) write results into local_enu_x/local_enu_y/local_enu_z
//
// Note:
// - local_enu directly follows the nav/planner relative ENU definition
// - use_takeoff_origin is not applied in current implementation
// - current implementation outputs obstacles only in local_enu
void LidarDetectionTrack::ConvertTrackedObstaclesToPlanningFrame(
    std::vector<TrackedObstacle>* obstacles) {
    if (obstacles == nullptr) {
        return;
    }

    // 先判断导航和外参是否已经准备好。
    const bool transformer_ready = planning_transformer_.isReady();
    coordinate_monitor_snapshot_ = CoordinateMonitorSnapshot{};
    coordinate_monitor_snapshot_.total = obstacles->size();
    coordinate_monitor_snapshot_.transformer_ready = transformer_ready;
    coordinate_monitor_snapshot_.extrinsic_ready =
        planning_transformer_.isExtrinsicReady();
    coordinate_monitor_snapshot_.transformer_nav_ready =
        planning_transformer_.isNavReady();
    coordinate_monitor_snapshot_.nav_valid = latest_nav_state_.nav_valid;

    // 导航无效时，直接输出无效的 local_enu 障碍物结果。
    if (!transformer_ready) {
        for (auto& obs : *obstacles) {
            ResetPlanningOutput(&obs);
        }
        return;
    }

    size_t local_enu_valid_count = 0;
    for (auto& obs : *obstacles) {
        // 每一帧先清默认值，避免脏数据残留。
        ResetPlanningOutput(&obs);

        // 不启用规划坐标变换时，保持无效，不给规划输出。
        if (!enable_planning_frame_transform_) {
            continue;
        }

        // Current implementation outputs obstacles only in planner/nav local_enu.
        // If transformer is not ready, raw lidar-frame obstacle state must not be exposed
        // as local_enu output.
        if (!transformer_ready) {
            obs.local_enu_x = 0.0f;
            obs.local_enu_y = 0.0f;
            obs.local_enu_z = 0.0f;
            obs.local_enu_vx = 0.0f;
            obs.local_enu_vy = 0.0f;
            obs.local_enu_vz = 0.0f;
            obs.local_enu_yaw = 0.0f;
            obs.local_enu_valid = false;
            continue;
        }

        Eigen::Vector3d p_lidar(
            static_cast<double>(obs.x),
            static_cast<double>(obs.y),
            static_cast<double>(obs.z));

        Eigen::Vector3d v_lidar(
            static_cast<double>(obs.vx),
            static_cast<double>(obs.vy),
            static_cast<double>(obs.vz));

        lidar_detection::PlanningFramePoint out;
        const bool ok =
            planning_transformer_.transformPointAndVelocityFromLidarToPlanning(
                p_lidar, v_lidar, &out);

        if (!ok || !out.valid) {
            ResetPlanningOutput(&obs);
            continue;
        }

        obs.local_enu_x = static_cast<float>(out.position_local_enu.x());
        obs.local_enu_y = static_cast<float>(out.position_local_enu.y());
        obs.local_enu_z = static_cast<float>(out.position_local_enu.z());

        obs.local_enu_vx = static_cast<float>(out.velocity_local_enu.x());
        obs.local_enu_vy = static_cast<float>(out.velocity_local_enu.y());
        obs.local_enu_vz = static_cast<float>(out.velocity_local_enu.z());

        float yaw_local_enu = 0.0f;
        const bool yaw_ok =
            planning_transformer_.TransformYawToPlanningFrame(
                obs.yaw, &yaw_local_enu);

        if (yaw_ok) {
            obs.local_enu_yaw = yaw_local_enu;
        } else {
            obs.local_enu_yaw = 0.0f;
        }

        obs.local_enu_valid = true;
        ++local_enu_valid_count;

        if (!coordinate_monitor_snapshot_.sample_valid && out.debug_sample.valid) {
            coordinate_monitor_snapshot_.sample_valid = true;
            coordinate_monitor_snapshot_.sample_lidar = out.debug_sample.position_lidar;
            coordinate_monitor_snapshot_.sample_body = out.debug_sample.position_body;
            coordinate_monitor_snapshot_.sample_local_enu = out.debug_sample.position_local_enu;
            coordinate_monitor_snapshot_.uav_position_local_enu =
                out.debug_sample.uav_position_local_enu;
        }
    }
    coordinate_monitor_snapshot_.valid_count = local_enu_valid_count;
}

void LidarDetectionTrack::Init(const std::string& yaml_config_path) {
    try {
        YAML::Node config = YAML::LoadFile(yaml_config_path);

        // =============================
        // 读取坐标转换相关配置
        // =============================
        if (config["coordinate_transform"]) {
            auto coord_node = config["coordinate_transform"];

            enable_planning_frame_transform_ =
                coord_node["enable_planning_frame_transform"].as<bool>(true);

            output_frame_ =
                coord_node["output_frame"].as<std::string>("local_enu");

            use_takeoff_origin_ =
                coord_node["use_takeoff_origin"].as<bool>(true);

            if (output_frame_ != "local_enu") {
                std::cerr << "[CoordConfig] Unsupported output_frame: " << output_frame_
                          << ". Current implementation only supports local_enu. " 
                          << "Fallback to local_enu." << std::endl;
                output_frame_ = "local_enu";
            }

            std::cerr << "[CoordConfig] use_takeoff_origin="
                      << (use_takeoff_origin_ ? "true" : "false")
                      << " is configured, but current implementation does not apply this option. " 
                      << "Obstacle positions are transformed directly into planner/nav local_enu."
                      << std::endl;

            std::cout << "[CoordConfig] enable_planning_frame_transform="
                      << (enable_planning_frame_transform_ ? "true" : "false")
                      << ", output_frame=" << output_frame_
                      << std::endl;
        }

        // =============================
        // 读取 LiDAR 外参配置，构建 LiDAR -> Body 外参，并灌入坐标转换器
        // =============================
        if (config["lidar_extrinsic"]) {
            auto ext_node = config["lidar_extrinsic"];

            lidar_tx_ = ext_node["tx"].as<float>(0.0f);
            lidar_ty_ = ext_node["ty"].as<float>(0.0f);
            lidar_tz_ = ext_node["tz"].as<float>(0.0f);

            lidar_roll_deg_ = ext_node["roll_deg"].as<float>(0.0f);
            lidar_pitch_deg_ = ext_node["pitch_deg"].as<float>(0.0f);
            lidar_yaw_deg_ = ext_node["yaw_deg"].as<float>(0.0f);
        }

        lidar_extrinsic_ = lidar_detection::BuildLidarExtrinsicFromRPYDeg(
            lidar_tx_,
            lidar_ty_,
            lidar_tz_,
            lidar_roll_deg_,
            lidar_pitch_deg_,
            lidar_yaw_deg_);
        
        planning_transformer_.setExtrinsic(lidar_extrinsic_);

        std::cout << "[CoordInit] "
                  << "t = " << lidar_tx_ << ", " << lidar_ty_ << ", " << lidar_tz_
                  << ", rpy_deg = "
                  << lidar_roll_deg_ << ", "
                  << lidar_pitch_deg_ << ", "
                  << lidar_yaw_deg_
                  << std::endl;

        // [新增] 读取畸变补偿配置
        if (config["use_motion_deskewing"]) {
            use_motion_deskewing_ = config["use_motion_deskewing"].as<bool>();
            lidar_frame_duration_ = config["lidar_frame_duration"].as<float>(0.1f);
            deskew_max_body_speed_mps_ =
                config["deskew_max_body_speed_mps"].as<float>(deskew_max_body_speed_mps_);
            deskew_max_gyro_radps_ =
                config["deskew_max_gyro_radps"].as<float>(deskew_max_gyro_radps_);
            deskew_max_translation_per_frame_m_ =
                config["deskew_max_translation_per_frame_m"].as<float>(deskew_max_translation_per_frame_m_);
            deskew_max_rotation_per_frame_rad_ =
                config["deskew_max_rotation_per_frame_rad"].as<float>(deskew_max_rotation_per_frame_rad_);
            deskew_max_body_speed_jump_mps_ =
                config["deskew_max_body_speed_jump_mps"].as<float>(deskew_max_body_speed_jump_mps_);
            deskew_max_gyro_jump_radps_ =
                config["deskew_max_gyro_jump_radps"].as<float>(deskew_max_gyro_jump_radps_);
            deskew_fault_trip_frames_ =
                config["deskew_fault_trip_frames"].as<int>(deskew_fault_trip_frames_);
            deskew_fault_recover_frames_ =
                config["deskew_fault_recover_frames"].as<int>(deskew_fault_recover_frames_);
            std::cout << "[Deskewing] 点云畸变补偿状�? " << (use_motion_deskewing_ ? "启用" : "关闭") << std::endl;
        }

        // [新增] 读取机体 3D 滤波配置
        if (config["use_ego_body_filter"]) {
            use_ego_body_filter_ = config["use_ego_body_filter"].as<bool>();
            ego_x_min_ = config["ego_body_x_min"].as<float>(-0.5f);
            ego_x_max_ = config["ego_body_x_max"].as<float>(0.5f);
            ego_y_min_ = config["ego_body_y_min"].as<float>(-0.5f);
            ego_y_max_ = config["ego_body_y_max"].as<float>(0.5f);
            ego_z_min_ = config["ego_body_z_min"].as<float>(-0.5f);
            ego_z_max_ = config["ego_body_z_max"].as<float>(0.5f);
            
            std::cout << "[Ego-Body Filter] 状�? " << (use_ego_body_filter_ ? "启用" : "关闭") << std::endl;
        }

        // [新增] 读取 IMU 姿态补偿配置
        if (config["use_imu_attitude_compensation"]) {
            use_imu_attitude_compensation_ = config["use_imu_attitude_compensation"].as<bool>();
            attitude_max_abs_roll_rad_ =
                config["attitude_max_abs_roll_rad"].as<float>(attitude_max_abs_roll_rad_);
            attitude_max_abs_pitch_rad_ =
                config["attitude_max_abs_pitch_rad"].as<float>(attitude_max_abs_pitch_rad_);
            attitude_max_delta_roll_rad_ =
                config["attitude_max_delta_roll_rad"].as<float>(attitude_max_delta_roll_rad_);
            attitude_max_delta_pitch_rad_ =
                config["attitude_max_delta_pitch_rad"].as<float>(attitude_max_delta_pitch_rad_);
            attitude_fault_trip_frames_ =
                config["attitude_fault_trip_frames"].as<int>(attitude_fault_trip_frames_);
            attitude_fault_recover_frames_ =
                config["attitude_fault_recover_frames"].as<int>(attitude_fault_recover_frames_);
            std::cout << "[Attitude Handler] IMU 姿态补偿状�? " << (use_imu_attitude_compensation_ ? "启用" : "关闭") << std::endl;
        }
        
        // [新增] 读取跟踪器参数
        if (config["use_tracking_filter"]) {
            use_tracking_filter_ = config["use_tracking_filter"].as<bool>();
            track_match_dist_thresh_ = config["track_match_dist_thresh"].as<float>(2.0f);
            track_max_invisible_ = config["track_max_invisible"].as<int>(3);
            track_min_hits_ = config["track_min_hits"].as<int>(2);
            kf_q_pos_ = config["kf_q_pos"].as<float>(0.05f);
            kf_q_vel_ = config["kf_q_vel"].as<float>(0.1f);
            kf_r_pos_ = config["kf_r_pos"].as<float>(0.5f);
            std::cout << "[Tracker] 目标跟踪防抖滤波: " << (use_tracking_filter_ ? "启用" : "关闭") << std::endl;
        }

        use_patchwork_ground_segmentation_ =
            config["use_patchwork_ground_segmentation"].as<bool>(true);
        use_external_bounds_filter_ =
            config["use_external_bounds_filter"].as<bool>(false);
        use_internal_bounds_filter_ =
            config["use_internal_bounds_filter"].as<bool>(false);
        use_z_range_filter_ =
            config["use_z_range_filter"].as<bool>(false);
        use_prefilter_voxel_ =
            config["use_prefilter_voxel"].as<bool>(false);
        use_detection_voxel_downsample_ =
            config["use_voxel_downsample"].as<bool>(true);
        prefilter_voxel_leaf_size_ =
            config["prefilter_voxel_leaf_size"].as<float>(prefilter_voxel_leaf_size_);
        detection_voxel_leaf_size_ =
            config["voxel_leaf_size"].as<float>(detection_voxel_leaf_size_);
        z_filter_min_ = config["z_filter_min"].as<float>(z_filter_min_);
        z_filter_max_ = config["z_filter_max"].as<float>(z_filter_max_);

        if (config["external_bounds"]) {
            const auto bounds = config["external_bounds"];
            external_x_min_ = bounds["x_min"].as<float>(external_x_min_);
            external_x_max_ = bounds["x_max"].as<float>(external_x_max_);
            external_y_min_ = bounds["y_min"].as<float>(external_y_min_);
            external_y_max_ = bounds["y_max"].as<float>(external_y_max_);
            external_z_min_ = bounds["z_min"].as<float>(external_z_min_);
            external_z_max_ = bounds["z_max"].as<float>(external_z_max_);
        }

        if (config["internal_bounds"]) {
            const auto bounds = config["internal_bounds"];
            internal_x_min_ = bounds["x_min"].as<float>(internal_x_min_);
            internal_x_max_ = bounds["x_max"].as<float>(internal_x_max_);
            internal_y_min_ = bounds["y_min"].as<float>(internal_y_min_);
            internal_y_max_ = bounds["y_max"].as<float>(internal_y_max_);
            internal_z_min_ = bounds["z_min"].as<float>(internal_z_min_);
            internal_z_max_ = bounds["z_max"].as<float>(internal_z_max_);
        }

        std::cout << "[FastPath] patchwork_ground="
                  << (use_patchwork_ground_segmentation_ ? "on" : "off")
                  << ", external_bounds="
                  << (use_external_bounds_filter_ ? "on" : "off")
                  << ", internal_bounds="
                  << (use_internal_bounds_filter_ ? "on" : "off")
                  << ", z_range_filter="
                  << (use_z_range_filter_ ? "on" : "off")
                  << ", prefilter_voxel="
                  << (use_prefilter_voxel_ ? "on" : "off")
                  << ", detection_voxel="
                  << (use_detection_voxel_downsample_ ? "on" : "off")
                  << std::endl;
        std::cout << "[FastPath] prefilter_leaf=" << prefilter_voxel_leaf_size_
                  << ", detection_leaf=" << detection_voxel_leaf_size_
                  << ", z_range=[" << z_filter_min_ << ", " << z_filter_max_ << "]"
                  << std::endl;
        
        // ================= 1. 下发 PatchWork 参数 =================
        // 注意：用 config[xxx].as<type>(default_value) 可以在 yaml 缺项时给安全默认值。
        sensor_height_ = config["sensor_height"].as<double>(1.0);
        patchwork_->setSensorHeight(sensor_height_);

        patchwork_->setConfig(
            config["num_iter"].as<int>(3),
            config["num_lpr"].as<int>(20),
            config["num_min_pts"].as<int>(10),
            config["th_seeds"].as<double>(1.0),
            config["th_dist"].as<double>(0.5),
            config["uprightness_thr"].as<double>(0.95)
        );

        // 加载数组类型的阈值
        if (config["elevation_thr"] && config["flatness_thr"]) {
            patchwork_->setThresholds(
                config["elevation_thr"].as<std::vector<double>>(),
                config["flatness_thr"].as<std::vector<double>>()
            );
        }
        
        // ================= 【新增 2.1】下发 PatchWork 高阶结构参数 =================
        // 确保 YAML 中包含所有必需的结构数组，再进行下发。
        if (config["num_zone"] &&
            config["num_sectors_each_zone"] &&
            config["num_rings_each_zone"] &&
            config["min_ranges"] &&
            config["leaf_sizes"]) {
            
            patchwork_->setZoneConfig(
                config["num_zone"].as<int>(),
                config["num_sectors_each_zone"].as<std::vector<int>>(),
                config["num_rings_each_zone"].as<std::vector<int>>(),
                config["min_ranges"].as<std::vector<double>>(),
                config["min_range"].as<double>(0.4),   // 默认 0.4m
                config["max_range"].as<double>(60.0),  // 默认 60m
                config["leaf_sizes"].as<std::vector<double>>()
            );
        } else {
            std::cout << "[Warning] Missing PatchWork structural config in YAML, using defaults."
                      << std::endl;
        }

        // ================= 2. 下发 EuclideanCluster 参数 =================
        if (config["clusterTolerance"])
            euclidean_cluster_->setClusterTolerance(config["clusterTolerance"].as<double>());
            
        if (config["minClusterSize"])
            euclidean_cluster_->setMinClusterSize(config["minClusterSize"].as<int>());
            
        if (config["maxClusterSize"])
            euclidean_cluster_->setMaxClusterSize(config["maxClusterSize"].as<int>());
            
        if (config["use_multiple_thres"])
            euclidean_cluster_->setUseMultipleThres(config["use_multiple_thres"].as<bool>());

        // 加载多阈值聚类距离和范围数组
        if (config["clustering_distances"]) {
            euclidean_cluster_->setClusteringDistances(config["clustering_distances"].as<std::vector<double>>());
        }
        if (config["clustering_ranges"]) {
            euclidean_cluster_->setClusteringRanges(config["clustering_ranges"].as<std::vector<double>>());
        }

        std::cout << "[算法引擎] 恭喜！YAML 配置文件全链路加载打通！" << std::endl;
    } catch (const std::exception& e) {
        std::cerr << "Failed to load YAML, algorithm will continue with default parameters: "
                  << e.what() << std::endl;
    }
}

// 这是每次雷达来数据都会调用的主干函数。
std::vector<TrackedObstacle> LidarDetectionTrack::processCloud(
    const pcl::PointCloud<pcl::PointXYZI>::Ptr& in_cloud_ptr) {
    bool imu_attitude_compensation_applied = false;
    Eigen::Affine3f imu_attitude_compensation_transform = Eigen::Affine3f::Identity();
    Eigen::Affine3f imu_attitude_compensation_inverse = Eigen::Affine3f::Identity();
    
    // =========================================================
    // [新增] 0. 基于时序索引的点云运动畸变补偿 (Deskewing)
    // 必须在任何 Filter 或 Downsample 之前执行。
    // =========================================================
    if (use_motion_deskewing_) {
        const auto inertial_data = mdc::planning_base_copy::g_inertialDataManager.GetDataSnapshot();
        const bool has_body_velocity = HasValidFlag(
            inertial_data.data_valid,
            mdc::planning_base_copy::DATA_VALID_BODY_VELOCITY);
        const bool has_gyro = HasValidFlag(
            inertial_data.data_valid,
            mdc::planning_base_copy::DATA_VALID_GYRO);

        Eigen::Vector3f linear_velocity_body_origin = Eigen::Vector3f::Zero();
        if (has_body_velocity) {
            linear_velocity_body_origin = Eigen::Vector3f(
                inertial_data.velocity_body_x,
                inertial_data.velocity_body_y,
                inertial_data.velocity_body_z);
        }

        if (has_body_velocity && has_gyro) {
            const Eigen::Matrix3f R_body_lidar = lidar_extrinsic_.R_body_lidar.cast<float>();
            const Eigen::Matrix3f R_lidar_body = R_body_lidar.transpose();
            const Eigen::Vector3f lidar_offset_body = lidar_extrinsic_.t_body_lidar.cast<float>();

            const Eigen::Vector3f angular_velocity_body(
                inertial_data.gyro_x,
                inertial_data.gyro_y,
                inertial_data.gyro_z);

            bool deskew_input_valid = true;
            std::string deskew_invalid_reason;
            if (!IsFiniteVector3f(angular_velocity_body) || !IsFiniteVector3f(linear_velocity_body_origin)) {
                deskew_input_valid = false;
                deskew_invalid_reason = "non-finite motion data";
            } else if (linear_velocity_body_origin.norm() > deskew_max_body_speed_mps_) {
                deskew_input_valid = false;
                deskew_invalid_reason = "body speed exceeds limit";
            } else if (angular_velocity_body.cwiseAbs().maxCoeff() > deskew_max_gyro_radps_) {
                deskew_input_valid = false;
                deskew_invalid_reason = "gyro exceeds limit";
            } else if ((linear_velocity_body_origin.norm() * lidar_frame_duration_) > deskew_max_translation_per_frame_m_) {
                deskew_input_valid = false;
                deskew_invalid_reason = "per-frame translation exceeds limit";
            } else if ((angular_velocity_body.norm() * lidar_frame_duration_) > deskew_max_rotation_per_frame_rad_) {
                deskew_input_valid = false;
                deskew_invalid_reason = "per-frame rotation exceeds limit";
            } else if (last_valid_deskew_motion_) {
                const float body_speed_jump =
                    (linear_velocity_body_origin - last_valid_body_velocity_).norm();
                const float gyro_jump =
                    (angular_velocity_body - last_valid_body_gyro_).norm();
                if (body_speed_jump > deskew_max_body_speed_jump_mps_) {
                    deskew_input_valid = false;
                    deskew_invalid_reason = "body speed jump exceeds limit";
                } else if (gyro_jump > deskew_max_gyro_jump_radps_) {
                    deskew_input_valid = false;
                    deskew_invalid_reason = "gyro jump exceeds limit";
                }
            }

            bool allow_deskew_apply = false;
            if (!deskew_input_valid) {
                ++deskew_consecutive_invalid_frames_;
                deskew_consecutive_valid_frames_ = 0;
                if (!deskew_fault_latched_ &&
                    deskew_consecutive_invalid_frames_ >= deskew_fault_trip_frames_) {
                    deskew_fault_latched_ = true;
                    std::cout << "[Deskewing] fault latched after "
                              << deskew_consecutive_invalid_frames_
                              << " consecutive invalid frames" << std::endl;
                }

                static int deskew_guard_log_count = 0;
                if (deskew_guard_log_count < 20) {
                    std::cout << "[Deskewing] guarded skip: " << deskew_invalid_reason
                              << ", body_vel=("
                              << linear_velocity_body_origin.x() << ", "
                              << linear_velocity_body_origin.y() << ", "
                              << linear_velocity_body_origin.z() << ")"
                              << ", gyro=("
                              << inertial_data.gyro_x << ", "
                              << inertial_data.gyro_y << ", "
                              << inertial_data.gyro_z << ")"
                              << std::endl;
                    ++deskew_guard_log_count;
                }
            } else {
                deskew_consecutive_invalid_frames_ = 0;
                ++deskew_consecutive_valid_frames_;

                if (deskew_fault_latched_) {
                    if (deskew_consecutive_valid_frames_ >= deskew_fault_recover_frames_) {
                        deskew_fault_latched_ = false;
                        std::cout << "[Deskewing] fault cleared after "
                                  << deskew_consecutive_valid_frames_
                                  << " consecutive valid frames" << std::endl;
                    } else {
                        static int deskew_fuse_hold_log_count = 0;
                        if (deskew_fuse_hold_log_count < 20) {
                            std::cout << "[Deskewing] fused hold: waiting for recovery, valid_count="
                                      << deskew_consecutive_valid_frames_ << "/"
                                      << deskew_fault_recover_frames_ << std::endl;
                            ++deskew_fuse_hold_log_count;
                        }
                    }
                }

                allow_deskew_apply = !deskew_fault_latched_;
            }

            if (allow_deskew_apply) {
                last_valid_body_velocity_ = linear_velocity_body_origin;
                last_valid_body_gyro_ = angular_velocity_body;
                last_valid_deskew_motion_ = true;

                // 用机体系速度和杆臂项估算 LiDAR 原点瞬时速度，再旋到 LiDAR 系做补偿。
                const Eigen::Vector3f linear_velocity_lidar = R_lidar_body *
                    (linear_velocity_body_origin + angular_velocity_body.cross(lidar_offset_body));
                const Eigen::Vector3f angular_velocity_lidar = R_lidar_body * angular_velocity_body;

                const int num_points = static_cast<int>(in_cloud_ptr->points.size());
                if (num_points > 0) {
                    for (int i = 0; i < num_points; ++i) {
                        auto& pt = in_cloud_ptr->points[i];

                        // 当前仍采用“点序号约等于采样时刻”的近似，不依赖每点真实 timestamp。
                        const float time_ratio =
                            1.0f - static_cast<float>(i) / static_cast<float>(num_points);
                        const float dt = lidar_frame_duration_ * time_ratio;

                        const Eigen::Matrix3f delta_rotation =
                            RotationFromAngularDelta(angular_velocity_lidar * dt);
                        const Eigen::Vector3f delta_translation = linear_velocity_lidar * dt;

                        Eigen::Vector3f p_vec(pt.x, pt.y, pt.z);

                        // 统一到“帧末”坐标系，使用传感器相对运动的逆变换。
                        p_vec = delta_rotation.transpose() * (p_vec - delta_translation);

                        pt.x = p_vec.x();
                        pt.y = p_vec.y();
                        pt.z = p_vec.z();
                    }
                }

                static int deskew_log_count = 0;
                if (deskew_log_count < 10) {
                    std::cout << "[Deskewing] using body_vel=("
                              << linear_velocity_body_origin.x() << ", "
                              << linear_velocity_body_origin.y() << ", "
                              << linear_velocity_body_origin.z() << ") m/s, gyro=("
                              << inertial_data.gyro_x << ", "
                              << inertial_data.gyro_y << ", "
                              << inertial_data.gyro_z << ") rad/s"
                              << std::endl;
                    ++deskew_log_count;
                }
            }
        } else {
            static int deskew_skip_log_count = 0;
            if (deskew_skip_log_count < 20) {
                std::cout << "[Deskewing] skipped: body velocity or gyro not valid, data_valid=0x"
                          << std::hex << static_cast<int>(inertial_data.data_valid) << std::dec
                          << ", body_valid=" << has_body_velocity
                          << ", gyro_valid=" << has_gyro
                          << std::endl;
                ++deskew_skip_log_count;
            }
        }
    }

    // =========================================================
    // [新增] 1. 无人机机体 3D 盲区剔除 (Ego-Body Filtering)
    // =========================================================
    if (use_ego_body_filter_) {
        pcl::CropBox<pcl::PointXYZI> crop_box_filter;
        // 设定机体 3D 包围盒边界
        crop_box_filter.setMin(Eigen::Vector4f(ego_x_min_, ego_y_min_, ego_z_min_, 1.0f));
        crop_box_filter.setMax(Eigen::Vector4f(ego_x_max_, ego_y_max_, ego_z_max_, 1.0f));
        
        // 【关键数学逻辑】：设为 true 表示"剔除框内的点"，即保留框外的点
        crop_box_filter.setNegative(true); 
        
        crop_box_filter.setInputCloud(in_cloud_ptr);
        // 原位滤波，直接覆盖原指针中的数据，节省内存拷贝。
        crop_box_filter.filter(*in_cloud_ptr);
    }

    // =========================================================
    // [新增] 1.5 结合 IMU 姿态的点云重力对齐 (Attitude-Aware Derotation)
    // =========================================================
    if (use_imu_attitude_compensation_) {
        const auto inertial_data = mdc::planning_base_copy::g_inertialDataManager.GetDataSnapshot();
        const bool has_attitude = HasValidFlag(
            inertial_data.data_valid,
            mdc::planning_base_copy::DATA_VALID_ATTITUDE);

        if (has_attitude) {
            const float current_roll = inertial_data.roll;
            const float current_pitch = inertial_data.pitch;

            bool attitude_input_valid = true;
            std::string attitude_invalid_reason;
            if (!IsFiniteFloat(current_roll) || !IsFiniteFloat(current_pitch)) {
                attitude_input_valid = false;
                attitude_invalid_reason = "non-finite attitude";
            } else if (std::abs(current_roll) > attitude_max_abs_roll_rad_) {
                attitude_input_valid = false;
                attitude_invalid_reason = "roll exceeds limit";
            } else if (std::abs(current_pitch) > attitude_max_abs_pitch_rad_) {
                attitude_input_valid = false;
                attitude_invalid_reason = "pitch exceeds limit";
            } else if (last_valid_attitude_compensation_) {
                const float roll_delta = std::abs(current_roll - last_valid_roll_rad_);
                const float pitch_delta = std::abs(current_pitch - last_valid_pitch_rad_);
                if (roll_delta > attitude_max_delta_roll_rad_) {
                    attitude_input_valid = false;
                    attitude_invalid_reason = "roll jump exceeds limit";
                } else if (pitch_delta > attitude_max_delta_pitch_rad_) {
                    attitude_input_valid = false;
                    attitude_invalid_reason = "pitch jump exceeds limit";
                }
            }

            bool allow_attitude_compensation_apply = false;
            if (!attitude_input_valid) {
                ++attitude_consecutive_invalid_frames_;
                attitude_consecutive_valid_frames_ = 0;
                if (!attitude_fault_latched_ &&
                    attitude_consecutive_invalid_frames_ >= attitude_fault_trip_frames_) {
                    attitude_fault_latched_ = true;
                    std::cout << "[AttitudeComp] fault latched after "
                              << attitude_consecutive_invalid_frames_
                              << " consecutive invalid frames" << std::endl;
                }

                static int imu_comp_guard_log_count = 0;
                if (imu_comp_guard_log_count < 20) {
                    std::cout << "[AttitudeComp] guarded skip: " << attitude_invalid_reason
                              << ", roll=" << current_roll
                              << ", pitch=" << current_pitch
                              << std::endl;
                    ++imu_comp_guard_log_count;
                }
            } else {
                attitude_consecutive_invalid_frames_ = 0;
                ++attitude_consecutive_valid_frames_;

                if (attitude_fault_latched_) {
                    if (attitude_consecutive_valid_frames_ >= attitude_fault_recover_frames_) {
                        attitude_fault_latched_ = false;
                        std::cout << "[AttitudeComp] fault cleared after "
                                  << attitude_consecutive_valid_frames_
                                  << " consecutive valid frames" << std::endl;
                    } else {
                        static int imu_comp_fuse_hold_log_count = 0;
                        if (imu_comp_fuse_hold_log_count < 20) {
                            std::cout << "[AttitudeComp] fused hold: waiting for recovery, valid_count="
                                      << attitude_consecutive_valid_frames_ << "/"
                                      << attitude_fault_recover_frames_ << std::endl;
                            ++imu_comp_fuse_hold_log_count;
                        }
                    }
                }

                allow_attitude_compensation_apply = !attitude_fault_latched_;
            }

            if (allow_attitude_compensation_apply) {
                last_valid_roll_rad_ = current_roll;
                last_valid_pitch_rad_ = current_pitch;
                last_valid_attitude_compensation_ = true;

                const Eigen::Matrix3f R_body_lidar = lidar_extrinsic_.R_body_lidar.cast<float>();
                const Eigen::Matrix3f R_lidar_body = R_body_lidar.transpose();

                // 只消除 roll / pitch，保留 yaw，使地面分割看到近似重力对齐的点云。
                const Eigen::Matrix3f level_body =
                    (Eigen::AngleAxisf(-current_pitch, Eigen::Vector3f::UnitY()) *
                     Eigen::AngleAxisf(-current_roll, Eigen::Vector3f::UnitX())).toRotationMatrix();
                const Eigen::Matrix3f level_lidar = R_lidar_body * level_body * R_body_lidar;

                imu_attitude_compensation_transform.linear() = level_lidar;
                imu_attitude_compensation_inverse.linear() = level_lidar.transpose();

                pcl::transformPointCloud(
                    *in_cloud_ptr,
                    *in_cloud_ptr,
                    imu_attitude_compensation_transform);
                imu_attitude_compensation_applied = true;

                static int imu_comp_log_count = 0;
                if (imu_comp_log_count < 10) {
                    std::cout << "[AttitudeComp] using roll=" << current_roll
                              << ", pitch=" << current_pitch
                              << " rad" << std::endl;
                    ++imu_comp_log_count;
                }
            }
        } else {
            static int imu_comp_skip_log_count = 0;
            if (imu_comp_skip_log_count < 20) {
                std::cout << "[AttitudeComp] skipped: attitude not valid, data_valid=0x"
                          << std::hex << static_cast<int>(inertial_data.data_valid) << std::dec
                          << std::endl;
                ++imu_comp_skip_log_count;
            }
        }
    }

    // 1. 地面分割
    if (use_external_bounds_filter_) {
        pcl::CropBox<pcl::PointXYZI> external_bounds_filter;
        external_bounds_filter.setMin(
            Eigen::Vector4f(external_x_min_, external_y_min_, external_z_min_, 1.0f));
        external_bounds_filter.setMax(
            Eigen::Vector4f(external_x_max_, external_y_max_, external_z_max_, 1.0f));
        external_bounds_filter.setNegative(false);
        external_bounds_filter.setInputCloud(in_cloud_ptr);
        external_bounds_filter.filter(*in_cloud_ptr);
    }

    if (use_internal_bounds_filter_) {
        pcl::CropBox<pcl::PointXYZI> internal_bounds_filter;
        internal_bounds_filter.setMin(
            Eigen::Vector4f(internal_x_min_, internal_y_min_, internal_z_min_, 1.0f));
        internal_bounds_filter.setMax(
            Eigen::Vector4f(internal_x_max_, internal_y_max_, internal_z_max_, 1.0f));
        internal_bounds_filter.setNegative(true);
        internal_bounds_filter.setInputCloud(in_cloud_ptr);
        internal_bounds_filter.filter(*in_cloud_ptr);
    }

    if (use_z_range_filter_ && z_filter_min_ < z_filter_max_) {
        pcl::CropBox<pcl::PointXYZI> z_range_filter;
        z_range_filter.setMin(Eigen::Vector4f(-10000.0f, -10000.0f, z_filter_min_, 1.0f));
        z_range_filter.setMax(Eigen::Vector4f(10000.0f, 10000.0f, z_filter_max_, 1.0f));
        z_range_filter.setNegative(false);
        z_range_filter.setInputCloud(in_cloud_ptr);
        z_range_filter.filter(*in_cloud_ptr);
    }

    pcl::PointCloud<pcl::PointXYZI>::Ptr working_cloud = in_cloud_ptr;
    if (use_prefilter_voxel_ && prefilter_voxel_leaf_size_ > 1e-3f) {
        pcl::PointCloud<pcl::PointXYZI>::Ptr prefiltered_cloud(
            new pcl::PointCloud<pcl::PointXYZI>);
        pcl::VoxelGrid<pcl::PointXYZI> prefilter_vg;
        prefilter_vg.setInputCloud(working_cloud);
        prefilter_vg.setLeafSize(
            prefilter_voxel_leaf_size_,
            prefilter_voxel_leaf_size_,
            prefilter_voxel_leaf_size_);
        prefilter_vg.filter(*prefiltered_cloud);
        working_cloud = prefiltered_cloud;
    }

    pcl::PointCloud<pcl::PointXYZI>::Ptr ground_cloud(new pcl::PointCloud<pcl::PointXYZI>);
    pcl::PointCloud<pcl::PointXYZI>::Ptr nonground_cloud(new pcl::PointCloud<pcl::PointXYZI>);
    if (use_patchwork_ground_segmentation_) {
        patchwork_->estimate_ground(working_cloud, ground_cloud, nonground_cloud);
    } else {
        *nonground_cloud = *working_cloud;
    }

    if (imu_attitude_compensation_applied) {
        if (!ground_cloud->empty()) {
            pcl::transformPointCloud(
                *ground_cloud,
                *ground_cloud,
                imu_attitude_compensation_inverse);
        }
        if (!nonground_cloud->empty()) {
            pcl::transformPointCloud(
                *nonground_cloud,
                *nonground_cloud,
                imu_attitude_compensation_inverse);
        }
    }

    // 2. 体素下采�?(还原原版性能优化：对非地面点进行体素滤波)
    pcl::PointCloud<pcl::PointXYZI>::Ptr downsampled_noground_ptr(
        new pcl::PointCloud<pcl::PointXYZI>);
    if (use_detection_voxel_downsample_ && detection_voxel_leaf_size_ > 1e-3f) {
        pcl::VoxelGrid<pcl::PointXYZI> vg;
        vg.setInputCloud(nonground_cloud);
        vg.setLeafSize(
            detection_voxel_leaf_size_,
            detection_voxel_leaf_size_,
            detection_voxel_leaf_size_);
        vg.filter(*downsampled_noground_ptr);
    } else {
        *downsampled_noground_ptr = *nonground_cloud;
    }

    // 3. 欧式聚类
    pcl::PointCloud<pcl::PointXYZI>::Ptr outCloudPtr(new pcl::PointCloud<pcl::PointXYZI>);
    std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> clusters;
    euclidean_cluster_->segmentByDistance(downsampled_noground_ptr, outCloudPtr, clusters);

    // 4. 提取包围盒特征
    std::vector<ObjectCluster> out_obstacles;
    getBoundingBox(clusters, out_obstacles);
    latest_raw_clusters_ = out_obstacles;

    // =========================================================
    // [新增] 5. 多目标跟踪与卡尔曼滤波（消抖与速度估计）
    // =========================================================
    std::vector<TrackedObstacle> final_tracked_obstacles;

    if (!use_tracking_filter_) {
        // 如果不使用滤波，直接转换格式输出
        for (const auto& obs : out_obstacles) {
            TrackedObstacle to;
            to.id = 0;
            to.x = obs.bounding_box.pose_x; to.y = obs.bounding_box.pose_y; to.z = obs.bounding_box.pose_z;
            to.dx = obs.bounding_box.dim_x; to.dy = obs.bounding_box.dim_y; to.dz = obs.bounding_box.dim_z;
            to.vx = 0; to.vy = 0; to.vz = 0;
            to.yaw = obs.bounding_box.orientation_angle;
            to.type = obs.bounding_box.label;
            final_tracked_obstacles.push_back(to);
        }
        return final_tracked_obstacles;
    }

    // 计算时间间隔 dt
    uint64_t current_time_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    float dt = (last_timestamp_ms_ == 0) ? 0.1f : (current_time_ms - last_timestamp_ms_) / 1000.0f;
    last_timestamp_ms_ = current_time_ms;

    // A. 预测 (Prediction Step)
    Eigen::Matrix<float, 6, 6> F = Eigen::Matrix<float, 6, 6>::Identity();
    F(0, 3) = dt; F(1, 4) = dt; F(2, 5) = dt;
    
    Eigen::Matrix<float, 6, 6> Q = Eigen::Matrix<float, 6, 6>::Zero();
    Q(0,0)=kf_q_pos_; Q(1,1)=kf_q_pos_; Q(2,2)=kf_q_pos_;
    Q(3,3)=kf_q_vel_; Q(4,4)=kf_q_vel_; Q(5,5)=kf_q_vel_;

    for (auto& track : tracks_) {
        track.state = F * track.state;
        track.P = F * track.P * F.transpose() + Q;
        track.invisible_count++; // 预设未匹配，下面匹配到了会清零
    }

    // B. 数据关联（贪心最小距离匹配）
    std::vector<bool> matched_detections(out_obstacles.size(), false);
    for (auto& track : tracks_) {
        float min_dist = track_match_dist_thresh_;
        int best_match_idx = -1;

        for (size_t i = 0; i < out_obstacles.size(); ++i) {
            if (matched_detections[i]) continue;
            float dx = out_obstacles[i].bounding_box.pose_x - track.state(0);
            float dy = out_obstacles[i].bounding_box.pose_y - track.state(1);
            float dz = out_obstacles[i].bounding_box.pose_z - track.state(2);
            float dist = std::sqrt(dx*dx + dy*dy + dz*dz);

            if (dist < min_dist) {
                min_dist = dist;
                best_match_idx = i;
            }
        }

        // C. 更新 (Update Step)
        if (best_match_idx != -1) {
            matched_detections[best_match_idx] = true;
            track.invisible_count = 0;
            track.age++;

            Eigen::Matrix<float, 3, 6> H = Eigen::Matrix<float, 3, 6>::Zero();
            H(0,0)=1; H(1,1)=1; H(2,2)=1;
            
            Eigen::Matrix3f R = Eigen::Matrix3f::Identity() * kf_r_pos_;
            Eigen::Vector3f z_meas(
                out_obstacles[best_match_idx].bounding_box.pose_x,
                out_obstacles[best_match_idx].bounding_box.pose_y,
                out_obstacles[best_match_idx].bounding_box.pose_z
            );

            Eigen::Vector3f y_res = z_meas - H * track.state;
            Eigen::Matrix3f S = H * track.P * H.transpose() + R;
            Eigen::Matrix<float, 6, 3> K = track.P * H.transpose() * S.inverse();

            track.state = track.state + K * y_res;
            track.P = (Eigen::Matrix<float, 6, 6>::Identity() - K * H) * track.P;

            // 尺寸采用平滑滤波（0.2 新测量 + 0.8 历史值），防止框忽大忽小。
            track.dx = 0.8f * track.dx + 0.2f * out_obstacles[best_match_idx].bounding_box.dim_x;
            track.dy = 0.8f * track.dy + 0.2f * out_obstacles[best_match_idx].bounding_box.dim_y;
            track.dz = 0.8f * track.dz + 0.2f * out_obstacles[best_match_idx].bounding_box.dim_z;
            track.yaw = out_obstacles[best_match_idx].bounding_box.orientation_angle;
        }
    }

    // D. 生成新轨迹
    for (size_t i = 0; i < out_obstacles.size(); ++i) {
        if (!matched_detections[i]) {
            TrackBox new_track;
            new_track.id = next_track_id_++;
            new_track.state << out_obstacles[i].bounding_box.pose_x, 
                               out_obstacles[i].bounding_box.pose_y, 
                               out_obstacles[i].bounding_box.pose_z, 
                               0, 0, 0; // 初始速度
            new_track.P = Eigen::Matrix<float, 6, 6>::Identity();
            new_track.dx = out_obstacles[i].bounding_box.dim_x;
            new_track.dy = out_obstacles[i].bounding_box.dim_y;
            new_track.dz = out_obstacles[i].bounding_box.dim_z;
            new_track.yaw = out_obstacles[i].bounding_box.orientation_angle;
            new_track.age = 1;
            new_track.invisible_count = 0;
            tracks_.push_back(new_track);
        }
    }

    // E. 清理丢失轨迹并输出有效结果
    for (auto it = tracks_.begin(); it != tracks_.end();) {
        if (it->invisible_count > track_max_invisible_) {
            it = tracks_.erase(it);
        } else {
            // 只输出存活超过 min_hits 的目标
            if (it->age >= track_min_hits_ && it->invisible_count == 0) {
                TrackedObstacle to;
                to.id = it->id;
                to.x = it->state(0); to.y = it->state(1); to.z = it->state(2);
                to.vx = it->state(3); to.vy = it->state(4); to.vz = it->state(5);
                to.dx = it->dx; to.dy = it->dy; to.dz = it->dz;
                to.yaw = it->yaw;
                to.type = 0; 
                final_tracked_obstacles.push_back(to);
            }
            ++it;
        }
    }

    ConvertTrackedObstaclesToPlanningFrame(&final_tracked_obstacles);

    return final_tracked_obstacles; 
}
