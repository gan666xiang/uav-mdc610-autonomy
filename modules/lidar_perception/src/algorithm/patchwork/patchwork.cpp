#include "patchwork.h"
#include <pcl/common/centroid.h>

PatchWork::PatchWork() {  
    // 纯 C++ 参数初始化，替代原有的 ROS nh.param
    sensor_height_ = 0.4;
    verbose_ = false;
    num_iter_ = 3;
    num_lpr_ = 20;
    num_min_pts_ = 10;
    th_seeds_ = 0.6;
    th_dist_ = 0.125;
    max_range_ = 60.0;
    min_range_ = 1.0;
    uprightness_thr_ = 0.7;
    adaptive_seed_selection_margin_ = -1.3;
    using_global_thr_ = false;
    global_elevation_thr_ = -0.3;
    num_zones_ = 4;
    num_sectors_each_zone_ = {16, 32, 48, 56};
    num_rings_each_zone_ = {4, 6, 6, 8};
    min_ranges_ = {12.0, 24.0, 40.0, 60.0};
    elevation_thr_ = {-0.2, -0.2, -0.2, -0.2};
    flatness_thr_ = {0.000125, 0.000125, 0.000185, 0.000185};
    leaf_sizes_ = {0.2, 0.3, 0.5, 0.8};

    if (using_global_thr_) {
        std::cout << "[WARNING] Global elevation threshold is turned on: " << global_elevation_thr_ << std::endl;
    }

    // It equals to elevation_thr_.size()/flatness_thr_.size();
    num_rings_of_interest_ = elevation_thr_.size();

    revert_pc.reserve(3000);
    ground_pc_.reserve(3000);
    non_ground_pc_.reserve(3000);
    regionwise_ground_.reserve(3000);
    regionwise_nonground_.reserve(3000);

    min_range_z1_ = min_ranges_[0];
    min_range_z2_ = min_ranges_[1];
    min_range_z3_ = min_ranges_[2];
    min_range_z4_ = min_ranges_[3];

    min_range_sq_ = min_range_ * min_range_;
    max_range_sq_ = max_range_ * max_range_;

    min_range_z1_sq_ = min_range_z1_ * min_range_z1_;
    min_range_z2_sq_ = min_range_z2_ * min_range_z2_;
    min_range_z3_sq_ = min_range_z3_ * min_range_z3_;
    min_range_z4_sq_ = min_range_z4_ * min_range_z4_;

    ring_sizes_   = {(min_range_z1_ - min_range_) / num_rings_each_zone_.at(0),
                        (min_range_z2_ - min_range_z1_) / num_rings_each_zone_.at(1),
                        (min_range_z3_ - min_range_z2_) / num_rings_each_zone_.at(2),
                        (min_range_z4_ - min_range_z3_) / num_rings_each_zone_.at(3)};
    sector_sizes_ = {2 * M_PI / num_sectors_each_zone_.at(0), 2 * M_PI / num_sectors_each_zone_.at(1),
                        2 * M_PI / num_sectors_each_zone_.at(2),
                        2 * M_PI / num_sectors_each_zone_.at(3)};

    for (int iter = 0; iter < num_zones_; ++iter) {
        Zone z;
        initialize_zone(z, num_sectors_each_zone_.at(iter), num_rings_each_zone_.at(iter));
        ConcentricZoneModel_.push_back(z);
    }
}

PatchWork::~PatchWork(){}    

void PatchWork::clip_cloud_roi(const pcl::PointCloud<pcl::PointXYZI>::Ptr in_cloud,
                                  pcl::PointCloud<pcl::PointXYZI>::Ptr out_cloud,
                                  const float clip_x_min, const float clip_x_max,
                                  const float clip_y_min, const float clip_y_max,
                                  const float clip_z_min, const float clip_z_max, const double in_dist)
{
  out_cloud->points.clear();
  for (unsigned int i = 0; i < in_cloud->points.size(); i++)
  {
    if (in_cloud->points[i].x >= clip_x_min && in_cloud->points[i].x <= clip_x_max &&
        in_cloud->points[i].y >= clip_y_min && in_cloud->points[i].y <= clip_y_max &&
        in_cloud->points[i].z >= clip_z_min && in_cloud->points[i].z <= clip_z_max &&
        sqrt(pow(in_cloud->points[i].x, 2) + pow(in_cloud->points[i].y, 2)) > in_dist)
    {
      out_cloud->points.push_back(in_cloud->points[i]);
    }
  }
}

void PatchWork::groundfilter(const pcl::PointCloud<pcl::PointXYZI>::Ptr &in_cloud,
                                  pcl::PointCloud<pcl::PointXYZI>::Ptr &out_ground_points,
                                  pcl::PointCloud<pcl::PointXYZI>::Ptr &out_groundless_points,
                                  float threshold, float floor_max_angle)
{ 
  pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
  pcl::PointIndices::Ptr idx(new pcl::PointIndices);

  pcl::SACSegmentation<pcl::PointXYZI> seg;
  seg.setOptimizeCoefficients(true);
  seg.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);
  seg.setMethodType(pcl::SAC_RANSAC);
  seg.setDistanceThreshold(threshold);
  seg.setMaxIterations(100);
  seg.setAxis(Eigen::Vector3f(0, 0, 1));
  seg.setEpsAngle(floor_max_angle);

  seg.setInputCloud(in_cloud);
  seg.segment(*idx, *coefficients);

  pcl::ExtractIndices<pcl::PointXYZI> extract;
  extract.setInputCloud(in_cloud);
  extract.setIndices(idx);
  extract.setNegative(false);
  extract.filter(*out_ground_points);

  extract.setNegative(true);
  extract.filter(*out_groundless_points);  
}

void PatchWork::ransac_filter(pcl::PointCloud<pcl::PointXYZI>::Ptr &in_cloud,
                                  pcl::PointCloud<pcl::PointXYZI>::Ptr &out_ground,
                                  pcl::PointCloud<pcl::PointXYZI>::Ptr &out_unground,
                                  float threshold)
{
  pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
  pcl::PointIndices::Ptr idx(new pcl::PointIndices);

  pcl::SACSegmentation<pcl::PointXYZI> seg;
  seg.setOptimizeCoefficients(true);
  seg.setModelType(pcl::SACMODEL_PLANE);
  seg.setMethodType(pcl::SAC_RANSAC);
  seg.setDistanceThreshold(threshold);
  seg.setInputCloud(in_cloud);
  seg.segment(*idx, *coefficients);

  pcl::ExtractIndices<pcl::PointXYZI> extract;
  extract.setInputCloud(in_cloud);
  extract.setIndices(idx);
  extract.setNegative(false);
  extract.filter(*out_ground);
  extract.setNegative(true);
  extract.filter(*out_unground);
}

void PatchWork::extract_initial_seeds_(
        const int zone_idx, const pcl::PointCloud<pcl::PointXYZI> &p_sorted,
        pcl::PointCloud<pcl::PointXYZI> &init_seeds) {
    init_seeds.points.clear();

    double sum = 0;
    int    cnt = 0;
    int init_idx = 0;

    static double lowest_h_margin_in_close_zone = (sensor_height_ == 0.0)? -0.1 : adaptive_seed_selection_margin_ * sensor_height_;
    if (zone_idx == 0) {
        for (size_t i = 0; i < p_sorted.points.size(); i++) {
            if (p_sorted.points[i].z < lowest_h_margin_in_close_zone) {
                ++init_idx;
            } else {
                break;
            }
        }
    }

    for (size_t i = init_idx; i < p_sorted.points.size() && cnt < num_lpr_; i++) {
        sum += p_sorted.points[i].z;
        cnt++;
    }
    double lpr_height = cnt != 0 ? sum / cnt : 0;

    for (size_t i = 0; i < p_sorted.points.size(); i++) {
        if (p_sorted.points[i].z < lpr_height + th_seeds_) {
            init_seeds.points.push_back(p_sorted.points[i]);
        }
    }
}

void PatchWork::estimate_plane_(const pcl::PointCloud<pcl::PointXYZI> &ground) {
    pcl::computeMeanAndCovarianceMatrix(ground, cov_, pc_mean_);
    Eigen::JacobiSVD<Eigen::MatrixXf> svd(cov_, Eigen::DecompositionOptions::ComputeFullU);
    singular_values_ = svd.singularValues();

    normal_ = (svd.matrixU().col(2));
    Eigen::Vector3f seeds_mean = pc_mean_.head<3>();

    d_ = -(normal_.transpose() * seeds_mean)(0, 0);
    th_dist_d_ = th_dist_ - d_;
}

void PatchWork::initialize_zone(Zone &z, int num_sectors, int num_rings)
{
    z.clear();
    pcl::PointCloud<pcl::PointXYZI> cloud;
    cloud.reserve(1000);
    Ring     ring;
    for (size_t i = 0; i < num_sectors; i++) {
        ring.emplace_back(cloud);
    }
    for (size_t j = 0; j < num_rings; j++) {
        z.emplace_back(ring);
    }
}

void PatchWork::flush_patches_in_zone(Zone &patches, int num_sectors, int num_rings)
{
  for (size_t i = 0; i < num_sectors; i++)
  {
    for (size_t j = 0; j < num_rings; j++)
    {
      if(!patches[j][i].points.empty()) patches[j][i].points.clear();
    }
  }
}

double PatchWork::xy2theta(const double &x, const double &y) { 
    if (y >= 0) {
        return atan2(y, x);
    } else {
        return 2 * M_PI + atan2(y, x);
    }
}

template<typename PointT> bool point_z_cmp(PointT a, PointT b)
{
  return a.z < b.z;
}

void PatchWork::pc2czm(const pcl::PointCloud<pcl::PointXYZI> &src, std::vector<Zone> &czm) {
    pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_zones[num_zones_];
    for (int i=0; i<num_zones_; ++i) {
        cloud_zones[i].reset(new pcl::PointCloud<pcl::PointXYZI>);
    }

    for (auto const &pt : src.points) {
        double r_squared = pow(pt.x , 2) + pow(pt.y, 2);

        if ((r_squared <= max_range_sq_) && (r_squared > min_range_sq_)) {
            if (r_squared < min_range_z1_sq_) { 
                cloud_zones[0]->points.emplace_back(pt);
            } else if (r_squared < min_range_z2_sq_) { 
                cloud_zones[1]->points.emplace_back(pt);
            } else if (r_squared < min_range_z3_sq_) { 
                cloud_zones[2]->points.emplace_back(pt);
            } else { 
                cloud_zones[3]->points.emplace_back(pt);
            }
        }
    }

    pcl::VoxelGrid<pcl::PointXYZI> voxel_filter;
    pcl::PointCloud<pcl::PointXYZI> filtered_cloud;
    for (int i=0; i<num_zones_; ++i) {
        if (cloud_zones[i]->points.empty()) continue;
        
        voxel_filter.setInputCloud(cloud_zones[i]);
        voxel_filter.setLeafSize(leaf_sizes_[i], leaf_sizes_[i], leaf_sizes_[i]);
        voxel_filter.filter(*(cloud_zones[i])); 
    }

    for (int i=0; i<num_zones_; ++i) {
        if (cloud_zones[i]->points.empty()) continue;

        for (auto const &pt : cloud_zones[i]->points) {
            int ring_idx = 0, sector_idx = 0;
            
            double r = sqrt(pow(pt.x, 2) + pow(pt.y, 2));
            double theta = xy2theta(pt.x, pt.y);

            switch(i) {
                case 0:
                    ring_idx   = std::min(static_cast<int>(((r - min_range_) / ring_sizes_[0])), num_rings_each_zone_[0] - 1);
                    sector_idx = std::min(static_cast<int>((theta / sector_sizes_[0])), num_sectors_each_zone_[0] - 1);
                    break;
                case 1:
                    ring_idx   = std::min(static_cast<int>(((r - min_range_z1_) / ring_sizes_[1])), num_rings_each_zone_[1] - 1);
                    sector_idx = std::min(static_cast<int>((theta / sector_sizes_[1])), num_sectors_each_zone_[1] - 1);
                    break;
                case 2:
                    ring_idx   = std::min(static_cast<int>(((r - min_range_z2_) / ring_sizes_[2])), num_rings_each_zone_[2] - 1);
                    sector_idx = std::min(static_cast<int>((theta / sector_sizes_[2])), num_sectors_each_zone_[2] - 1);
                    break;
                case 3:
                    ring_idx   = std::min(static_cast<int>(((r - min_range_z3_) / ring_sizes_[3])), num_rings_each_zone_[3] - 1);
                    sector_idx = std::min(static_cast<int>((theta / sector_sizes_[3])), num_sectors_each_zone_[3] - 1);
                    break;
            }
            
            if (ring_idx < 0 || sector_idx < 0) continue; 
            
            czm[i][ring_idx][sector_idx].points.emplace_back(pt);
        }
    }
}

void PatchWork::extract_piecewiseground(
        const int zone_idx, const pcl::PointCloud<pcl::PointXYZI> &src,
        pcl::PointCloud<pcl::PointXYZI> &dst,
        pcl::PointCloud<pcl::PointXYZI> &non_ground_dst) {
    if (!ground_pc_.empty()) ground_pc_.clear();
    if (!dst.empty()) dst.clear();
    if (!non_ground_dst.empty()) non_ground_dst.clear();

    extract_initial_seeds_(zone_idx, src, ground_pc_);
    for (int i = 0; i < num_iter_; i++) {
        estimate_plane_(ground_pc_);
        ground_pc_.clear();

        for (size_t r = 0;r<src.points.size(); r++){
            const auto& p = src.points[r];
            double distance = p.x * normal_(0) + p.y * normal_(1) + p.z * normal_(2);

            if (i < num_iter_ - 1) {
                if (distance < th_dist_d_) { 
                    ground_pc_.points.push_back(p);
                    }
            } 
            else { 
                if (distance < th_dist_d_) {
                    dst.points.push_back(p);
                    } 
                else {
                    non_ground_dst.push_back(p);
                    }
            }   
        }
    }   
}

void PatchWork::estimate_ground(
        const pcl::PointCloud<pcl::PointXYZI>::Ptr &cloud_in,
        pcl::PointCloud<pcl::PointXYZI>::Ptr &ground_cloud,
        pcl::PointCloud<pcl::PointXYZI>::Ptr &non_ground_cloud)
{
    pcl::PointCloud<pcl::PointXYZI> laserCloudIn;
    laserCloudIn = *cloud_in;

    for (int k = 0; k < num_zones_; ++k) {
        flush_patches_in_zone(ConcentricZoneModel_[k], num_sectors_each_zone_[k], num_rings_each_zone_[k]);
    }
    pc2czm(laserCloudIn, ConcentricZoneModel_);
    pcl::PointCloud<pcl::PointXYZI> cloud_nonground;
    pcl::PointCloud<pcl::PointXYZI> cloud_out;

    cloud_out.clear();
    cloud_nonground.clear();
    revert_pc.clear();
    reject_pc.clear();

    int concentric_idx = 0;
    for (int k = 0; k < num_zones_; ++k) {
        auto zone = ConcentricZoneModel_[k];
        for (uint16_t ring_idx = 0; ring_idx < num_rings_each_zone_[k]; ++ring_idx) {
            for (uint16_t sector_idx = 0; sector_idx < num_sectors_each_zone_[k]; ++sector_idx) {
                if (zone[ring_idx][sector_idx].points.size() > (size_t)num_min_pts_) {
                    extract_piecewiseground(k, zone[ring_idx][sector_idx], regionwise_ground_, regionwise_nonground_);

                    const double ground_z_vec = abs(normal_(2, 0));
                    const double ground_z_elevation = pc_mean_(2, 0);
                    const double surface_variable   =
                                         singular_values_.minCoeff() /
                                         (singular_values_(0) + singular_values_(1) + singular_values_(2));
                    if (ground_z_vec < uprightness_thr_) {
                        cloud_nonground += regionwise_ground_;
                        cloud_nonground += regionwise_nonground_;
                    } else { 
                        if (concentric_idx < num_rings_of_interest_) {
                            if (ground_z_elevation > elevation_thr_[ring_idx + 2 * k]) {
                                if (flatness_thr_[ring_idx + 2 * k] > surface_variable) {
                                    cloud_out += regionwise_ground_;
                                    cloud_nonground += regionwise_nonground_;
                                } else {
                                    if (verbose_) {
                                        reject_pc += regionwise_ground_;
                                    }
                                    cloud_nonground += regionwise_ground_;
                                    cloud_nonground += regionwise_nonground_;
                                }
                            } else {
                                cloud_out += regionwise_ground_;
                                cloud_nonground += regionwise_nonground_;
                            }
                        } else {
                            if (using_global_thr_ && (ground_z_elevation > global_elevation_thr_)) {
                                std::cout << "\033[1;33m[Global elevation] " << ground_z_elevation << " > " << global_elevation_thr_
                                     << "\033[0m" << std::endl;
                                cloud_nonground += regionwise_ground_;
                                cloud_nonground += regionwise_nonground_;
                            } else {
                                cloud_out += regionwise_ground_;
                                cloud_nonground += regionwise_nonground_;
                            }
                        }
                    }
                }
            }
            ++concentric_idx;
        }
    }
    *ground_cloud = cloud_out;
    *non_ground_cloud = cloud_nonground;
}

void PatchWork::setZoneConfig(int num_zones,
                              const std::vector<int>& num_sectors_each_zone,
                              const std::vector<int>& num_rings_each_zone,
                              const std::vector<double>& min_ranges,
                              double min_range,
                              double max_range,
                              const std::vector<double>& leaf_sizes) {
    // 1. 基础参数覆写
    num_zones_ = num_zones;
    num_sectors_each_zone_ = num_sectors_each_zone;
    num_rings_each_zone_ = num_rings_each_zone;
    min_ranges_ = min_ranges;
    min_range_ = min_range;
    max_range_ = max_range;
    leaf_sizes_ = leaf_sizes;

    // 2. 重新计算距离相关的平方值 (用于极速过滤)
    min_range_sq_ = min_range_ * min_range_;
    max_range_sq_ = max_range_ * max_range_;

    if (min_ranges_.size() >= 4) {
        min_range_z1_ = min_ranges_[0];
        min_range_z2_ = min_ranges_[1];
        min_range_z3_ = min_ranges_[2];
        min_range_z4_ = min_ranges_[3];

        min_range_z1_sq_ = min_range_z1_ * min_range_z1_;
        min_range_z2_sq_ = min_range_z2_ * min_range_z2_;
        min_range_z3_sq_ = min_range_z3_ * min_range_z3_;
        min_range_z4_sq_ = min_range_z4_ * min_range_z4_;
    }

    // 3. 重新计算各个 Zone 的 ring 尺寸和 sector 角度
    if (num_rings_each_zone_.size() >= 4 && num_sectors_each_zone_.size() >= 4) {
        ring_sizes_   = {(min_range_z1_ - min_range_) / num_rings_each_zone_.at(0),
                         (min_range_z2_ - min_range_z1_) / num_rings_each_zone_.at(1),
                         (min_range_z3_ - min_range_z2_) / num_rings_each_zone_.at(2),
                         (min_range_z4_ - min_range_z3_) / num_rings_each_zone_.at(3)};
        
        sector_sizes_ = {2 * M_PI / num_sectors_each_zone_.at(0), 
                         2 * M_PI / num_sectors_each_zone_.at(1),
                         2 * M_PI / num_sectors_each_zone_.at(2),
                         2 * M_PI / num_sectors_each_zone_.at(3)};
    }

    // 4. 核心：清空并重新初始化同心圆模型 (CZM) 内存结构
    ConcentricZoneModel_.clear();
    for (int iter = 0; iter < num_zones_; ++iter) {
        Zone z;
        initialize_zone(z, num_sectors_each_zone_.at(iter), num_rings_each_zone_.at(iter));
        ConcentricZoneModel_.push_back(z);
    }
}
