#pragma once
#include <vector>
#include <memory>
#include <thread>
#include <future>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/kdtree/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>

class EuclideanCluster
{
public:
    EuclideanCluster();
    ~EuclideanCluster();

    // ========= 【新增】暴露给外部的参数更新接口 =========
    void setClusterTolerance(double tol) { clusterTolerance_ = tol; }
    void setMinClusterSize(double min_size) { minClusterSize_ = min_size; }
    void setMaxClusterSize(int max_size) { maxClusterSize_ = max_size; }
    void setUseMultipleThres(bool use) { use_multiple_thres_ = use; }
    void setClusteringDistances(const std::vector<double>& dists) { clustering_distances_ = dists; }
    void setClusteringRanges(const std::vector<double>& ranges) { clustering_ranges_ = ranges; }
    // ====================================================
    
    // 恢复按距离分段聚类接口
    void segmentByDistance(const pcl::PointCloud<pcl::PointXYZI>::Ptr in,
                           pcl::PointCloud<pcl::PointXYZI>::Ptr &outCloudPtr, 
                           std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> &points_vector);

private:
    void cluster_vector(const pcl::PointCloud<pcl::PointXYZI>::Ptr in, std::vector<pcl::PointIndices> &clusters);
    
    // 恢复多线程处理函数
    void clusterIndicesMultiThread(const pcl::PointCloud<pcl::PointXYZI>::Ptr in_cloud_ptr, double in_max_cluster_distance,
                                   std::shared_ptr<std::promise<std::vector<pcl::PointIndices>>> promiseObj);

    double clusterTolerance_;
    int minClusterSize_;
    int maxClusterSize_;
    
    bool use_multiple_thres_;
    std::vector<double> clustering_distances_;
    std::vector<double> clustering_ranges_;
};