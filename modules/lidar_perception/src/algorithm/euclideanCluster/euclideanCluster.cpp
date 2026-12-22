#include "euclideanCluster.h"

EuclideanCluster::EuclideanCluster()
{
    // 完全恢复 ROS 版的参数默认值，确保功能表现一致
    clusterTolerance_ = 0.3;
    minClusterSize_ = 10;
    maxClusterSize_ = 5000;
    use_multiple_thres_ = true;
    clustering_distances_ = {0.2, 0.3, 0.5, 0.7, 1.0};
    clustering_ranges_ = {10.0, 20.0, 30.0, 45.0};
}

EuclideanCluster::~EuclideanCluster() {}

void EuclideanCluster::cluster_vector(const pcl::PointCloud<pcl::PointXYZI>::Ptr in, std::vector<pcl::PointIndices> &clusters)
{
    if (in->empty()) return;
    pcl::search::KdTree<pcl::PointXYZI>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZI>);
    tree->setInputCloud(in);

    pcl::EuclideanClusterExtraction<pcl::PointXYZI> ec;
    ec.setClusterTolerance(clusterTolerance_); 
    ec.setMinClusterSize(minClusterSize_);     
    ec.setMaxClusterSize(maxClusterSize_);
    ec.setSearchMethod(tree);
    ec.setInputCloud(in);
    ec.extract(clusters);
}

void EuclideanCluster::segmentByDistance(const pcl::PointCloud<pcl::PointXYZI>::Ptr in,
                                         pcl::PointCloud<pcl::PointXYZI>::Ptr &outCloudPtr, 
                                         std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> &points_vector)
{
    if (in->empty()) return;
    
    std::vector<pcl::PointIndices> clusterIndices;
    if (!use_multiple_thres_)
    {
        cluster_vector(in, clusterIndices);
        for (auto it = clusterIndices.begin(); it != clusterIndices.end(); ++it)
        {
            pcl::PointCloud<pcl::PointXYZI>::Ptr temp_cluster(new pcl::PointCloud<pcl::PointXYZI>);
            pcl::copyPointCloud(*in, it->indices, *temp_cluster);
            *outCloudPtr += *temp_cluster;
            points_vector.push_back(temp_cluster);
        }
    }
    else
    {
        std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> cloud_segments_array(5);
        for (unsigned int i = 0; i < cloud_segments_array.size(); i++)
        {
            cloud_segments_array[i].reset(new pcl::PointCloud<pcl::PointXYZI>);
        }

        // 按距离划分点云
        for (unsigned int i = 0; i < in->points.size(); i++)
        {
            pcl::PointXYZI current_point = in->points[i];
            float origin_distance = sqrt(pow(current_point.x, 2) + pow(current_point.y, 2));

            if (origin_distance < clustering_ranges_[0]) {
                cloud_segments_array[0]->points.push_back(current_point);
            } else if (origin_distance < clustering_ranges_[1]) {
                cloud_segments_array[1]->points.push_back(current_point);
            } else if (origin_distance < clustering_ranges_[2]) {
                cloud_segments_array[2]->points.push_back(current_point);
            } else if (origin_distance < clustering_ranges_[3]) {
                cloud_segments_array[3]->points.push_back(current_point);
            } else {
                cloud_segments_array[4]->points.push_back(current_point);
            }
        }

        // 启动标准 C++ 多线程进行并发聚类
        std::vector<std::thread> thread_vec(cloud_segments_array.size());
        std::vector<std::shared_future<std::vector<pcl::PointIndices>>> futures;

        for (unsigned int i = 0; i < cloud_segments_array.size(); i++)
        {
            auto promiseObj = std::make_shared<std::promise<std::vector<pcl::PointIndices>>>();
            std::shared_future<std::vector<pcl::PointIndices>> futureObj = promiseObj->get_future();
            futures.push_back(futureObj); 
            thread_vec[i] = std::thread(&EuclideanCluster::clusterIndicesMultiThread, this, cloud_segments_array[i], std::ref(clustering_distances_[i]), promiseObj);
        }
        
        // 收集多线程结果合并
        for (unsigned int i = 0; i < cloud_segments_array.size(); i++)
        {
            clusterIndices = futures[i].get(); 
            for (size_t j = 0; j < clusterIndices.size(); j++)
            {
                pcl::PointCloud<pcl::PointXYZI>::Ptr temp_cluster(new pcl::PointCloud<pcl::PointXYZI>);
                pcl::copyPointCloud(*cloud_segments_array[i], clusterIndices[j], *temp_cluster);
                *outCloudPtr += *temp_cluster;
                points_vector.push_back(temp_cluster);
            }
        }
        for (size_t i = 0; i < thread_vec.size(); i++)
        {
            if(thread_vec[i].joinable()) thread_vec[i].join();
        }
    }
}

void EuclideanCluster::clusterIndicesMultiThread(const pcl::PointCloud<pcl::PointXYZI>::Ptr in_cloud_ptr, double in_max_cluster_distance,
                                                std::shared_ptr<std::promise<std::vector<pcl::PointIndices>>> promiseObj)
{
    std::vector<pcl::PointIndices> indices;
    if (in_cloud_ptr->empty()) {
        promiseObj->set_value(indices);
        return;
    }
    
    pcl::search::KdTree<pcl::PointXYZI>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZI>);
    tree->setInputCloud(in_cloud_ptr);

    pcl::EuclideanClusterExtraction<pcl::PointXYZI> ec;
    ec.setClusterTolerance(in_max_cluster_distance); 
    ec.setMinClusterSize(minClusterSize_);          
    ec.setMaxClusterSize(maxClusterSize_);
    ec.setSearchMethod(tree);
    ec.setInputCloud(in_cloud_ptr);
    ec.extract(indices);

    promiseObj->set_value(indices);
}