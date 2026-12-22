#include "bounding_box.h"
#include <cmath>

BoundingBox::BoundingBox() : validCluster_(false)
{
    pointCloud_ = pcl::PointCloud<pcl::PointXYZI>::Ptr(new pcl::PointCloud<pcl::PointXYZI>());
    
}

BoundingBox::~BoundingBox() {}

void BoundingBox::SetCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr in)
{
    pointCloud_ = in;
    if (pointCloud_->points.size() < 3)
    {
        validCluster_ = false;
        return;
    }

    // 手动计算极值与均值，还原原代码逻辑
    float min_x = std::numeric_limits<float>::max();
    float max_x = -std::numeric_limits<float>::max();
    float min_y = std::numeric_limits<float>::max();
    float max_y = -std::numeric_limits<float>::max();
    float min_z = std::numeric_limits<float>::max();
    float max_z = -std::numeric_limits<float>::max();
    float average_x = 0, average_y = 0, average_z = 0;
    centroid_.x = 0; centroid_.y = 0; centroid_.z = 0;

    for (size_t i = 0; i < in->points.size(); i++)
    {
        pcl::PointXYZI p = in->points[i];
        average_x += p.x; average_y += p.y; average_z += p.z;
        centroid_.x += p.x; centroid_.y += p.y; centroid_.z += p.z;

        if (p.x < min_x) min_x = p.x;
        if (p.y < min_y) min_y = p.y;
        if (p.z < min_z) min_z = p.z;
        if (p.x > max_x) max_x = p.x;
        if (p.y > max_y) max_y = p.y;
        if (p.z > max_z) max_z = p.z;
    }
    
    minPoint_.x = min_x; minPoint_.y = min_y; minPoint_.z = min_z;
    maxPoint_.x = max_x; maxPoint_.y = max_y; maxPoint_.z = max_z;

    centroid_.x /= in->points.size();
    centroid_.y /= in->points.size();
    centroid_.z /= in->points.size();
    averagePoint_.x = average_x / in->points.size();
    averagePoint_.y = average_y / in->points.size();
    averagePoint_.z = average_z / in->points.size();

    // 构建基础 AABB 包围盒中心与尺寸
    float length_ = maxPoint_.x - minPoint_.x;
    float width_ = maxPoint_.y - minPoint_.y;
    float height_ = maxPoint_.z - minPoint_.z;

    boundingBox_.pose_x = minPoint_.x + length_ / 2;
    boundingBox_.pose_y = minPoint_.y + width_ / 2;
    boundingBox_.pose_z = minPoint_.z + height_ / 2;
    boundingBox_.dim_x = std::abs(length_);
    boundingBox_.dim_y = std::abs(width_);
    boundingBox_.dim_z = std::abs(height_);
    boundingBox_.orientation_angle = 0.0; 
    boundingBox_.label = 0;
    boundingBox_.value = 0.0;

    // 计算 PCA 主成分
    pcl::PCA<pcl::PointXYZI> pca;
    pca.setInputCloud(pointCloud_);
    eigenVectors_ = pca.getEigenVectors();
    eigenValues_ = pca.getEigenValues();

    validCluster_ = true;
}

void BoundingBox::ComputePolygon()
{
    if (!validCluster_ || pointCloud_->empty()) return;

    // 获取 2D 投影点用于 OpenCV 计算
    std::vector<cv::Point2f> points2d;
    for (const auto& pt : pointCloud_->points) {
        points2d.push_back(cv::Point2f(pt.x, pt.y));
    }

    // OpenCV 求基础 2D 凸包 (极速且 MDC 完全支持)
    std::vector<cv::Point2f> hull_cv;
    if(!points2d.empty()) {
        cv::convexHull(points2d, hull_cv);
    }

    polygon_.clear();

    // 移除掉所有关于 is_large_object 和 PCL ConcaveHull 的判断
    // 统一将 OpenCV 计算出的 2D 凸包转换为 3D 多边形点集
    for (size_t i = 0; i < hull_cv.size(); i++) {
        pcl::PointXYZ point;
        point.x = hull_cv[i].x; 
        point.y = hull_cv[i].y; 
        point.z = minPoint_.z; // 保持在最低高度
        polygon_.push_back(point);
    }
}

CustomBoundingBox BoundingBox::GetBoundingBox() { return boundingBox_; }
std::vector<pcl::PointXYZ> BoundingBox::GetPolygon() { return polygon_; }

void getBoundingBox(const std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> &points_vector,
                    std::vector<ObjectCluster> &outClusters)
{
    outClusters.clear();
    for (size_t i = 0; i < points_vector.size(); ++i)
    {
        BoundingBoxPtr bbox(new BoundingBox());
        bbox->SetCloud(points_vector[i]);
        bbox->ComputePolygon();

        if (!bbox->validCluster_) continue;

        // 向外暴露独立的数据结构，解耦 autoware_msgs
        ObjectCluster cluster;
        cluster.bounding_box = bbox->GetBoundingBox();
        
        cluster.min_point.x = bbox->minPoint_.x; cluster.min_point.y = bbox->minPoint_.y; cluster.min_point.z = bbox->minPoint_.z;
        cluster.max_point.x = bbox->maxPoint_.x; cluster.max_point.y = bbox->maxPoint_.y; cluster.max_point.z = bbox->maxPoint_.z;
        
        cluster.centroid_point.x = bbox->centroid_.x; cluster.centroid_point.y = bbox->centroid_.y; cluster.centroid_point.z = bbox->centroid_.z;
        cluster.avg_point.x = bbox->averagePoint_.x; cluster.avg_point.y = bbox->averagePoint_.y; cluster.avg_point.z = bbox->averagePoint_.z;
        
        for(const auto& pt : bbox->GetPolygon()) {
            Point3D p; p.x = pt.x; p.y = pt.y; p.z = pt.z;
            cluster.convex_hull.push_back(p);
        }
        
        cluster.eigen_values = bbox->eigenValues_;
        cluster.eigen_vectors = bbox->eigenVectors_;
        cluster.cloud = points_vector[i];

        outClusters.push_back(cluster);
    }
}