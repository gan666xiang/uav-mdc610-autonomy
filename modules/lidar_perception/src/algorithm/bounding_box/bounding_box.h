#pragma once
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/common/common.h>
#include <pcl/common/centroid.h>
#include <pcl/common/pca.h>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <vector>
#include <memory>

// 纯 C++ 独立数据结构，代替 ROS 的 DetectedObject
struct CustomBoundingBox {
    float pose_x, pose_y, pose_z;
    float dim_x, dim_y, dim_z;
    float orientation_angle;
    int label;
    float value;
};

struct Point3D {
    float x, y, z;
};

struct ObjectCluster {
    CustomBoundingBox bounding_box;
    Point3D min_point;
    Point3D max_point;
    Point3D centroid_point;
    Point3D avg_point;
    std::vector<Point3D> convex_hull;
    Eigen::Vector3f eigen_values;
    Eigen::Matrix3f eigen_vectors;
    pcl::PointCloud<pcl::PointXYZI>::Ptr cloud;
};

class BoundingBox {
public:
    BoundingBox();
    ~BoundingBox();

    void SetCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr in);
    void ComputePolygon();
    CustomBoundingBox GetBoundingBox();
    std::vector<pcl::PointXYZ> GetPolygon();

    pcl::PointCloud<pcl::PointXYZI>::Ptr pointCloud_;
    bool validCluster_;
    pcl::PointXYZ minPoint_;
    pcl::PointXYZ maxPoint_;
    pcl::PointXYZ centroid_;
    pcl::PointXYZ averagePoint_;
    CustomBoundingBox boundingBox_;
    std::vector<pcl::PointXYZ> polygon_;
    Eigen::Matrix3f eigenVectors_;
    Eigen::Vector3f eigenValues_;

};

typedef std::shared_ptr<BoundingBox> BoundingBoxPtr;

void getBoundingBox(const std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> &points_vector,
                    std::vector<ObjectCluster> &outClusters);