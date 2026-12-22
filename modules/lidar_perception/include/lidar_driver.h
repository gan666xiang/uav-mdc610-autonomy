/**
 * @file lidar_driver.h
 * @brief LiDAR驱动抽象层
 * 封装rs_driver，提供统一接口
 */

#pragma once

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <functional>
#include <memory>
#include <string>
#include <stdexcept>
#include "common/safe_logger.h"
#include "config/lidar_config.h"

// 前向声明rs_driver类型，避免在头文件中暴露rs_driver API
namespace robosense {
namespace lidar {
    template<typename PointT>
    class LidarDriver;

    struct RSDriverParam;
    struct Error;
}
}

namespace lidar_obstacle_detection {
namespace core {

using PointT = pcl::PointXYZI;
using PointCloudT = pcl::PointCloud<PointT>;
using PointCloudPtr = typename PointCloudT::Ptr;

/**
 * @brief 点云回调函数类型
 */
using PointCloudCallback = std::function<void(PointCloudPtr)>;

/**
 * @brief 异常回调函数类型
 */
using ExceptionCallback = std::function<void(const std::string& error_msg)>;

/**
 * @brief LiDAR驱动抽象类
 * 封装底层驱动细节，提供统一的启动/停止接口
 */
class LidarDriverInterface {
public:
    virtual ~LidarDriverInterface() {}

    /**
     * @brief 初始化驱动
     */
    virtual bool initialize(const config::LidarDriverConfig& config) = 0;

    /**
     * @brief 启动驱动
     */
    virtual bool start() = 0;

    /**
     * @brief 停止驱动
     */
    virtual void stop() = 0;

    /**
     * @brief 注册点云回调
     */
    virtual void registerCallback(PointCloudCallback callback) = 0;

    /**
     * @brief 注册异常回调
     */
    virtual void registerExceptionCallback(ExceptionCallback callback) = 0;

    /**
     * @brief 检查驱动是否正在运行
     */
    virtual bool isRunning() const = 0;
};

/**
 * @brief RoboSense LiDAR驱动实现
 * 使用rs_driver库实现LidarDriverInterface
 */
class RoboSenseLidarDriver : public LidarDriverInterface {
public:
    RoboSenseLidarDriver();
    ~RoboSenseLidarDriver() override;

    // 禁止拷贝和移动
    RoboSenseLidarDriver(const RoboSenseLidarDriver&) = delete;
    RoboSenseLidarDriver& operator=(const RoboSenseLidarDriver&) = delete;
    RoboSenseLidarDriver(RoboSenseLidarDriver&&) = delete;
    RoboSenseLidarDriver& operator=(RoboSenseLidarDriver&&) = delete;

    /**
     * @brief 初始化驱动
     */
    bool initialize(const config::LidarDriverConfig& config) override;

    /**
     * @brief 启动驱动
     */
    bool start() override;

    /**
     * @brief 停止驱动
     */
    void stop() override;

    /**
     * @brief 注册点云回调
     */
    void registerCallback(PointCloudCallback callback) override;

    /**
     * @brief 注册异常回调
     */
    void registerExceptionCallback(ExceptionCallback callback) override;

    /**
     * @brief 检查驱动是否正在运行
     */
    bool isRunning() const override { return is_running_; }

private:
    // 内部回调函数（适配rs_driver接口）
    static PointCloudPtr internalGetCloudCallback(RoboSenseLidarDriver* driver);
    static void internalPclCallback(PointCloudPtr cloud, RoboSenseLidarDriver* driver);

    // rs_driver相关 - 使用Pimpl模式避免暴露rs_driver API
    class Impl;
    std::unique_ptr<Impl> pimpl_;

    // 回调函数
    PointCloudCallback cloud_callback_;
    ExceptionCallback exception_callback_;

    // 状态
    bool is_running_;
    bool initialized_;
};

/**
 * @brief LiDAR驱动工厂类
 * 用于创建不同类型的LiDAR驱动实例
 */
class LidarDriverFactory {
public:
    enum class DriverType {
        ROBOSENSE_M1,   // RoboSense M1
        ROBOSENSE_M2,   // RoboSense M2
        LIVOX,          // Livox系列
        VELODYNE        // Velodyne系列
    };

    /**
     * @brief 创建LiDAR驱动实例
     * @param type 驱动类型
     * @return 驱动接口指针
     */
    static std::unique_ptr<LidarDriverInterface> create(DriverType type);
};

} // namespace core
} // namespace lidar_obstacle_detection
