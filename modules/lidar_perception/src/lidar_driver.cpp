/**
 * @file lidar_driver.cpp
 * @brief LiDAR驱动实现
 */

#include "lidar_driver.h"
#include <rs_driver/api/lidar_driver.hpp>
#include <rs_driver/driver/driver_param.hpp>
#include <stdexcept>
#include <sstream>

namespace lidar_obstacle_detection {
namespace core {

// Pimpl实现类
class RoboSenseLidarDriver::Impl {
public:
    std::unique_ptr<robosense::lidar::LidarDriver<PointCloudT>> driver_impl_;
    robosense::lidar::RSDriverParam driver_param_;
};

RoboSenseLidarDriver::RoboSenseLidarDriver()
    : is_running_(false), initialized_(false), pimpl_(std::make_unique<Impl>()) {
    pimpl_->driver_impl_ = std::make_unique<robosense::lidar::LidarDriver<PointCloudT>>();
}

RoboSenseLidarDriver::~RoboSenseLidarDriver() {
    if (is_running_) {
        stop();
    }
}

bool RoboSenseLidarDriver::initialize(const config::LidarDriverConfig& config) {
    try {
        LOG_INFO("[LiDAR Driver] Initializing driver...");

        // 配置驱动参数
        pimpl_->driver_param_.input_param.host_address = config.host_address;
        pimpl_->driver_param_.input_param.group_address = config.group_address;
        pimpl_->driver_param_.input_param.msop_port = config.msop_port;
        pimpl_->driver_param_.input_param.difop_port = config.difop_port;
        pimpl_->driver_param_.decoder_param.use_lidar_clock = config.use_lidar_clock;

        // 设置LiDAR类型
        if (config.lidar_type == "RSM1") {
            pimpl_->driver_param_.lidar_type = robosense::lidar::LidarType::RSM1;
        } else {
            LOG_ERROR("[LiDAR Driver] Unsupported LiDAR type: " + config.lidar_type);
            return false;
        }

        pimpl_->driver_param_.input_type = robosense::lidar::InputType::ONLINE_LIDAR;

        // 注册内部异常回调
        pimpl_->driver_impl_->regExceptionCallback([this](const robosense::lidar::Error& e) {
            if (exception_callback_) {
                exception_callback_(e.toString());
            } else {
                LOG_ERROR("[LiDAR Driver] Exception: " + e.toString());
            }
        });

        initialized_ = true;
        LOG_INFO("[LiDAR Driver] Driver initialized successfully");
        return true;

    } catch (const std::exception& e) {
        LOG_ERROR("[LiDAR Driver] Initialization failed: " + std::string(e.what()));
        initialized_ = false;
        return false;
    }
}

bool RoboSenseLidarDriver::start() {
    if (!initialized_) {
        LOG_ERROR("[LiDAR Driver] Cannot start: driver not initialized");
        return false;
    }

    try {
        // 注册点云回调
        auto get_callback = std::bind(internalGetCloudCallback, this);
        auto pcl_callback = std::bind(internalPclCallback, std::placeholders::_1, this);

        pimpl_->driver_impl_->regPointCloudCallback(get_callback, pcl_callback);
        LOG_INFO("[LiDAR Driver] Callbacks registered");

        // 初始化并启动驱动
        pimpl_->driver_impl_->init(pimpl_->driver_param_);
        pimpl_->driver_impl_->start();
        is_running_ = true;

        LOG_INFO("[LiDAR Driver] Driver started successfully");
        return true;

    } catch (const std::exception& e) {
        LOG_ERROR("[LiDAR Driver] Start failed: " + std::string(e.what()));
        is_running_ = false;
        return false;
    }
}

void RoboSenseLidarDriver::stop() {
    if (is_running_) {
        is_running_ = false;
        // rs_driver没有显式的stop方法，驱动析构时会自动停止
        LOG_INFO("[LiDAR Driver] Driver stopped");
    }
}

void RoboSenseLidarDriver::registerCallback(PointCloudCallback callback) {
    cloud_callback_ = std::move(callback);
}

void RoboSenseLidarDriver::registerExceptionCallback(ExceptionCallback callback) {
    exception_callback_ = std::move(callback);
}

// 内部回调实现
PointCloudPtr RoboSenseLidarDriver::internalGetCloudCallback(RoboSenseLidarDriver* driver) {
    // 返回空点云，实际点云在PclCallback中获取
    return std::make_shared<PointCloudT>();
}

void RoboSenseLidarDriver::internalPclCallback(PointCloudPtr cloud, RoboSenseLidarDriver* driver) {
    if (driver && driver->cloud_callback_) {
        driver->cloud_callback_(cloud);
    }
}

// LidarDriverFactory实现
std::unique_ptr<LidarDriverInterface> LidarDriverFactory::create(DriverType type) {
    switch (type) {
        case DriverType::ROBOSENSE_M1:
        case DriverType::ROBOSENSE_M2:
            return std::unique_ptr<LidarDriverInterface>(new RoboSenseLidarDriver());
        case DriverType::LIVOX:
            LOG_ERROR("[LiDAR Driver] Livox driver not implemented yet");
            return nullptr;
        case DriverType::VELODYNE:
            LOG_ERROR("[LiDAR Driver] Velodyne driver not implemented yet");
            return nullptr;
        default:
            LOG_ERROR("[LiDAR Driver] Unknown driver type");
            return nullptr;
    }
}

} // namespace core
} // namespace lidar_obstacle_detection
