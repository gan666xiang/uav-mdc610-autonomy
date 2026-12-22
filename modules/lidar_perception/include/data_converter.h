#pragma once
#include "adsfi/impl_type_object3darray.h"
#include "adsfi/impl_type_object3d.h"
#include "impl_type_rect3d.h"
#include "impl_type_double.h"
#include "impl_type_point.h"
#include "impl_type_string.h"
#include "impl_type_uint8.h"
#include "impl_type_uint32.h"
#include "ara/common/impl_type_commonheader.h"
#include "ara/common/impl_type_commontime.h"
#include "algorithm/lidar_detection_track/lidar_detection_track.h"
#include <chrono>
#include <mutex>

namespace mdc {
namespace lidar_det_base {

/**
 * @brief 数据转换器 - 将雷达检测结果转换为SCFI DDS格式
 *
 * 将独立雷达代码的TrackedObstacle转换为规划模块期望的adsfi::Object3d格式
 */
class DataConverter {
public:
    /**
     * @brief 将TrackedObstacle转换为Object3d
     * @param tracked_obs 跟踪后的障碍物
     * @param object3d 输出的Object3d结构
     */
    static void TrackedObstacleToObject3d(
        const TrackedObstacle& tracked_obs,
        adsfi::Object3d& object3d);

    /**
     * @brief 将TrackedObstacle数组转换为Object3dArray
     * @param tracked_obstacles 跟踪后的障碍物数组
     * @return Object3dArray共享指针，可通过DDS发送
     */
    static std::shared_ptr<adsfi::Object3dArray> TrackedObstaclesToObject3dArray(
        const std::vector<TrackedObstacle>& tracked_obstacles);

private:
    static uint32_t next_object_id_;  // 全局障碍物ID计数器
    static std::mutex id_mutex_;      // ID生成器互斥锁
    static uint32_t sequence_;        // 序列号计数器

    /**
     * @brief 生成唯一的障碍物ID
     */
    static uint32_t generateUniqueId();

    /**
     * @brief 获取当前时间戳
     */
    static void getCurrentTime(ara::common::CommonTime& time);

    /**
     * @brief 获取下一个序列号
     */
    static uint32_t getNextSequence();
};

} // namespace lidar_det_base
} // namespace mdc