/**
 * @file point_types.h
 * @brief 统一的点类型定义和配置
 *
 * 支持的点类型：
 * - pcl::PointXYZI: 标准 PCL 点类型（x, y, z, intensity）
 * - PointXYZIRT: 带时间戳的点类型（x, y, z, intensity, ring, timestamp）
 *
 * 使用说明：
 * 1. 修改 USE_POINT_WITH_TIMESTAMP 宏来切换点类型
 * 2. 设置为 true 使用 PointXYZIRT（需要驱动支持）
 * 3. 设置为 false 使用 PointXYZI（默认，向后兼容）
 */

#pragma once

#include <pcl/point_types.h>
#include <pcl/register_point_struct.h>
#include <cstdint>
#include <type_traits>

namespace lidar_obstacle_detection {

// ============================================================================
// 配置选项
// ============================================================================

// ⚠️ 重要配置：是否使用带时间戳的点类型
// 设置为 true 需要 RoboSense 驱动输出 PointXYZIRT 格式
#ifndef USE_POINT_WITH_TIMESTAMP
#define USE_POINT_WITH_TIMESTAMP false  // 默认关闭，保持向后兼容
#endif

// ============================================================================
// 点类型定义
// ============================================================================

/**
 * @brief 带时间戳和线束信息的点类型
 *
 * 字段说明：
 * - x, y, z: 3D 坐标
 * - intensity: 反射强度
 * - ring: 线束编号（对于 RSM1，表示 Zone 编号 0-4）
 * - timestamp: 点的时间戳（Unix 时间戳，秒）
 */
struct PointXYZIRT
{
    PCL_ADD_POINT4D;                    // x, y, z (以及 padding)
    float intensity;                    // 反射强度
    std::uint16_t ring;                 // 线束/Zone 编号
    double timestamp;                   // 点的时间戳（秒）

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW     // 内存对齐
};

// ============================================================================
// 类型别名
// ============================================================================

#if USE_POINT_WITH_TIMESTAMP
    // 使用带时间戳的点类型（精确运动补偿）
    using ProjectedPointType = PointXYZIRT;
#else
    // 使用标准点类型（向后兼容）
    using ProjectedPointType = pcl::PointXYZI;
#endif

// ============================================================================
// PCL 注册宏
// ============================================================================

} // namespace lidar_obstacle_detection

// 注册 PointXYZIRT 到 PCL（如果使用）
#if USE_POINT_WITH_TIMESTAMP
POINT_CLOUD_REGISTER_POINT_STRUCT(
    lidar_obstacle_detection::PointXYZIRT,
    (float, x, x)
    (float, y, y)
    (float, z, z)
    (float, intensity, intensity)
    (std::uint16_t, ring, ring)
    (double, timestamp, timestamp)
)
#endif

namespace lidar_obstacle_detection {

// ============================================================================
// 编译期类型特征检测
// ============================================================================

/**
 * @brief 检查点类型是否有 timestamp 成员
 */
template<typename T>
struct has_timestamp {
    template<typename U>
    static auto test(int) -> decltype(std::declval<U>().timestamp, std::true_type{});

    template<typename>
    static std::false_type test(...);

    static constexpr bool value = decltype(test<T>(0))::value;
};

/**
 * @brief 检查点类型是否有 ring 成员
 */
template<typename T>
struct has_ring {
    template<typename U>
    static auto test(int) -> decltype(std::declval<U>().ring, std::true_type{});

    template<typename>
    static std::false_type test(...);

    static constexpr bool value = decltype(test<T>(0))::value;
};

// ============================================================================
// 辅助函数
// ============================================================================

/**
 * @brief 从点中提取时间戳
 * @return 时间戳（秒），如果点类型不支持则返回 0.0
 */
template<typename PointT>
inline double extractPointTimestamp(const PointT& pt) {
    if constexpr (has_timestamp<PointT>::value) {
        return pt.timestamp;
    }
    return 0.0;
}

/**
 * @brief 从点中提取线束编号
 * @return 线束编号，如果点类型不支持则返回 0
 */
template<typename PointT>
inline std::uint16_t extractPointRing(const PointT& pt) {
    if constexpr (has_ring<PointT>::value) {
        return pt.ring;
    }
    return 0;
}

/**
 * @brief 检查点类型是否支持时间戳
 */
template<typename PointT>
inline constexpr bool pointTypeHasTimestamp() {
    return has_timestamp<PointT>::value;
}

/**
 * @brief 获取当前配置的点类型名称（用于日志）
 */
inline const char* getPointTypeName() {
#if USE_POINT_WITH_TIMESTAMP
    return "PointXYZIRT (with timestamp)";
#else
    return "PointXYZI (without timestamp)";
#endif
}

} // namespace lidar_obstacle_detection
