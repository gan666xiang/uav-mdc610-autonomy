/**
 * @file geographic_lib_transformer.h
 * @brief 基于GeographicLib的高精度坐标转换器
 * @date 2025-12-26
 * @description 使用工业级GeographicLib库替代手写UTM转换实现
 */

#ifndef GEOGRAPHIC_LIB_TRANSFORMER_H
#define GEOGRAPHIC_LIB_TRANSFORMER_H

#include <GeographicLib/UTMUPS.hpp>
#include <GeographicLib/LocalCartesian.hpp>
#include <string>
#include <memory>

namespace mdc {
namespace planning_base_copy {

/**
 * @brief 基于GeographicLib的坐标转换器
 *
 * 功能：
 * 1. WGS84经纬度 → UTM坐标
 * 2. WGS84经纬度 → 局部ENU坐标（相对于参考点）
 * 3. 局部ENU坐标 → WGS84经纬度
 *
 * 优势：
 * - 使用经过充分测试的工业级库
 * - 支持全球任意位置
 * - 精度达到厘米级
 * - 自动处理UTM分区和南北半球
 */
class GeographicLibTransformer {
public:
    GeographicLibTransformer();
    ~GeographicLibTransformer() = default;

    /**
     * @brief 设置参考点（起飞点）
     * @param latitude 纬度（度）
     * @param longitude 经度（度）
     * @param altitude 高度（米，默认0）
     * @return true 设置成功
     */
    bool SetReferencePoint(double latitude, double longitude, double altitude = 0.0);

    /**
     * @brief 检查参考点是否已设置
     * @return true 已设置
     */
    bool IsReferenceSet() const { return reference_set_; }

    /**
     * @brief 经纬度转换为局部ENU坐标（相对于参考点）
     * @param latitude 纬度（度）
     * @param longitude 经度（度）
     * @param altitude 高度（米）
     * @param enu_x [输出] ENU X坐标（东向，米）
     * @param enu_y [输出] ENU Y坐标（北向，米）
     * @param enu_z [输出] ENU Z坐标（天向，米）
     * @return true 转换成功
     * @return false 转换失败（参考点未设置）
     */
    bool LatLonToENU(double latitude, double longitude, double altitude,
                     double& enu_x, double& enu_y, double& enu_z);

    /**
     * @brief 局部ENU坐标转换为经纬度
     * @param enu_x ENU X坐标（东向，米）
     * @param enu_y ENU Y坐标（北向，米）
     * @param enu_z ENU Z坐标（天向，米）
     * @param latitude [输出] 纬度（度）
     * @param longitude [输出] 经度（度）
     * @param altitude [输出] 高度（米）
     * @return true 转换成功
     * @return false 转换失败（参考点未设置）
     */
    bool ENUToLatLon(double enu_x, double enu_y, double enu_z,
                     double& latitude, double& longitude, double& altitude);

    /**
     * @brief 经纬度转换为UTM坐标
     * @param latitude 纬度（度）
     * @param longitude 经度（度）
     * @param utm_x [输出] UTM东向坐标（米）
     * @param utm_y [输出] UTM北向坐标（米）
     * @param zone [输出] UTM区域号
     * @param northp [输出] 是否北半球
     * @return true 转换成功
     */
    static bool LatLonToUTM(double latitude, double longitude,
                           double& utm_x, double& utm_y,
                           int& zone, bool& northp);

    /**
     * @brief UTM坐标转换为经纬度
     * @param utm_x UTM东向坐标（米）
     * @param utm_y UTM北向坐标（米）
     * @param zone UTM区域号
     * @param northp 是否北半球
     * @param latitude [输出] 纬度（度）
     * @param longitude [输出] 经度（度）
     * @return true 转换成功
     */
    static bool UTMToLatLon(double utm_x, double utm_y,
                           int zone, bool northp,
                           double& latitude, double& longitude);

    /**
     * @brief 设置参考高度（起飞点高度）
     * @param altitude 参考高度（米）
     */
    void SetReferenceAltitude(double altitude);

    /**
     * @brief 获取参考高度
     * @return 参考高度（米）
     */
    double GetReferenceAltitude() const { return ref_altitude_; }

    /**
     * @brief 获取参考点信息
     * @param ref_lat [输出] 参考点纬度
     * @param ref_lon [输出] 参考点经度
     * @param ref_alt [输出] 参考点高度
     */
    void GetReferencePoint(double& ref_lat, double& ref_lon, double& ref_alt) const;

    /**
     * @brief NED速度转换为ENU速度（静态方法）
     * @param north 北向速度 (m/s)
     * @param east 东向速度 (m/s)
     * @param down 地向速度 (m/s, NED向下为正)
     * @param enu_x [输出] ENU X速度（东向，m/s）
     * @param enu_y [输出] ENU Y速度（北向，m/s）
     * @param enu_z [输出] ENU Z速度（天向，m/s）
     */
    static void NEDToENU(double north, double east, double down,
                        double& enu_x, double& enu_y, double& enu_z);

private:
    bool reference_set_;                    // 参考点是否已设置
    double ref_latitude_;                   // 参考点纬度（度）
    double ref_longitude_;                  // 参考点经度（度）
    double ref_altitude_;                   // 参考点高度（米）
    GeographicLib::LocalCartesian local_cartesian_;  // GeographicLib局部坐标系转换器
};

}  // namespace planning_base_copy
}  // namespace mdc

#endif  // GEOGRAPHIC_LIB_TRANSFORMER_H
