/**
 * @file geographic_lib_transformer.cpp
 * @brief 基于GeographicLib的高精度坐标转换器实现
 * @date 2025-12-26
 */

#include "lidar_detection/navigation/geographic_lib_transformer.h"
#include "lidar_detection/navigation/planning_base_copy_logger.h"
#include <cmath>

namespace mdc {
namespace planning_base_copy {

using LOG_SPACE = PlanningBaseCopyLogger;

GeographicLibTransformer::GeographicLibTransformer()
    : reference_set_(false),
      ref_latitude_(0.0),
      ref_longitude_(0.0),
      ref_altitude_(0.0),
      local_cartesian_(0.0, 0.0, 0.0)  // 默认构造，后面会重新设置
{
}

bool GeographicLibTransformer::SetReferencePoint(double latitude, double longitude, double altitude)
{
    try {
        // 验证输入范围
        if (latitude < -90.0 || latitude > 90.0) {
            LOG_SPACE::GetLoggerIns("COORD_TRANSFORM")->LogError()
                << "❌ Invalid latitude: " << latitude << " (must be in [-90, 90])";
            return false;
        }
        if (longitude < -180.0 || longitude > 180.0) {
            LOG_SPACE::GetLoggerIns("COORD_TRANSFORM")->LogError()
                << "❌ Invalid longitude: " << longitude << " (must be in [-180, 180])";
            return false;
        }

        // 保存参考点
        ref_latitude_ = latitude;
        ref_longitude_ = longitude;
        ref_altitude_ = altitude;

        // 创建LocalCartesian对象（GeographicLib会自动处理坐标转换）
        local_cartesian_ = GeographicLib::LocalCartesian(latitude, longitude, altitude);

        reference_set_ = true;

        LOG_SPACE::GetLoggerIns("COORD_TRANSFORM")->LogInfo()
            << "✅ Reference point set using GeographicLib: "
            << "lat=" << latitude << "°, lon=" << longitude << "°, alt=" << altitude << "m";

        return true;

    } catch (const GeographicLib::GeographicErr& e) {
        LOG_SPACE::GetLoggerIns("COORD_TRANSFORM")->LogError()
            << "❌ GeographicLib error in SetReferencePoint: " << e.what();
        return false;
    } catch (const std::exception& e) {
        LOG_SPACE::GetLoggerIns("COORD_TRANSFORM")->LogError()
            << "❌ Exception in SetReferencePoint: " << e.what();
        return false;
    }
}

bool GeographicLibTransformer::LatLonToENU(double latitude, double longitude, double altitude,
                                           double& enu_x, double& enu_y, double& enu_z)
{
    if (!reference_set_) {
        LOG_SPACE::GetLoggerIns("COORD_TRANSFORM")->LogError()
            << "❌ Reference point not set! Call SetReferencePoint() first.";
        return false;
    }

    try {
        // 使用GeographicLib的LocalCartesian::Forward()
        // 输入：经纬度高度
        // 输出：局部ENU坐标（东向、北向、天向）
        local_cartesian_.Forward(latitude, longitude, altitude, enu_x, enu_y, enu_z);

        return true;

    } catch (const GeographicLib::GeographicErr& e) {
        LOG_SPACE::GetLoggerIns("COORD_TRANSFORM")->LogError()
            << "❌ GeographicLib error in LatLonToENU: " << e.what();
        return false;
    } catch (const std::exception& e) {
        LOG_SPACE::GetLoggerIns("COORD_TRANSFORM")->LogError()
            << "❌ Exception in LatLonToENU: " << e.what();
        return false;
    }
}

bool GeographicLibTransformer::ENUToLatLon(double enu_x, double enu_y, double enu_z,
                                           double& latitude, double& longitude, double& altitude)
{
    if (!reference_set_) {
        LOG_SPACE::GetLoggerIns("COORD_TRANSFORM")->LogError()
            << "❌ Reference point not set! Call SetReferencePoint() first.";
        return false;
    }

    try {
        // 使用GeographicLib的LocalCartesian::Reverse()
        // 输入：局部ENU坐标
        // 输出：经纬度高度
        local_cartesian_.Reverse(enu_x, enu_y, enu_z, latitude, longitude, altitude);

        return true;

    } catch (const GeographicLib::GeographicErr& e) {
        LOG_SPACE::GetLoggerIns("COORD_TRANSFORM")->LogError()
            << "❌ GeographicLib error in ENUToLatLon: " << e.what();
        return false;
    } catch (const std::exception& e) {
        LOG_SPACE::GetLoggerIns("COORD_TRANSFORM")->LogError()
            << "❌ Exception in ENUToLatLon: " << e.what();
        return false;
    }
}

bool GeographicLibTransformer::LatLonToUTM(double latitude, double longitude,
                                          double& utm_x, double& utm_y,
                                          int& zone, bool& northp)
{
    try {
        // 验证输入范围
        if (latitude < -90.0 || latitude > 90.0) {
            LOG_SPACE::GetLoggerIns("COORD_TRANSFORM")->LogError()
                << "❌ Invalid latitude: " << latitude;
            return false;
        }
        if (longitude < -180.0 || longitude > 180.0) {
            LOG_SPACE::GetLoggerIns("COORD_TRANSFORM")->LogError()
                << "❌ Invalid longitude: " << longitude;
            return false;
        }

        // 使用GeographicLib的UTMUPS::Forward()
        GeographicLib::UTMUPS::Forward(latitude, longitude, zone, northp, utm_x, utm_y);

        return true;

    } catch (const GeographicLib::GeographicErr& e) {
        LOG_SPACE::GetLoggerIns("COORD_TRANSFORM")->LogError()
            << "❌ GeographicLib error in LatLonToUTM: " << e.what();
        return false;
    } catch (const std::exception& e) {
        LOG_SPACE::GetLoggerIns("COORD_TRANSFORM")->LogError()
            << "❌ Exception in LatLonToUTM: " << e.what();
        return false;
    }
}

bool GeographicLibTransformer::UTMToLatLon(double utm_x, double utm_y,
                                          int zone, bool northp,
                                          double& latitude, double& longitude)
{
    try {
        // 使用GeographicLib的UTMUPS::Reverse()
        GeographicLib::UTMUPS::Reverse(zone, northp, utm_x, utm_y, latitude, longitude);

        return true;

    } catch (const GeographicLib::GeographicErr& e) {
        LOG_SPACE::GetLoggerIns("COORD_TRANSFORM")->LogError()
            << "❌ GeographicLib error in UTMToLatLon: " << e.what();
        return false;
    } catch (const std::exception& e) {
        LOG_SPACE::GetLoggerIns("COORD_TRANSFORM")->LogError()
            << "❌ Exception in UTMToLatLon: " << e.what();
        return false;
    }
}

void GeographicLibTransformer::SetReferenceAltitude(double altitude)
{
    ref_altitude_ = altitude;

    // 如果参考点已设置，需要重新创建LocalCartesian对象
    if (reference_set_) {
        local_cartesian_ = GeographicLib::LocalCartesian(ref_latitude_, ref_longitude_, altitude);
        LOG_SPACE::GetLoggerIns("COORD_TRANSFORM")->LogInfo()
            << "✅ Reference altitude updated to " << altitude << "m";
    }
}

void GeographicLibTransformer::GetReferencePoint(double& ref_lat, double& ref_lon, double& ref_alt) const
{
    ref_lat = ref_latitude_;
    ref_lon = ref_longitude_;
    ref_alt = ref_altitude_;
}

void GeographicLibTransformer::NEDToENU(double north, double east, double down,
                                        double& enu_x, double& enu_y, double& enu_z)
{
    // NED到ENU的转换
    // NED: North, East, Down
    // ENU: East, North, Up
    enu_x = east;   // ENU: X = East
    enu_y = north;  // ENU: Y = North
    enu_z = -down;  // ENU: Z = Up (NED中向下为正)
}

}  // namespace planning_base_copy
}  // namespace mdc
