#include "safe_logger.h"

namespace lidar_obstacle_detection {

// SafeLogger 静态成员定义
std::mutex SafeLogger::log_mutex_;
std::ofstream SafeLogger::log_file_;
bool SafeLogger::file_logging_enabled_ = false;

// ExceptionCounter 静态成员定义
std::mutex ExceptionCounter::counter_mutex_;
int ExceptionCounter::consecutive_failures_ = 0;
int ExceptionCounter::total_failures_ = 0;
std::chrono::steady_clock::time_point ExceptionCounter::last_failure_time_;

} // namespace lidar_obstacle_detection
