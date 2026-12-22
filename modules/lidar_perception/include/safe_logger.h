#pragma once

#include <iostream>
#include <fstream>
#include <string>
#include <mutex>
#include <sstream>
#include <iomanip>
#include <chrono>
#include <ctime>

#if defined(_WIN32) || defined(_WIN64)
    #include <windows.h>
    #include <psapi.h>
#else
    #include <sys/resource.h>
    #include <unistd.h>
#endif

namespace lidar_obstacle_detection {

/**
 * @brief 线程安全的日志记录器
 */
class SafeLogger {
private:
    static std::mutex log_mutex_;
    static std::ofstream log_file_;
    static bool file_logging_enabled_;

public:
    enum class LogLevel {
        INFO,
        WARNING,
        ERROR,
        DEBUG
    };

    SafeLogger() = delete;

    static void enableFileLogging(const std::string& filename) {
        std::lock_guard<std::mutex> lock(log_mutex_);
        log_file_.open(filename, std::ios::app);
        file_logging_enabled_ = log_file_.is_open();
        if (file_logging_enabled_) {
            log_file_ << "\n\n=== PCL Exception Handling Log Started ===\n";
        }
    }

    static void log(LogLevel level, const std::string& message) {
        std::lock_guard<std::mutex> lock(log_mutex_);

        auto now = std::chrono::system_clock::now();
        auto time_t = std::chrono::system_clock::to_time_t(now);
        auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            now.time_since_epoch()) % 1000;

        std::ostringstream oss;
        oss << "[" << std::put_time(std::localtime(&time_t), "%Y-%m-%d %H:%M:%S")
            << "." << std::setfill('0') << std::setw(3) << ms.count() << "] ";

        switch (level) {
            case LogLevel::INFO:
                oss << "[INFO] ";
                std::cout << oss.str() << message << std::endl;
                break;
            case LogLevel::WARNING:
                oss << "[WARNING] ";
                std::cout << "\033[33m" << oss.str() << message << "\033[0m" << std::endl;
                break;
            case LogLevel::ERROR:
                oss << "[ERROR] ";
                std::cout << "\033[31m" << oss.str() << message << "\033[0m" << std::endl;
                break;
            case LogLevel::DEBUG:
                oss << "[DEBUG] ";
                std::cout << "\033[36m" << oss.str() << message << "\033[0m" << std::endl;
                break;
        }

        // 写入文件
        if (file_logging_enabled_) {
            log_file_ << oss.str() << message << std::endl;
            log_file_.flush();
        }
    }

    static void logSystemState(const std::string& context) {
        std::lock_guard<std::mutex> lock(log_mutex_);

        size_t memory_usage_mb = getMemoryUsage();
        auto timestamp = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count();

        std::ostringstream oss;
        oss << "[SYSTEM] " << context << " - Memory: " << memory_usage_mb << "MB, Timestamp: " << timestamp << "ms";

        std::cout << oss.str() << std::endl;
        if (file_logging_enabled_) {
            log_file_ << oss.str() << std::endl;
            log_file_.flush();
        }
    }

    static size_t getMemoryUsage() {
#if defined(_WIN32) || defined(_WIN64)
        PROCESS_MEMORY_COUNTERS pmc;
        if (GetProcessMemoryInfo(GetCurrentProcess(), &pmc, sizeof(pmc))) {
            return pmc.WorkingSetSize / (1024 * 1024);  // MB
        }
        return 0;
#else
        // Linux/macOS 实现
        std::ifstream status_file("/proc/self/status");
        std::string line;
        while (std::getline(status_file, line)) {
            if (line.substr(0, 6) == "VmRSS:") {
                std::istringstream iss(line);
                std::string label, value, unit;
                iss >> label >> value >> unit;
                return std::stoul(value) / 1024;  // KB to MB
            }
        }

        // 如果 Linux /proc 不可用，尝试 getrusage
        struct rusage usage;
        if (getrusage(RUSAGE_SELF, &usage) == 0) {
            return usage.ru_maxrss / 1024;  // KB to MB (Linux)
        }
        return 0;
#endif
    }

    static void flush() {
        std::lock_guard<std::mutex> lock(log_mutex_);
        std::cout.flush();
        if (file_logging_enabled_) {
            log_file_.flush();
        }
    }
};

/**
 * @brief 异常计数器 - 用于检测连续失败
 */
class ExceptionCounter {
private:
    static std::mutex counter_mutex_;
    static int consecutive_failures_;
    static int total_failures_;
    static std::chrono::steady_clock::time_point last_failure_time_;

public:
    static void recordFailure(const std::string& operation) {
        std::lock_guard<std::mutex> lock(counter_mutex_);

        consecutive_failures_++;
        total_failures_++;
        last_failure_time_ = std::chrono::steady_clock::now();

        SafeLogger::log(SafeLogger::LogLevel::WARNING,
                       "Exception recorded: " + operation +
                       " (consecutive: " + std::to_string(consecutive_failures_) +
                       ", total: " + std::to_string(total_failures_) + ")");

        // 如果连续失败次数过多，触发紧急措施
        if (consecutive_failures_ >= 5) {
            SafeLogger::log(SafeLogger::LogLevel::ERROR,
                           "CRITICAL: Too many consecutive failures (" +
                           std::to_string(consecutive_failures_) + ")");
            triggerEmergencyMode();
        }
    }

    static void recordSuccess(const std::string& operation) {
        std::lock_guard<std::mutex> lock(counter_mutex_);
        consecutive_failures_ = 0;  // 重置连续失败计数
    }

    static int getConsecutiveFailures() {
        std::lock_guard<std::mutex> lock(counter_mutex_);
        return consecutive_failures_;
    }

private:
    static void triggerEmergencyMode() {
        SafeLogger::log(SafeLogger::LogLevel::ERROR,
                       "EMERGENCY MODE ACTIVATED - System may be unstable");
        // 这里可以添加紧急措施，如：
        // - 降低处理频率
        // - 清理缓存
        // - 发送告警
        // - 进入安全模式
    }
};

/**
 * @brief 便捷的日志宏
 */
#define LOG_INFO(msg) SafeLogger::log(SafeLogger::LogLevel::INFO, msg)
#define LOG_WARNING(msg) SafeLogger::log(SafeLogger::LogLevel::WARNING, msg)
#define LOG_ERROR(msg) SafeLogger::log(SafeLogger::LogLevel::ERROR, msg)
#define LOG_DEBUG(msg) SafeLogger::log(SafeLogger::LogLevel::DEBUG, msg)
#define LOG_SYSTEM(msg) SafeLogger::logSystemState(msg)

} // namespace lidar_obstacle_detection