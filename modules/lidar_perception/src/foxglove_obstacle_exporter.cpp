#include "foxglove_obstacle_exporter.h"

#include <arpa/inet.h>
#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <sstream>
#include <sys/socket.h>
#include <unistd.h>

namespace {

constexpr const char* kEnvFoxgloveBoxIp = "FOXGLOVE_BOX_UDP_IP";
constexpr const char* kEnvFoxgloveBoxPort = "FOXGLOVE_BOX_UDP_PORT";
constexpr const char* kDefaultFoxgloveBoxIp = "192.168.16.13";
constexpr uint16_t kDefaultFoxgloveBoxPort = 9384;

uint16_t ParseUdpPort(const char* rawValue, uint16_t defaultValue) {
    if (rawValue == nullptr || rawValue[0] == '\0') {
        return defaultValue;
    }

    char* endPtr = nullptr;
    const unsigned long parsed = std::strtoul(rawValue, &endPtr, 10);
    if (endPtr == rawValue || *endPtr != '\0' || parsed == 0 || parsed > 65535UL) {
        std::cerr << "[FoxgloveObstacleExporter] Invalid UDP port '" << rawValue
                  << "', fallback to " << defaultValue << std::endl;
        return defaultValue;
    }

    return static_cast<uint16_t>(parsed);
}

}  // namespace

namespace mdc {

FoxgloveObstacleExporter::FoxgloveObstacleExporter()
    : socketFd_(-1),
      enabled_(false),
      remoteIp_(),
      remotePort_(0U),
      sentPackets_(0U),
      droppedPackets_(0U),
      remoteAddr_{} {}

FoxgloveObstacleExporter::~FoxgloveObstacleExporter() {
    Close();
}

bool FoxgloveObstacleExporter::Init() {
    const char* envIp = std::getenv(kEnvFoxgloveBoxIp);
    remoteIp_ = (envIp != nullptr && envIp[0] != '\0') ? envIp : kDefaultFoxgloveBoxIp;
    remotePort_ = ParseUdpPort(std::getenv(kEnvFoxgloveBoxPort), kDefaultFoxgloveBoxPort);

    if (!OpenSocket()) {
        enabled_ = false;
        return false;
    }

    enabled_ = true;
    std::cout << "[FoxgloveObstacleExporter] UDP export enabled: "
              << remoteIp_ << ":" << remotePort_ << std::endl;
    return true;
}

void FoxgloveObstacleExporter::Close() {
    enabled_ = false;
    if (socketFd_ >= 0) {
        close(socketFd_);
        socketFd_ = -1;
    }
}

bool FoxgloveObstacleExporter::IsEnabled() const {
    return enabled_;
}

bool FoxgloveObstacleExporter::OpenSocket() {
    socketFd_ = socket(AF_INET, SOCK_DGRAM, 0);
    if (socketFd_ < 0) {
        std::cerr << "[FoxgloveObstacleExporter] Failed to create UDP socket: "
                  << std::strerror(errno) << std::endl;
        return false;
    }

    std::memset(&remoteAddr_, 0, sizeof(remoteAddr_));
    remoteAddr_.sin_family = AF_INET;
    remoteAddr_.sin_port = htons(remotePort_);

    if (inet_pton(AF_INET, remoteIp_.c_str(), &remoteAddr_.sin_addr) != 1) {
        std::cerr << "[FoxgloveObstacleExporter] Invalid target IP: "
                  << remoteIp_ << std::endl;
        close(socketFd_);
        socketFd_ = -1;
        return false;
    }

    return true;
}

void FoxgloveObstacleExporter::Export(const std::vector<ObjectCluster>& raw_clusters) {
    if (!enabled_ || socketFd_ < 0) {
        return;
    }

    const std::string payload = BuildPayload(raw_clusters);
    const auto sendResult = sendto(
        socketFd_,
        payload.data(),
        payload.size(),
        0,
        reinterpret_cast<const sockaddr*>(&remoteAddr_),
        sizeof(remoteAddr_));

    if (sendResult < 0) {
        ++droppedPackets_;
        if (droppedPackets_ <= 20U || droppedPackets_ % 50U == 0U) {
            std::cerr << "[FoxgloveObstacleExporter] sendto failed: "
                      << std::strerror(errno)
                      << " dropped=" << droppedPackets_ << std::endl;
        }
        return;
    }

    ++sentPackets_;
}

std::string FoxgloveObstacleExporter::BuildPayload(
    const std::vector<ObjectCluster>& raw_clusters) {
    std::ostringstream oss;
    oss.setf(std::ios::fixed);
    oss.precision(6);

    const auto now = std::chrono::system_clock::now().time_since_epoch();
    const auto sec = std::chrono::duration_cast<std::chrono::seconds>(now).count();
    const auto nsec = std::chrono::duration_cast<std::chrono::nanoseconds>(
        now - std::chrono::seconds(sec)).count();

    oss << "{"
        << "\"schema\":\"mdc.raw_clusters.v1\","
        << "\"frame_id\":\"" << EscapeJson("mdc_lidar") << "\","
        << "\"timestamp_sec\":" << sec << ","
        << "\"timestamp_nsec\":" << nsec << ","
        << "\"clusters\":[";

    for (std::size_t index = 0; index < raw_clusters.size(); ++index) {
        const auto& cluster = raw_clusters[index];
        if (index > 0U) {
            oss << ",";
        }

        oss << "{"
            << "\"id\":" << index << ","
            << "\"center\":{"
            << "\"x\":" << static_cast<double>(cluster.bounding_box.pose_x) << ","
            << "\"y\":" << static_cast<double>(cluster.bounding_box.pose_y) << ","
            << "\"z\":" << static_cast<double>(cluster.bounding_box.pose_z)
            << "},"
            << "\"size\":{"
            << "\"x\":" << static_cast<double>(cluster.bounding_box.dim_x) << ","
            << "\"y\":" << static_cast<double>(cluster.bounding_box.dim_y) << ","
            << "\"z\":" << static_cast<double>(cluster.bounding_box.dim_z)
            << "},"
            << "\"yaw\":" << static_cast<double>(cluster.bounding_box.orientation_angle) << ","
            << "\"point_count\":"
            << (cluster.cloud ? static_cast<unsigned long long>(cluster.cloud->size()) : 0ULL)
            << "}";
    }

    oss << "]}";
    return oss.str();
}

std::string FoxgloveObstacleExporter::EscapeJson(const std::string& value) {
    std::string escaped;
    escaped.reserve(value.size());

    for (const char ch : value) {
        switch (ch) {
            case '\\':
                escaped += "\\\\";
                break;
            case '"':
                escaped += "\\\"";
                break;
            case '\n':
                escaped += "\\n";
                break;
            case '\r':
                escaped += "\\r";
                break;
            case '\t':
                escaped += "\\t";
                break;
            default:
                escaped += ch;
                break;
        }
    }

    return escaped;
}

}  // namespace mdc
