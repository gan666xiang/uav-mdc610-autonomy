#ifndef FOXGLOVE_OBSTACLE_EXPORTER_H
#define FOXGLOVE_OBSTACLE_EXPORTER_H

#include <cstdint>
#include <netinet/in.h>
#include <string>

#include "bounding_box/bounding_box.h"

namespace mdc {

class FoxgloveObstacleExporter {
public:
    FoxgloveObstacleExporter();
    ~FoxgloveObstacleExporter();

    bool Init();
    void Close();
    bool IsEnabled() const;
    void Export(const std::vector<ObjectCluster>& raw_clusters);

private:
    bool OpenSocket();
    static std::string BuildPayload(const std::vector<ObjectCluster>& raw_clusters);
    static std::string EscapeJson(const std::string& value);

    int socketFd_;
    bool enabled_;
    std::string remoteIp_;
    uint16_t remotePort_;
    uint64_t sentPackets_;
    uint64_t droppedPackets_;
    sockaddr_in remoteAddr_;
};

}  // namespace mdc

#endif  // FOXGLOVE_OBSTACLE_EXPORTER_H
