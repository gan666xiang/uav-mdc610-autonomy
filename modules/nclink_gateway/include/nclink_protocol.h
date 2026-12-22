#ifndef NCLINK_PROTOCOL_H
#define NCLINK_PROTOCOL_H

#include <cstdint>
#include <vector>

// 使用1字节对齐，确保结构体在网络传输中没有填充字节
#pragma pack(push, 1)

namespace mdc {
namespace planning_base_copy {

// NCLink 协议常量定义
constexpr uint8_t NCLINK_HEAD0 = 0xFF;
constexpr uint8_t NCLINK_HEAD1 = 0xFC;
constexpr uint8_t NCLINK_END0 = 0xA1;
constexpr uint8_t NCLINK_END1 = 0xA2;

// 航迹规划协议功能字定义
constexpr uint8_t NCLINK_GCS_COMMAND = 0x70;    // GCS 发送：规划指令（目标点、速度等）
constexpr uint8_t NCLINK_GCS_TELEMETRY = 0x71;  // 飞控发送：规划响应（全局路径、局部轨迹、障碍物）

// 网络配置常量
// 通信架构:
//   地面站(192.168.16.13:30509) ──GCS指令──> 规划(192.168.16.116:18510)
//   规划 ──遥测数据──> 地面站(192.168.16.13:18511)
constexpr uint16_t PLANNING_RECV_PORT = 18510;  // 接收 GCS 指令的本地端口
constexpr uint16_t PLANNING_SEND_PORT = 18511;  // 发送遥测的本地端口（可选绑定）
constexpr uint16_t GCS_PORT = 30509;            // 地面站端口（发送指令的源端口）

// 缓冲区大小
constexpr size_t NCLINK_BUFFER_SIZE = 2048;
constexpr size_t MAX_FRAME_SIZE = 1024;

// 数据结构定义（与 interface.h 保持一致）

// 路径点结构体
struct PathPoint_T {
    double x;  // X坐标 (ENU系, 米)
    double y;  // Y坐标 (ENU系, 米)
    double z;  // Z坐标 (ENU系, 米)
};

// 障碍物结构体
struct Object3d_T {
    double cx, cy, cz;  // 中心坐标 (ENU系, 米)
    double sx, sy, sz;  // 长宽高 (米)
    double vx, vy, vz;  // 速度 (米/秒)
};

// 地面站指令结构体 (GCS -> Drone)
struct GCSCommand_T {
    uint32_t seq_id;           // [4字节] 指令序号 (递增)
    uint32_t timestamp;        // [4字节] 时间戳 (ms)
    double target_pos_x;       // [8字节] X坐标 (m)
    double target_pos_y;       // [8字节] Y坐标 (m)
    double target_pos_z;       // [8字节] Z坐标 (m)
    double cruise_speed;       // [8字节] 巡航速度 (m/s)
    uint8_t enable_flag;       // [1字节] 任务使能标志 (1=使能, 0=禁用)
    int32_t CmdIdx;            // [4字节] 地面站指令索引（如避障开/关等），无则填0
};

// 遥测数据结构体 (Drone -> GCS) - 头部
struct GCSTelemetry_T {
    uint32_t seq_id;              // [4字节] 遥测序号
    uint32_t timestamp;           // [4字节] 时间戳 (ms)

    // 当前状态
    double current_pos_x;         // [8字节] X位置 (m)
    double current_pos_y;         // [8字节] Y位置 (m)
    double current_pos_z;         // [8字节] Z位置 (m)
    double current_vel;           // [8字节] 当前速度 (m/s)

    // 更新标志
    uint8_t update_flags;         // [1字节]
    //   bit0: global_path_updated
    //   bit1: local_traj_updated
    //   bit2: obstacles_updated
    uint8_t status;               // [1字节] 系统状态

    // 路径点计数 (动态数据长度指示)
    uint16_t global_path_count;   // [2字节] 全局路径点数
    uint16_t local_traj_count;    // [2字节] 局部轨迹点数
    uint16_t obstacle_count;      // [2字节] 障碍物数量
};

// 更新标志位定义
namespace UpdateFlags {
    constexpr uint8_t GLOBAL_PATH_UPDATED = 0x01;
    constexpr uint8_t LOCAL_TRAJ_UPDATED = 0x02;
    constexpr uint8_t OBSTACLES_UPDATED = 0x04;
}

// NCLink 协议帧结构
struct NCLinkFrame {
    uint8_t head0;
    uint8_t head1;
    uint8_t cmd;
    uint8_t len_h;
    uint8_t len_l;
    uint8_t* data;
    uint8_t checksum;
    uint8_t end0;
    uint8_t end1;
};

// 协议解析状态
enum class ParseState {
    WAIT_HEAD0,
    WAIT_HEAD1,
    WAIT_CMD,
    WAIT_LEN_H,
    WAIT_LEN_L,
    WAIT_DATA,
    WAIT_CHECKSUM,
    WAIT_END0,
    WAIT_END1
};

} // namespace planning_base_copy
} // namespace mdc

// 恢复默认对齐方式
#pragma pack(pop)

#endif // NCLINK_PROTOCOL_H
