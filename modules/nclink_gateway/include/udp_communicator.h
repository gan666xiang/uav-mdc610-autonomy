#ifndef UDP_COMMUNICATOR_H
#define UDP_COMMUNICATOR_H

#include <string>
#include <thread>
#include <mutex>
#include <atomic>
#include <functional>
#include <queue>
#include <condition_variable>

#include "nclink_protocol.h"

namespace mdc {
namespace planning_base_copy {

/**
 * @brief UDP 通信类，用于与地面站进行 NCLink 协议通信
 *
 * 功能：
 * - 接收地面站发送的 GCSCommand 指令（端口 18510）
 * - 向地面站发送 GCSTelemetry 遥测数据（发送到 192.168.16.13:18511）
 * - 使用独立线程进行收发，线程安全
 * - 使用 POSIX socket API（不依赖 Qt）
 */
class UDPCommunicator {
public:
    // 回调函数类型定义
    using GCSCommandCallback = std::function<void(const GCSCommand_T*)>;

    /**
     * @brief 构造函数
     * @param localIp 本地 IP 地址
     * @param recvPort 接收端口（用于接收地面站指令）
     * @param remoteIp 地面站 IP 地址
     * @param remotePort 地面站端口
     */
    UDPCommunicator(const std::string& localIp, uint16_t recvPort,
                   const std::string& remoteIp, uint16_t remotePort);

    /**
     * @brief 析构函数，自动停止通信线程
     */
    ~UDPCommunicator();

    // 禁止拷贝和移动
    UDPCommunicator(const UDPCommunicator&) = delete;
    UDPCommunicator& operator=(const UDPCommunicator&) = delete;
    UDPCommunicator(UDPCommunicator&&) = delete;
    UDPCommunicator& operator=(UDPCommunicator&&) = delete;

    /**
     * @brief 初始化 UDP socket
     * @return 成功返回 true，失败返回 false
     */
    bool Initialize();

    /**
     * @brief 启动通信线程
     */
    void Start();

    /**
     * @brief 停止通信线程
     */
    void Stop();

    /**
     * @brief 检查通信是否正在运行
     * @return 运行中返回 true
     */
    bool IsRunning() const { return running_.load(); }

    /**
     * @brief 设置 GCS 指令接收回调
     * @param callback 回调函数
     */
    void SetGCSCommandCallback(const GCSCommandCallback& callback);

    /**
     * @brief 发送遥测数据到地面站
     * @param header 遥测头部数据
     * @param globalPath 全局路径点
     * @param localTraj 局部轨迹点
     * @param obstacles 障碍物列表
     * @return 成功返回 true
     */
    bool SendTelemetry(const GCSTelemetry_T& header,
                      const std::vector<PathPoint_T>& globalPath,
                      const std::vector<PathPoint_T>& localTraj,
                      const std::vector<Object3d_T>& obstacles);

    /**
     * @brief 检查是否有接收到新的 GCS 指令
     * @return 有新指令返回 true
     */
    bool HasReceivedCommand() const;

    /**
     * @brief 获取最新的 GCS 指令
     * @return 最新的 GCS 指令
     */
    GCSCommand_T GetLatestCommand() const;

private:
    /**
     * @brief 接收线程函数
     */
    void ReceiveThread();

    /**
     * @brief 发送线程函数
     */
    void SendThread();

    /**
     * @brief 周期发送遥测线程函数
     */
    void PeriodicSendThread();

    /**
     * @brief 解析 NCLink 协议数据（逐字节）
     * @param data 单字节数据
     */
    void ParseNCLinkData(uint8_t data);

    /**
     * @brief 处理 NCLink 协议帧
     * @param frame 帧数据
     * @param frameLen 帧长度
     * @return 成功返回 true
     */
    bool ProcessNCLinkFrame(const uint8_t* frame, uint16_t frameLen);

    /**
     * @brief 解析 GCS 指令
     * @param data 数据
     * @param len 数据长度
     * @param cmd 输出的指令
     * @return 成功返回 true
     */
    bool ParseGCSCommand(const uint8_t* data, uint16_t len, GCSCommand_T* cmd);

    /**
     * @brief 序列化遥测数据
     * @param header 遥测头部
     * @param globalPath 全局路径
     * @param localTraj 局部轨迹
     * @param obstacles 障碍物
     * @param dataLen 输出的数据长度
     * @return 序列化后的数据（需要调用者释放）
     */
    uint8_t* SerializeTelemetry(const GCSTelemetry_T& header,
                               const std::vector<PathPoint_T>& globalPath,
                               const std::vector<PathPoint_T>& localTraj,
                               const std::vector<Object3d_T>& obstacles,
                               uint16_t& dataLen);

    /**
     * @brief 计算 NCLink 校验和（异或校验）
     * @param data 数据
     * @param len 长度
     * @return 校验和
     */
    uint8_t CalculateChecksum(const uint8_t* data, uint16_t len) const;

    /**
     * @brief double 转 8 字节数组（小端）
     * @param value double 值
     * @param bytes 输出字节数组
     */
    static void DoubleToBytes(double value, uint8_t* bytes);

    /**
     * @brief 8 字节数组转 double（小端）
     * @param bytes 字节数组
     * @return double 值
     */
    static double BytesToDouble(const uint8_t* bytes);

    /**
     * @brief uint32 转 4 字节数组（小端）
     * @param value uint32 值
     * @param bytes 输出字节数组
     */
    static void Uint32ToBytes(uint32_t value, uint8_t* bytes);

    /**
     * @brief 4 字节数组转 uint32（小端）
     * @param bytes 字节数组
     * @return uint32 值
     */
    static uint32_t BytesToUint32(const uint8_t* bytes);

    /**
     * @brief uint16 转 2 字节数组（小端）
     * @param value uint16 值
     * @param bytes 输出字节数组
     */
    static void Uint16ToBytes(uint16_t value, uint8_t* bytes);

    /**
     * @brief 2 字节数组转 uint16（小端）
     * @param bytes 字节数组
     * @return uint16 值
     */
    static uint16_t BytesToUint16(const uint8_t* bytes);

private:
    // 运行状态
    std::atomic<bool> running_;

    // 线程
    std::thread recvThread_;
    std::thread sendThread_;
    std::thread periodicSendThread_;  // 周期发送遥测线程

    // Socket
    int recvSocket_;  // 接收 socket
    int sendSocket_;  // 发送 socket

    // 网络配置
    std::string localIp_;
    uint16_t recvPort_;
    std::string remoteIp_;
    uint16_t remotePort_;

    // 协议解析状态机
    struct ParserState {
        uint8_t buffer[NCLINK_BUFFER_SIZE];  // 数据部分
        uint8_t frameHeader[5];              // 帧头(2) + 命令(1) + 长度(2)
        uint16_t bufferIndex;
        ParseState state;
        uint8_t cmd;
        uint16_t dataLen;
        uint16_t dataCount;
        uint8_t headerLen;                   // 已接收的帧头字节数

        ParserState() : bufferIndex(0), state(ParseState::WAIT_HEAD0),
                        cmd(0), dataLen(0), dataCount(0), headerLen(0) {
            std::memset(buffer, 0, sizeof(buffer));
            std::memset(frameHeader, 0, sizeof(frameHeader));
        }

        void Reset() {
            bufferIndex = 0;
            state = ParseState::WAIT_HEAD0;
            cmd = 0;
            dataLen = 0;
            dataCount = 0;
            headerLen = 0;
            std::memset(buffer, 0, sizeof(buffer));
            std::memset(frameHeader, 0, sizeof(frameHeader));
        }
    } parserState_;

    // 数据缓存（线程安全）
    mutable std::mutex dataMutex_;
    GCSCommand_T latestCommand_;
    bool hasNewCommand_;

    // 发送队列
    struct SendData {
        uint8_t* data;
        uint16_t len;
    };
    std::queue<SendData> sendQueue_;
    std::mutex sendQueueMutex_;
    std::condition_variable sendCond_;

    // 最大发送队列大小
    static constexpr size_t MAX_SEND_QUEUE_SIZE = 10;

    // 回调函数
    GCSCommandCallback commandCallback_;

    // 周期发送配置
    static constexpr uint32_t PERIODIC_SEND_INTERVAL_MS = 200;  // 发送间隔 200ms (5Hz)
    std::atomic<uint32_t> telemetrySeqId_;  // 遥测序号
};

} // namespace planning_base_copy
} // namespace mdc

#endif // UDP_COMMUNICATOR_H
