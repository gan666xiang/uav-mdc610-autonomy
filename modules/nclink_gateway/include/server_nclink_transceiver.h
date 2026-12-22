#ifndef NCLINK_TRANSCEIVER_H
#define NCLINK_TRANSCEIVER_H

#include <iostream>
#include <string>
#include <vector>
#include <thread>
#include <mutex>
#include <atomic>
#include <functional>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <fcntl.h>
#include <termios.h>
#include <cstring>
#include <cstdint>

// NCLink协议常量定义
#define NCLink_Head0 0xFF
#define NCLink_Head1 0xFC
#define NCLink_End0  0xA1
#define NCLink_End1  0xA2
#define BufferSizeMax (65536*2)

// 数据长度类型 - 支持扩展长度(2字节)
typedef uint16_t nclink_len_t;

// 字节操作宏
#define BYTE0(dwTemp)       ( *( (char *)(&dwTemp)      ) )
#define BYTE1(dwTemp)       ( *( (char *)(&dwTemp) + 1) )
#define BYTE2(dwTemp)       ( *( (char *)(&dwTemp) + 2) )
#define BYTE3(dwTemp)       ( *( (char *)(&dwTemp) + 3) )

// 功能字定义
#define NCLINK_SEND_EXTU_FCS     0x40  // 地面站发送ExtU_FCS_T数据
#define CMD_CHECK_RESPONSE  0xF0  // 校验响应

// 地面遥控指令枚举
typedef enum {
    CMD_EXTERNAL_CONTROL =1,    /**外控*/
    CMD_MIXED_CONTROL = 2,       /**混控*/
    CMD_PROGRAM_CONTROL = 3,     /**程控*/
    CMD_CLIMB = 4,               /**爬升*/
    CMD_CRUISE = 5,              /**定高/平飞*/
    CMD_DESCENT = 6,             /**下滑*/
    CMD_DISABLE_ALT_HOLD = 7,    /**断开定高*/
    CMD_HEADING_HOLD = 8,        /**定向/直飞*/
    CMD_LEFT_CIRCLE = 9,         /**左盘旋*/
    CMD_RIGHT_CIRCLE = 10,        /**右盘旋*/
    CMD_HEADING_LOCK = 11,        /**航向保持*/
    CMD_ENGINE_START = 12,        /**开车准备*/
    CMD_ENGINE_STOP = 13,         /**停车*/
    CMD_AUTO_TAKEOFF = 14,        /**自动起飞*/
    CMD_AUTO_LAND = 15,           /**自动着陆*/
    CMD_HOVER = 16,               /**悬停*/
    CMD_RETURN_TO_HOME = 17,      /**复原*/
    CMD_PRE_CONTROL = 18,         /**预控*/
    CMD_GROUND_SPEED = 19,        /**地速飞行*/
    CMD_AIR_SPEED = 20,           /**空速飞行*/
    CMD_TAKEOFF_PREP = 21,        /**起飞准备*/
    CMD_MANUAL_TAKEOFF = 22,      /**人工起飞*/
    CMD_MANUAL_LAND = 23          /**人工着陆*/
} CmdIdx;

// 遥调指令枚举
typedef enum {
    MISSION_PITCH_ADJ = 10111,     /**俯仰角遥调*/
    MISSION_ROLL_ADJ = 10112,      /**滚转角遥调*/
    MISSION_HEADING_ADJ = 10113,   /**航向角遥调*/
    MISSION_VX_ADJ = 9531,         /**纵向速度遥调*/
    MISSION_VY_ADJ = 9532,         /**横向速度遥调*/
    MISSION_VZ_ADJ = 9533,         /**升降速度遥调*/
    MISSION_X_POS_ADJ = 9023,      /**纵向位置遥调*/
    MISSION_Y_POS_ADJ = 9024,      /**横向位置遥调*/
    MISSION_ALT_ADJ = 1021         /**高度遥调*/
} CmdMission;

// ExtU_FCS_T结构体定义
struct ExtU_FCS_T {
    // PID参数
    float F_KaPHI;    // 滚转姿态环比例系数
    float F_KaP;      // 滚转速度环比例系数
    float F_KaY;      // 偏航速度环比例系数
    float F_IaY;      // 偏航速度环积分系数
    float F_KaVy;     // 横向速度环比例系数
    float F_IaVy;     // 横向速度环积分系数
    float F_KaAy;     // 横向加速度环比例系数
    float F_KeTHETA;  // 俯仰姿态环比例系数
    float F_KeQ;      // 俯仰速度环比例系数
    float F_KeX;      // 纵向位置环比例系数
    float F_IeX;      // 纵向位置环积分系数
    float F_KeVx;     // 纵向速度环比例系数
    float F_IeVx;     // 纵向速度环积分系数
    float F_KeAx;     // 纵向加速度环比例系数
    float F_KrR;      // 滚转速度环比例系数
    float F_IrR;      // 滚转速度环积分系数
    float F_KrAy;     // 新增参数
    float F_KrPSI;    // 偏航姿态环比例系数
    float F_KcH;      // 高度环比例系数
    float F_IcH;      // 高度环积分系数
    float F_KcHdot;   // 高度速度环比例系数
    float F_IcHdot;   // 高度速度环积分系数
    float F_KcAz;     // 垂直加速度环比例系数
    float F_IgRPM;    // 新增参数
    float F_KgRPM;    // 新增参数
    float F_Scale_factor; // 缩放因子

    // 【新增】附加参数
    float XaccLMT;          // X轴加速度限制
    float YaccLMT;          // Y轴加速度限制
    float Hground;          // 地面高度
    float AutoTakeoffHcmd;  // 自动起飞高度命令

    // 指令信息
    int32_t CmdIdx;    // 命令索引
    int32_t CmdMission; // 任务命令
    float CmdMissionVal; // 任务命令值
};


// 添加回调函数类型定义
typedef std::function<void(const ExtU_FCS_T*)> ExtU_FCSCallback;

// 数据转发器类
class NCLinkTransceiver {
public:
    NCLinkTransceiver();
    ~NCLinkTransceiver();
    
    // 初始化函数
    bool initUDP(const std::string& localIP, uint16_t localPort, 
                 const std::string& remoteIP, uint16_t remotePort);
    
    // 设置透传模块
    void setTransparentModule(const std::string& ip, uint16_t port);
    
    // 启动和停止
    void start();
    void stop();
    
    // 数据发送函数
    void sendExtU_FCS(const ExtU_FCS_T* data);
    void sendCheckResponse(uint8_t cmd, uint8_t status);
    // 发送上线包
    void sendOnlinePacket();
    // 添加设置回调函数的方法
    void setExtU_FCSCallback(const ExtU_FCSCallback& callback);

private:
    // 网络相关
    int udpSocket_;
    struct sockaddr_in remoteAddr_;
    struct sockaddr_in transparentAddr_;  // 透传模块地址
    bool useTransparent_;                 // 是否使用透传
    std::string localIP_, remoteIP_;
    uint16_t localPort_, remotePort_;
    
    // 线程控制
    std::atomic<bool> running_;
    std::thread udpThread_;
    std::mutex sendMutex_;
    
    // 协议解析状态
    struct {
        uint8_t buffer[BufferSizeMax];
        uint8_t data_len, data_cnt;
        uint8_t state;
    } parserState_;

    // 添加回调函数成员
    ExtU_FCSCallback extU_FCSCallback_;
    // 添加解析ExtU_FCS数据的函数
    bool parseExtU_FCSData(const uint8_t* rawData, nclink_len_t dataLen, ExtU_FCS_T* result);

    // 工具函数
    void udpReceiveThread();
    void parseNCLinkData(uint8_t data);
    void processNCLinkFrame(uint8_t* data, nclink_len_t len);
    void sendNCLinkFrame(uint8_t cmd, uint8_t* data, nclink_len_t len);


    uint8_t calculateChecksum(uint8_t* data, uint8_t len);
    void float2Byte(float value, uint8_t* bytes);
    float byte2Float(uint8_t* bytes);
    void int32ToBytes(int32_t value, uint8_t* bytes);
    int32_t bytesToInt32(uint8_t* bytes);
};

#endif // NCLINK_TRANSCEIVER_H