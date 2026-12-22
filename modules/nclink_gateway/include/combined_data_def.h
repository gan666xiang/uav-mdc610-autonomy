#ifndef COMBINED_DATA_DEF_H
#define COMBINED_DATA_DEF_H

#include <cstdint>

// 基本类型定义（与根目录interface.h保持一致）
typedef double real_T;
typedef float real32_T;
typedef unsigned short uint16_T;
typedef signed char int8_T;
typedef unsigned char boolean_t;
typedef int int32_T;
typedef unsigned char uint8_T;

#pragma pack(push, 1) // 强制1字节对齐，确保内存布局紧凑

// 组合结构体：直接在内部定义地面站数据和规划数据的字段
struct CombinedSocToMcuData {

    // ==========================================
    // 1. 地面站数据部分 (GS Data) - 展开定义
    // ==========================================
    struct {
        // PID参数 (26个float)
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
    } gsData;


    // ==========================================
    // 2. 规划结果部分 (Planning Data) - 使用AvoiControlQStructc
    // ==========================================
    struct {
        uint8_t  LidarValid;      // 雷达数据有效性
        real32_T Xpositon;        // X位置 (m) - Server端已转换为m单位
        real32_T Yposition;       // Y位置 (m) - Server端已转换为m单位
        real32_T Zposition;       // Z位置 (m) - Server端已转换为m单位
        real32_T Xspeed;          // X速度 (m/s) - Server端已转换为m/s单位
        real32_T Yspeed;          // Y速度 (m/s) - Server端已转换为m/s单位
        real32_T Zspeed;          // Z速度 (m/s) - 飞控接口约定上向为正
        real32_T pitch;           // 俯仰角 (rad) - Server端已转换为rad单位
        real32_T roll;            // 滚转角 (rad) - Server端已转换为rad单位
        real32_T heading;         // 航向角 (rad) - Server端已转换为rad单位
        real32_T Yaw_rate;        // 偏航角速度 (deg/s) - 飞控接口约定右偏航为正
        uint8_t  FlyStatus;       // 飞行状态 (0=正常, 1=避障)
        uint8_t  fail;            // 规划失败标志 (0=成功, 1=失败)
        uint8_t  com_plan_fail;   // 通信/规划失败标志
        int32_t  Plan_CmdIdx;     // 命令索引 (1/3/13/14/15/18)
        real32_T yaw_error;       // 航向角误差 (rad) - Server端已转换为rad单位
        real32_T TimeStamp;       // 时间戳 (s) - Server端已转换为s单位，类型改为float
    } planData;

};

#pragma pack(pop)

#endif // COMBINED_DATA_DEF_H
