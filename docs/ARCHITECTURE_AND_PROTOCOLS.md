# 无人机自主避障与飞控全链路技术梳理（系统架构与五层通信协议详解）

本文基于项目源码逐层梳理，整合了以下**四个**核心代码库：
- **机载高算力平台（华为 MDC610 SoC 端 / AUTOSAR AP）**：SoC AUTOSAR AP 应用工程
- **机载实时飞控（华为 MDC610 MCU 端 / TriCore TC39x + AUTOSAR CP）**：MCU AUTOSAR CP 实时飞控工程
- **六旋翼动力学 HIL 闭环模拟机与 CAN 桥接**：HIL 六旋翼动力学模拟与 CAN 桥接工程
- **机载视觉感知交付模块（Ascend NPU YOLOv5）**：机载视觉感知模块（Ascend NPU YOLOv5）

> [!TIP]
> **一句话定位你的项目（简历/面试开场可用）**：
> 基于**华为 MDC610 异构计算平台（Ascend/ARM SoC AUTOSAR AP + 英飞凌 TC39x MCU AUTOSAR CP）**构建的六旋翼无人机自主感知、规划与实时飞控闭环系统，打通了**激光雷达 + 相机 + 组合惯导 + 激光高度计 + 遥控器 + DroneCAN 好盈电调**多传感器/执行器接入、**DDS/MBUF + SOME/IP + DroneCAN + NCLink UDP** 多层协议栈，以及基于 **USBCAN-II + Simulink 六旋翼动力学 + AirSim** 的硬件在环（HIL）全链路闭环验证。

---

## 1. 系统总体链路架构（实机 & HIL 统一视图）

整个系统采用**“地面站（PC1） ↔ MDC610 SoC（感知/规划/通信代理） ↔ MDC610 MCU（飞控律） ↔ 动力执行/动力学闭环（实机电调+传感器 或 HIL 模拟机+AirSim）”**的四级异构架构，相机检测模块作为感知层与激光雷达并行的独立进程接入片内 DDS 总线。

```mermaid
flowchart LR
    subgraph GCS["地面站 PC1 (192.168.16.13)"]
        GCS_WEB["Apollo GCS Web\nUDP :30509 / :18511"]
        FOXGLOVE["Foxglove 3D 调试\nUDP :9384"]
    end

    subgraph SENSORS["机载传感器 (实机) / HIL 注入"]
        LIDAR["RS-LiDAR-M1\nUDP MSOP:2368 / DIFOP:7788"]
        CAM_HW["机载相机 (1080p UYVY)\nMDC 相机平台服务"]
        INS_HW["组合导航 INS/UKF\nSoC can0 / MCU CAN03"]
        ALT_HW["激光高度计\nSoC can2 / MCU CAN05 (0x003)"]
        RC_HW["遥控器接收机\nMCU CAN04 (0x187~0x189)"]
    end

    subgraph MDC_SOC["华为 MDC610 SoC 端 (eth0.12: 192.168.16.116 / 内网 DDS: 192.168.10.6)"]
        LIDAR_PROC["LidarDetectionExecutable1\n点云聚类+跟踪+坐标变换"]
        CAM_PROC["CameraDetectionExecutable2\n(集成 camera_交付 uav_yolov5.om)"]
        PLAN_PROC["planning_base_copyExecutable4\nEgoPlanner 9.2 (2Hz规划+100Hz控制)"]
        SOMEIP_SRV["SomeipEventToMcuServerExe\n上行聚合代理 (GCS+规划)"]
        SOMEIP_CLI["SomeipEventToMcuClientExe\n下行遥测拆帧+黑匣子落盘"]
    end

    subgraph MDC_MCU["华为 MDC610 MCU 端 (TriCore TC39x / AUTOSAR CP)"]
        MCU_GP4["GP4: 外设 CAN 采集核\nCAN03惯导 + CAN04遥控 + CAN05高度"]
        MCU_GP2["GP2: 飞控律与跨核通信核\nSimulink FCS_step + SOME/IP收发"]
        MCU_GP3["GP3: 动力执行核 (CAN01)\n实机DroneCAN电调 / HIL原始PWM"]
    end

    subgraph PLANT["执行层 (实机) / HIL 闭环 (PC2+PC3)"]
        ESC["实机: 6路好盈 DroneCAN 电调\n或 HIL PC2: controlcan_V14\nUSBCAN-II + Simulink 100Hz"]
        AIRSIM["HIL PC3: Windows AirSim\nUDP :18520 同步位姿\n生成 M1 仿真点云"]
    end

    GCS_WEB -- "NCLink 0x40 (PID/任务)\nUDP :18504" --> SOMEIP_SRV
    SOMEIP_CLI -- "NCLink 0x41~0x4A (2Hz)\nUDP :18506 -> :30509" --> GCS_WEB
    GCS_WEB -- "NCLink 0x70 (目标点/速度)\nUDP :18510" --> PLAN_PROC
    PLAN_PROC -- "NCLink 0x71 (5Hz 轨迹/障碍物)\nUDP -> :18511" --> GCS_WEB

    LIDAR -- "Ethernet UDP 组播" --> LIDAR_PROC
    LIDAR_PROC -. "JSON 原始聚类" .-> FOXGLOVE
    CAM_HW -- "DDS+MBUF 零拷贝\nInst 33 / Domain 1" --> CAM_PROC
    INS_HW -- "SocketCAN can0" --> LIDAR_PROC
    INS_HW -- "SocketCAN can0" --> PLAN_PROC
    ALT_HW -- "SocketCAN can2" --> LIDAR_PROC
    ALT_HW -- "SocketCAN can2" --> PLAN_PROC

    INS_HW -- "SDK_CAN_CHL03" --> MCU_GP4
    ALT_HW -- "SDK_CAN_CHL05" --> MCU_GP4
    RC_HW -- "SDK_CAN_CHL04" --> MCU_GP4
    MCU_GP4 -- "AUTOSAR CP 核间 SWC\nSDK_SendSwcData (512B)" --> MCU_GP2
    MCU_GP2 -- "FCS_Y.pwms[0..5]" --> MCU_GP3
    MCU_GP3 -. "6路 ESC 遥测回传\ngetAllESCStatus" .-> MCU_GP2

    LIDAR_PROC -- "DDS Object3dArray\nInst 20001 / Domain 30" --> PLAN_PROC
    CAM_PROC -- "DDS Object2dArray\nInst 20000 / Domain 30" --> PLAN_PROC
    PLAN_PROC -- "DDS PlanningResult (50Hz)\nInst 20002 / Domain 30" --> SOMEIP_SRV

    SOMEIP_SRV -- "SOME/IP Svc 1795 / UDP :35002\nSDK_ReadHostData" --> MCU_GP2
    MCU_GP2 -- "SOME/IP Svc 1793 / UDP :51797\nSDK_SendHostData (<=1396B)" --> SOMEIP_CLI

    MCU_GP3 -- "CAN01: 实机 DroneCAN 扩展帧\n或 HIL 标准帧 0x100/0x101" --> ESC
    ESC -. "实机: DroneCAN ESC Status\n(RPM/电压/电流/温度)" .-> MCU_GP3
    ESC -- "HIL: CAN 回灌模拟 INS\n(0x290~0x371, 100Hz)" --> INS_HW
    ESC -- "POSIX SHM /drone_shm\n-> UDP :18520 JSON" --> AIRSIM
    AIRSIM -- "仿真 M1 MSOP/DIFOP\nUDP :2368 / :7788" --> LIDAR
```

### 关键服务启动顺序与进程分工（MDC610 SoC 侧 + MCU 多核侧）

#### A. SoC 侧进程分工（AUTOSAR AP）

参考 `start_mdc_services.sh`，开机先在网卡 `eth0.12` 上配置地面站网段 `192.168.16.116/24`，随后按依赖顺序拉起核心进程：

| 进程名 | 核心职责 | 主要输入 | 主要输出 |
| :--- | :--- | :--- | :--- |
| `SomeipEventToMcuClientExe` | MCU→SoC 遥测接收、二进制飞行日志落盘、转发地面站 | SOME/IP `Svc 1793` | 二进制日志 + NCLink UDP `0x41~0x4A` |
| `SomeipEventToMcuServerExe` | 地面站控制指令 + 规划结果聚合，下发 MCU | NCLink UDP `0x40` + DDS `Inst 20002` | SOME/IP `Svc 1795` + `0x00` 30s 心跳 |
| `LidarDetectionExecutable1` | 激光雷达点云处理、地面分割、3D 聚类/卡尔曼跟踪、坐标变换 | RS-M1 UDP + `can0`/`can2` | DDS `Object3dArray (20001)` + Foxglove UDP |
| `planning_base_copyExecutable4` | 融合惯导与障碍物，运行 EgoPlanner 9.2 航迹规划与状态机 | `can0`/`can2` + DDS `20001`/`20000` + NCLink `0x70` | DDS `PlanningResult (20002)` + NCLink `0x71` |
| `CameraDetectionExecutable2` / `camera_det` | 相机 MBUF 零拷贝取帧、DVPP 预处理、Ascend NPU YOLOv5 推理 | DDS+MBUF `Inst 33` | DDS `Object2dArray (20000)` / `ObjectArray (1001)` |
| `transferExecutable4` | 预留数据中转/调试订阅节点 | DDS `20000` / `20001` / `20002` | 回调日志（框架扩展位） |

#### B. MCU 侧多核分区架构（英飞凌 TriCore TC39x + AUTOSAR CP）

`mcu_project` 基于华为 MDC MCU SDK（`libhss.a`）与 AUTOSAR CP 规范构建，将实时飞控任务拆分到 **GP1~GP4** 四个通用处理分区（General Purpose Core/Partition），通过核间 SWC 接口 `SDK_SendSwcData` / `SDK_ReadSwcData` 通信：

| MCU 分区 | 源码入口 | 核心职责 | 绑定的硬件接口 / 通信 |
| :--- | :--- | :--- | :--- |
| **`GP4`** | `user_app_gp4.c`、`gp4_to_gp3.c` | **外设传感器与遥控器 CAN 采集**：读空三路 CAN 缓冲、执行航向/高度毛刺滤波与坐标系转换，打包 512B 结构体发往 GP2 | `SDK_CAN_CHL03` (惯导)、`SDK_CAN_CHL04` (遥控器)、`SDK_CAN_CHL05` (激光高度计) → `SDK_SendSwcData(SDK_GP2)` |
| **`GP2`** | `user_app_gp2.c`、`ert_main.c`、`gp2_to_gp3.c` | **飞控律解算 + SoC 跨核通信**：运行 Simulink 生成的 `FCS_step()` 六旋翼串级 PID 与 GNC 导引律；通过 SOME/IP 接收地面站+规划指令，并上报全量飞控状态与 6 路电调遥测 | `SDK_ReadSwcData(SDK_GP4)` + `SDK_ReadHostData` (SOME/IP 1795) + `SDK_SendHostData` (SOME/IP 1793, ≤1396B) |
| **`GP3`** | `user_app_gp3.c`、`gp3_to_gp2.c`、`mcu_hil.c` | **动力输出与电调监控**：将 `FCS_Y.pwms[0..5]` 既经 **DroneCAN/UAVCAN** 驱动实机 6 路好盈电调并采集转速/电压/电流/温度，又经原始标准帧输出给 HIL 模拟机 | `SDK_CAN_CHL01`（29-bit DroneCAN 扩展帧 ↔ 好盈电调；11-bit 标准帧 `0x100/0x101` → HIL HIL 动力学模拟机） |
| **`GP1`** | `user_app_gp1.c` | 预留空闲核（未部署业务代码） | — |

---

## 2. 五层通讯协议体系详解

系统按“片外物理总线 → 片内高性能中间件 → 片内异构核通信 → 机地无线/以太网链路 → 传感器/仿真协议”分层解耦，每层协议均可在源码中一一对应。

### 2.1 CAN 总线协议（500 kbps，标准帧 11-bit & DroneCAN 29-bit 扩展帧）

系统共有三类 CAN 接口形态：**MDC SoC 通过 Linux SocketCAN (`PF_CAN/SOCK_RAW/CAN_RAW`) 监听双路 CAN**；**MDC MCU 通过 AUTOSAR CP 驱动 (`SDK_CanReceive/Transmit`) 管理 4 路物理 CAN（CHL01/03/04/05）**；**PC2 HIL 模拟机通过周立功 USBCAN-II (`VCI_USBCAN2`, `Timing0=0x00, Timing1=0x1C`) 闭环交互**。

#### A. 导航与高度传感器 CAN 协议（SoC `can0`/`can2` 与 MCU `CHL03`/`CHL05` 同源）

定义于 `integrated_inertial_parser.h`、`integrated_inertial_parser.cpp` 及 MCU 侧 `gp4_to_gp3.c`，SoC 侧全部启用内核级 `CAN_RAW_FILTER` 硬件过滤：

| 总线通道 (SoC / MCU) | CAN ID | 报文名 | 载荷布局（小端序，`#pragma pack(1)`） | 缩放系数与坐标变换（SoC 规划 vs MCU 飞控） |
| :--- | :--- | :--- | :--- | :--- |
| `can0` / `CHL03` | `0x290` | `IMU_GYRO` | `int16 gx, gy, gz` + 2B 保留 | SoC: `×0.001 rad/s` (FRD→FLU)；MCU: `×0.001 rad/s → deg/s` (`p, q, r`) |
| `can0` / `CHL03` | `0x338` | `IMU_ACC` | `int16 ax, ay, az` + 2B 保留 | `×0.001 m/s²`（机体系三轴加速度） |
| `can0` | `0x304` | `UKF_INFO` | `int32 timestamp` + 4B 保留 | 系统时间戳（us） |
| `can0` | `0x305` | `UKF_QUAT` | `int16 q0, q1, q2, q3` | `×(1/32767.0)` 归一化四元数 |
| `can0` / `CHL03` | `0x306` | `UKF_Euler` | `int16 roll, pitch, yaw` + 2B 保留 | `×0.0001 rad` (NED)；SoC 转 ENU (`yaw_enu = π/2 - yaw_ned`)；MCU 经 **30° 航向跳变防抖+50 帧防锁死**后转为 `deg` (`0~360°`) |
| `can0` / `CHL03` | `0x308` | `UKF_POS` | `int32 lat, lon` | `×1e-7 deg`；SoC 首帧锁定原点，经 **GeographicLib** 转为 Local ENU XY |
| `can0` | `0x309` | `UKF_HEIGHT` | `int32 altitude_rad, altitude_pre` | `×0.001 m`（惯导绝对/预测高度，作备份记录） |
| `can0` / `CHL03` | `0x311` | `UKF_NED_VEL` | `int16 vn, ve, vd` + 2B 保留 | SoC: `×0.001 m/s` 转 ENU；MCU: 按 `×0.01` 投影为机体系纵向/横向/垂向地速 `Vx_GS, Vy_GS, VZG` |
| `can0` | `0x313` | `UKF_BODY_VEL` | `int16 vx, vy, vz` + 2B 保留 | `×0.01 m/s`（cm/s → m/s） |
| `can0` | `0x371` | `YAW_ANGLE` | `uint16 course, course_acc` + 4B 保留 | `×0.01 deg`（GPS 航迹角与精度） |
| `can2` / `CHL05` | `0x003` | `LIDAR_ALTITUDE_003` | 2B `uint16 altitude_cm`（小端） | `×0.01 m`；SoC 做 `[-2, 300]m` + `1.5m + 8.0m/s·dt` 跳变滤波作 ENU Z；MCU 做 `1.0m` 限幅滤波作 `RH` |

#### B. 遥控器 RC CAN 协议（MCU `SDK_CAN_CHL04`）

定义于 `gp4_to_gp3.c`，外部遥控接收机将 SBUS 通道值（`0x0160 ~ 0x06A0`，即 `352 ~ 1696`）转为标准 CAN 帧送入 MCU GP4：

| CAN ID | 载荷布局（大端序 `uint16`） | 业务映射 |
| :--- | :--- | :--- |
| `0x187` | 4 路摇杆通道（`[0..1] Roll, [2..3] Pitch, [4..5] Col/油门, [6..7] Yaw`） | 经 `mapCanData()` 线性映射到 `[0, 65535]` 写入 `FCS_U.DataFtb` |
| `0x188` | 4 路开关通道（`SA, SB, SE, SF`） | `SE=0x0160`→外控(`CmdIdx=1`)；`SA=0x06A0`→模式(`21`)；`SB`→起飞(`14`)/降落(`15`)；`SF`→手/自总开关 `Switch (0/1)` |
| `0x189` | 拨杆通道（`SC, SD, SH`） | `SC`→人工起飞(`22`)/人工着陆(`23`)；`SD`→停机(`13`)/解停(`16`)；`SH`→飞控复位(`17`) |

#### C. 实机好盈电调 DroneCAN / UAVCAN 双向协议（MCU `SDK_CAN_CHL01`，29-bit 扩展帧）

定义于 `gp3_to_gp2.c`、`main_.c` 与底层适配 `socketcan.c`：
- 基于开源 **libcanard (UAVCAN v0 / DroneCAN)** 协议栈，本地飞控节点 ID `LOCAL_NODE_ID = 127`，静态内存池 `8192 B`；底层将 `socketcanTransmit/Receive` 桥接到 `SDK_CanTransmit/Receive(SDK_CAN_CHL01)`，并按 `SDK_CAN_TYPE_EXTENDARD` 处理 29 位扩展帧 ID（屏蔽/还原 bit 31 `CANARD_CAN_FRAME_EFF`）。
- **控制下行（MCU → 6 路好盈电调）**：
  - `uavcan.protocol.NodeStatus`（1 Hz 节点心跳）；
  - `ardupilot.indication.SafetyState (SAFETY_OFF)` + `uavcan.equipment.safety.ArmingStatus (FULLY_ARMED)`（2 Hz 解锁安全锁）；
  - `uavcan.equipment.esc.RawCommand`（周期发送 6 路油门量，将 `FCS_Y.pwms[0..5]` 线性映射并限幅到 `[0, 8191]`）。
- **遥测上行（6 路电调 → MCU）**：
  - 订阅广播 `uavcan.equipment.esc.Status`（节点索引 1~6），解码**转速 RPM、母线电压、相电流、MOS 温度、功率百分比、错误计数**存入 `esc_node_states[7]`，由 GP2 `sendToSoc()` 封装进 `Expanded_ExtY_FCS_T` 上报给 SoC 和地面站（NCLink `0x4A`）。

#### D. HIL 电机 PWM 原始 CAN 协议（MCU `SDK_CAN_CHL01` → HIL 动力学模拟机）

定义于 MCU `mcu_hil.c` 与 PC2 `controlcan.cpp`：

| CAN ID | DLC | 字节序与编码 | 物理含义 |
| :--- | :--- | :--- | :--- |
| `0x100` | 8 | 4 个 `uint16` **大端序**（`Data[0]<<8 \| Data[1]`） | 电机 1~4 PWM，PC2 除以 `1000.0` 归一化到 `[0, 1]` |
| `0x101` | 4 | 2 个 `uint16` **大端序** | 电机 5~6 PWM，PC2 除以 `1000.0` 归一化到 `[0, 1]` |

> [!NOTE]
> **面试防踩坑提醒（实机 vs HIL 协议差异）**：
> 在 `controlcan.cpp` 中，HIL 模拟机额外发送了 `0x310 (UKF_GS_VEL)`，且对部分字段采用了与早期仿真 MCU 对齐的刻度（如 `0x306` 按 `deg × 100`、`0x313` 乘以 `0.01` 而非 `100`），且 `transmit_func` 中 `VCI_CAN_OBJ ins_can_msgs[8]` 实际写入了 `case 0..8` 共 9 帧（潜在栈越界隐患）。面试如被问到“实机与 HIL 切换如何保证一致”，可以准确指出**总线物理层与 CAN ID 完全同源，但在跨版本联调时需要严格校验量纲缩放因子（如 rad/deg、cm/mm）与字节序**。

---

### 2.2 片内 DDS 通信协议（AUTOSAR AP `ara::com` / SCFI）

MDC610 SoC 上各应用进程间通过基于以太网虚拟通道 `Host0DpEthernetCommConnector`（IP：`192.168.10.6`）的 **DDS（Data Distribution Service）** 实现发布/订阅解耦，配置集中在各进程的 `dds.json` 和 `scfi_mapping.yaml` 中：

| 服务接口 | Service ID | Event / Topic | Instance ID | Domain ID | 发布方 → 订阅方 | 关键特征 |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| `CameraDecodedMbufServiceInterface` | `2434` | `cameraDecodedMbufEvent` (`CameraDecodedDdsEvent`) | `33`（范围 21~35） | `1` | MDC 相机平台服务 → 相机检测进程 | **`isDpRawData: true`**，底层走 **MBUF 零拷贝共享内存** |
| `ObjectArrayInterface` | `3840` | `ObjectArrayEvent` (`ObjectArrayDdsEvent`) | `1001`（范围 1001~1015） | `0` | 独立视觉模块 独立版 → 下游消费端 | 独立交付态 2D/3D 通用检测接口 |
| `Object2dArrayIntf` | `3841` | `Object2dArray` (`Object2dArrayDdsEvent`) | `20000` | `30` | `CameraDetectionExecutable2` → 规划 / `transfer` | 归一化 `[0,1]` 图像坐标系 2D 框 |
| `Object3dArrayIntf` | `3842` | `Object3dArray` (`Object3dArrayDdsEvent`) | `20001` | `30` | `LidarDetectionExecutable1` → 规划 / `transfer` | `local_enu` 坐标系 3D 跟踪障碍物（中心+长宽高+航向） |
| `PlanningResultIntf_copy` | `1` | `PlanningResult` (`TopicOfPlanningResult`) | `20002` | `30` | `planning_base_copyExecutable4` → `SomeipEventToMcuServerExe` / `transfer` | `PlanningResultForControl` 50Hz 速度与状态指令 |

**`PlanningResultForControl` 字段语义映射**（见 `ego_planner_manager.cpp` 与 `server_activity.cpp`）：
- 规划端先将 NED 规划速度按实时航向旋转为**机体系速度**（前/右/上），乘以 `1000` 转为整型 `mm/s` 填入 `xspeed/yspeed/zspeed`（同时镜像写入 `xposition/yposition/zposition`）；
- `heading` 复用承载 `yaw_error (mrad)`，`YawRate` 承载 `yaw_rate (mrad/s)`，`XDis` 复用承载时间戳 `(ms)`，`coordinate` 复用承载 `LidarValid (0/1)`，`MKAngle` 承载指令 ID (`1=外控, 3=程控, 13=停车, 14=起飞, 15=降落, 18=预控`)，`FlightStatus` 承载 `fly_status (0=正常, 1=避障)`，`DevStatus` 承载 `fail_flag (0=成功, 1=失败)`。

---

### 2.3 片内 SoC ↔ MCU SOME/IP 协议（`ara::com` / `vsomeip`）

定义于 `vsomeip.json` 与 `network_binding.json`，经 `someipd` 路由，采用无连接 UDP Event 推送原始字节数组 `AppDataBySomeip`（`#pragma pack(1)` 1 字节对齐结构体直拷）：

| 方向 | 进程 / Port | Service ID | Instance | Event ID / Group | UDP 端口 | 载荷结构 |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **上行 SoC → MCU** | `SomeipEventToMcuServerExe` (`SocToMcuPPort`) | `1795` (`0x0703`) | `2` | `32769` (`0x8001`) / Group `1` | `35002` | `CombinedSocToMcuData` = `gsData`（26 个 PID + 4 个限制参数 + 3 个地面站指令）+ `planData`（已还原为 `m/s`、`rad`、`s` 的避障控制结构） |
| **下行 MCU → SoC** | `SomeipEventToMcuClientExe` (`SocFromMcuRPort`) | `1793` (`0x0701`) | `2` | `32769` (`0x8001`) / Group `1` | `51797` | `Expanded_ExtY_FCS_T`（8 路 PWM、经纬高/速度/角速率/姿态、全套内外环控制变量、GNCBus、避障标志、遥控/地面站回显、航段信息、PID 参数、6 路 ESC 电调遥测、时间戳） |

---

### 2.4 机地自定义二进制协议：NCLink（UDP）

地面站（`192.168.16.13`）与 MDC610（`192.168.16.116`）之间采用统一的 **NCLink** 自定义二进制帧协议，支持**状态机逐字节解析**以抵御粘包/半包/错字节干扰。

#### 统一帧格式（总长 = `N + 8` 字节）

| 字段 | 长度 | 值 / 规则 |
| :--- | :--- | :--- |
| `HEAD0`, `HEAD1` | 2 B | 固定帧头 `0xFF`, `0xFC` |
| `CMD` | 1 B | 功能字（区分业务类型） |
| `LEN_H`, `LEN_L` | 2 B | **大端序** `uint16` 载荷字节数 `N`（上限 65535 B） |
| `DATA` | `N` B | 1 字节对齐二进制载荷（小端序浮/整型） |
| `CHECKSUM` | 1 B | **逐字节异或校验（XOR）**，覆盖 `HEAD0..DATA[N-1]` 全部 `5+N` 字节 |
| `END0`, `END1` | 2 B | 固定帧尾 `0xA1`, `0xA2` |

#### 两条独立的业务 UDP 通道与功能字分配

| 业务通道 | 本地端口 (MDC) | 远端端口 (GCS) | 方向与频率 | 功能字 CMD | 载荷内容 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **飞控上行** (`ServerExe`) | `:18504` | `:30509` | GCS → MDC (事件触发) | `0x40` | `ExtU_FCS_T`（26 PID + 4 附加限制参数 + `CmdIdx/CmdMission/CmdMissionVal`） |
| **飞控心跳** (`ServerExe`) | `:18504` | `:30509` | MDC → GCS (每 30s) | `0x00` | 空载荷在线心跳包 |
| **飞控下行** (`ClientExe`) | `:18506` | `:30509` | MDC → GCS (**2 Hz / 500ms**) | `0x41`~`0x4A` | 将 `Expanded_ExtY_FCS_T` 拆为 10 帧：`0x41` PWMS、`0x42` STATES、`0x43` DATACTRL、`0x44` GNCBUS、`0x45` AVOIFLAG、`0x46` DATAGCS、`0x47` AIM2AB、`0x48` AB、`0x49` PARAM、`0x4A` ESC |
| **规划上行** (`PlanningExe`) | `:18510` | `:30509` | GCS → MDC (事件触发) | `0x70` | `GCSCommand_T`（45 B：序号、时间戳、目标点 XYZ、巡航速度、使能位、`CmdIdx`） |
| **规划下行** (`PlanningExe`) | 随机源端口 | `:18511` | MDC → GCS (**5 Hz / 200ms**) | `0x71` | 变长载荷：`GCSTelemetry_T` 头 + 全局路径点 + 局部轨迹（降采样 ≤50 点防超 MTU）+ 3D 障碍物列表 |

---

### 2.5 传感器原生以太网 & 仿真/调试辅助 UDP 协议

| 链路 | 地址与端口 | 协议 / 格式 | 作用 |
| :--- | :--- | :--- | :--- |
| **RS-LiDAR-M1 点云流** | Host `192.168.1.115` / 组播 `239.255.0.1`，UDP `:2368` (MSOP) / `:7788` (DIFOP) | 速腾聚创 M1 原生 UDP 协议 + gPTP 时钟 | 实机接物理 M1 雷达；HIL 时由 Windows AirSim `airsim_to_m1.py` 按完全一致格式封包注入 |
| **Foxglove 3D 调试导出** | MDC → `192.168.16.13:9384` | UDP JSON (`schema: mdc.raw_clusters.v1`) | 实时输出 `mdc_lidar` 坐标系下的原始聚类中心、尺寸、航向与点数 |
| **HIL 位姿同步桥接** | PC2 → PC3 `UDP :18520` | UDP JSON（经 POSIX SHM `/drone_shm`） | 将 HIL 动力学模拟机 100Hz 解算的经纬高、姿态、速度同步到 AirSim `Drone1` |

---

## 3. 端到端数据收发机制与线程并发模型

```mermaid
sequenceDiagram
    participant GCS as 地面站 (192.168.16.13)
    participant LIDAR as LidarDetectionExe
    participant PLAN as planning_base_copyExe
    participant SRV as SomeipServerExe
    participant MCU as MDC610 MCU (飞控)
    participant CLI as SomeipClientExe

    Note over LIDAR,PLAN: 并行监听 can0 (INS) + can2 (高度计 0x003)
    LIDAR->>PLAN: DDS Object3dArray (Inst 20001, local_enu 3D障碍物)
    GCS->>PLAN: UDP :18510 NCLink 0x70 (目标点/巡航速度/CmdIdx)
    PLAN->>PLAN: PlanningLoop(2Hz) + ControlLoop(100Hz) -> SharedContext
    PLAN->>GCS: UDP :18511 NCLink 0x71 (5Hz 轨迹/障碍物遥测)
    PLAN->>SRV: DDS PlanningResult (Inst 20002, 50Hz 机体系速度)
    GCS->>SRV: UDP :18504 NCLink 0x40 (PID参数/飞控模式指令)
    SRV->>MCU: SOME/IP Svc 1795 (聚合 CombinedSocToMcuData)
    MCU->>MCU: 飞控律解算 -> CAN 0x100/0x101 输出 6 路 PWM
    MCU->>CLI: SOME/IP Svc 1793 (全量 Expanded_ExtY_FCS_T)
    CLI->>CLI: 实时落盘 flight_log_*.bin (300MB 轮转)
    CLI->>GCS: UDP :30509 NCLink 0x41~0x4A (2Hz 拆分为 10 帧)
```

### 3.1 上行控制链路（地面站 + 感知 → 规划 → MCU → 电机）

1. **规划节点多线程解耦**（`planning_base_copy_swc.cpp`、`planning_executor.cpp`）：
   - **CAN 接收线程**（`InertialDataReceiveThread`）：非阻塞 `poll()` 持续清空 `can0`/`can2` 缓冲，更新单例 `IntegratedInertialDataManager`（互斥锁保护 + 快照读取）。
   - **UDP 收发双线程**（`UDPCommunicator`）：非阻塞接收线程（10ms 轮询）逐字节解析 `0x70` 并回调更新目标点；独立发送线程通过条件变量消费有界发送队列，向 `:18511` 推送 `0x71`。
   - **DDS 障碍物回调**：收到 `Object3dArray` 后同步刷新 `EgoPlannerManager` 与 `RealIOAdapterImpl`（附带超时健康监测，超时自动清空障碍物防幽灵障碍）。
   - **EgoPlanner 9.2 双频线程**：`PlanningLoop (2Hz)` 负责重规划与轨迹优化；`ControlLoop (100Hz)` 负责轨迹跟踪与状态机（`IDLE / PREPARING / TAKEOFF / EXECUTING / LANDING / FINISHED / MANUAL_CTRL`），结果写入 `SharedContext`。
   - **主循环（50Hz / 20ms）**：从 `SharedContext` 读取 `final_cmd` 转为 `PlanningResultForControl` 经 DDS 发出（**关键安全设计**：当检测到遥控器接管进入 `MANUAL_CTRL` 时触发**总线静默**，停止发送规划控制指令）；同循环内每 200ms (5Hz) 触发一次地面站遥测发送。
2. **SOME/IP 聚合代理**（`server_activity.cpp`）：
   - **双事件驱动 + 互补缓存**：收到地面站 `0x40` 时，立即打包“最新 `gsData` + 缓存的 `planData`”发送；收到 DDS `PlanningResult`（采用 `while` 批量拉取最多 100 帧防止 DDS 队列积压延迟）时，完成 `mm→m / mrad→rad / ms→s` 单位转换，立即打包“缓存的 `gsData` + 最新 `planData`”通过 `SocToMcuEvent.Send()` 推给 MCU。
3. **MCU 多核闭环 → 实机电调 / HIL 动力学**（`user_app_gp2.c`、`user_app_gp3.c`、`user_app_gp4.c`、`controlcan.cpp`）：
   - **MCU 内部流水线**：`GP4` 采集 CAN03（惯导）+ CAN04（遥控器）+ CAN05（激光高度计），经核间 SWC (`SDK_SendSwcData`) 交给 `GP2`；`GP2` 将其与 `SDK_ReadHostData` 收到的 SoC 指令共同送入 Simulink 飞控模型 `FCS_step()` 计算六旋翼控制律，并将 `FCS_Y` 与电调状态经 `SDK_SendHostData` 上报 SoC；`GP3` 经 `SDK_CAN_CHL01` 输出动力控制（实机走 **DroneCAN `RawCommand`** 驱动 6 路好盈电调并回采 `ESC Status`；HIL 走标准帧 `0x100/0x101` 输出 6 路 PWM）。
   - **HIL 外部闭环**：HIL 动力学模拟机 以 **3 线程 100Hz 定时（`sleep_until` 绝对时间唤醒）**运行：CAN 接收线程收 PWM → 主线程单步执行 Simulink 动力学模型 `Model_step()` 并写 `/drone_shm` → CAN 发送线程回灌模拟 INS；旁路进程 `ubuntu_shm_udp_sender.cpp` 使用**无锁时间戳双读快照（读前/读后比对 `timestamp` 一致性，类 Seqlock 机制）**将状态以 JSON 发往 AirSim `:18520`。

### 3.2 下行遥测与黑匣子链路（MCU → SoC → 地面站）

1. MCU `GP2` 在 `sendToSoc()` 中将 `FCS_Y` 控制律全量输出 + `GP3` 采集的 6 路 DroneCAN 电调状态封装为 `Expanded_ExtY_FCS_T`（≤ `1396 B`），经 `SDK_SendHostData()` 通过 SOME/IP `Svc 1793` 发往 SoC。
2. `client_activity.cpp` 在 `SocFromMcuEvent` 回调（队列深度 100）中接收 `Expanded_ExtY_FCS_T` 字节流：
   - **全量落盘**：每帧附带 8 字节毫秒级系统接收时间戳，以二进制追加写入 `/var/log/uav_flight_logs/flight_log_YYYYMMDD_HHMMSS.bin`，达到 `300 MB` 自动轮转切分，供离线 `parse_flight_log_7.0.py` / `plot_flight_data3.0.py` 复盘。
   - **降频分包转发**：更新互斥锁保护的缓存结构体，由独立转发线程每 **500ms（2Hz）** 拆成 `0x41~0x4A` 共 10 帧 NCLink UDP 报文发往地面站 `192.168.16.13:30509`，兼顾无线数传带宽与高频日志完整性。

---

## 4. 五大传感器/执行器接入与相机集成方案

### 4.1 固态激光雷达（RoboSense RS-LiDAR-M1）

- **接入方式**：千兆以太网 UDP（组播 `239.255.0.1`，MSOP `2368` / DIFOP `7788`），通过 `Pimpl` 封装的 `RoboSenseLidarDriver`（基于 `rs_driver`）接入，开启 `use_lidar_clock=true` 支持 **gPTP 硬件时钟同步**（`lidar_driver.cpp`）。
- **防背压与实时处理流水线**（`sample.cpp`）：
  - 驱动回调将点云压入**有界丢旧队列（drop-oldest）**，避免算法偶发抖动导致历史帧堆积与延迟雪崩。
  - 独立消费线程 `ProcessCloudLoop()` 执行：**Patchwork 地面分割 → 欧氏距离聚类 → 3D 最小外接框 → 卡尔曼滤波多目标跟踪（6 维状态 `[x,y,z,vx,vy,vz]`）**。
  - **统一坐标转换链**：主线程每 10ms（100Hz）从双 CAN 更新 `NavState`（带 1.0s 失活宽限期），使用纯旋转矩阵链 **`LiDAR 系 → (外参) → Body 系 → (R_enu_body + uav_pos) → 规划 Local ENU 系`**，确保感知障碍物与规划器严格同源对齐，再经 DDS `Object3dArray (20001)` 发布。

### 4.2 组合惯导系统（INS/UKF + IMU）

- **接入方式**：MDC610 硬件 `can0` 接口（500 kbps），`LidarDetectionExecutable1` 与 `planning_base_copyExecutable4` 两个进程均通过 Linux SocketCAN 直接订阅同一总线（SocketCAN 支持多进程内核扇出分发，互不抢占）。
- **高精度坐标与姿态对齐**：
  - 使用 **GeographicLib** 以首帧 `0x308` 经纬度建立 WGS84 → 局部切平面（Local ENU）投影原点；
  - 在解析层统一完成航空 **NED/FRD → 规划 ENU/FLU** 转换（欧拉角与陀螺仪轴向映射），并以位掩码 `data_valid`（8 个 bit）+ 分源时间戳（100ms 统一超时窗口）进行有效性判活。

### 4.3 激光高度计（下视定高）

- **接入方式**：独立挂载于 MDC610 `can2` 接口（CAN ID `0x003`，厘米级 16 位无符号整数）。
- **抗干扰与数据源融合**（`integrated_inertial_parser.cpp`）：
  - 针对实飞低空定高需求，用 `can2 (0x003)` 替代惯导气压/GNSS 高度 `0x309` 作为规划 Local ENU 的 Z 轴输入；
  - 内置**合理区间校验（`-2m ~ 300m`）+ 动态速率毛刺剔除（允许跳变上限 = `1.5m + 8.0m/s × dt`）**，防止飞越树冠或建筑物边缘时 Z 轴跳变引发剧烈掉高/爬升。

### 4.4 视觉相机接入与 独立视觉模块 集成到主框架

#### A. 相机硬件到 NPU 推理全流程（`camera_detection_app.cpp`）

1. **零拷贝取帧**：相机接入 MDC 平台解码服务后，以 `1920×1080` **UYVY@8bit (YUV422 packed)** 经 DDS `CameraDecodedMbufServiceInterface`（`instance 33`, `domain 1`, `isDpRawData: true`）通过 MBUF 共享内存池交付，应用调用 `camDetBase.GetMbufImage(33, 5000ms)` 获取（缓冲深度 5）。
2. **格式自适应 + MBUF 防断流机制**：由于实机相机驱动返回的 `imageType` 为内部枚举（如 `1004`），代码基于 `dataSize` 自动识别 YUV420 vs YUV422，执行 `UYVY → YUV422SP` 转换，并**在转换完成后立即调用 `HafImageDestroy` 归还原始 MBUF 缓冲区**，避免驱动缓冲池耗尽导致视频断流。
3. **DVPP 硬件加速预处理**：进程启动时按线程预分配常驻 DVPP 内存，利用昇腾 DVPP 硬件单元完成 `YUV422SP → RGB_UINT8` 与 `1920×1080 → 640×640` 缩放，再转 `float32 [1, 3, 640, 640]` NCHW 归一化张量输入模型。
4. **Ascend NPU 推理与后处理**：加载离线模型 `uav_yolov5.om`（输出 `1×9×8400`：4 维 `xywh` + 5 类别，无 objectness），通过 `uav_yolov5_postprocess.cpp` 支持 `raw_max`（适配导出图内已含 sigmoid 的模型，防止二次 sigmoid 导致置信度全为 1）、`sigmoid_indep`、`softmax`，再经置信度过滤（`0.25`）+ 跨类别 NMS（`IoU=0.35`, `class_agnostic=true`）+ TopK（`100`）输出。

#### B. 独立视觉模块 集成到 SoC 主框架 主框架的对接路径

对比 `CameraDetectionExecutable2` 与 独立视觉模块 可以发现，两者共享同一套 `Adsfi::CameraDetectionApp` 底座，集成非常顺畅：

| 对比维度 | 独立视觉模块（最新独立交付版） | `real_423/CameraDetectionExecutable2`（框架集成版） | 统一集成方式 |
| :--- | :--- | :--- | :--- |
| **输入接入** | DDS+MBUF `Inst 33 / Domain 1` | DDS+MBUF `Inst 33 / Domain 1` | **完全一致，无缝对接** |
| **推理模型与后处理** | `uav_yolov5.om`（5 类 `1×9×8400`）+ `uav_yolov5_postprocess` + `raw_max` + class-agnostic NMS + PPM/JSON 抽帧 | 旧版 `UAV.om`（缺少最新 `uav_yolov5_postprocess` 可配置解码与防二次 sigmoid 修复） | 将 独立视觉模块 的 `uav_yolov5.om`、`uav_yolov5_postprocess.*` 及 `Config.yaml` 项合入 `CameraDetectionExecutable2` |
| **输出发布接口** | `camDetBase.SendObject()` → DDS `ObjectArrayInterface` (`Inst 1001`, `Domain 0`) | 注入 `DetectionResultSendCallback` → `Sample::SendDetectionResults()` → DDS **`Object2dArrayIntf` (`Inst 20000`, `Domain 30`)** | 保留 `DetectionResultSendCallback` 桥接，将 2D 检测框转为 `[0,1]` 归一化坐标发往 `Inst 20000` |
| **下游消费端** | 独立运行/离线可视化 | `planning_base_copyExecutable4` 已在 `dds.json` 和 `sample.cpp` 中预接 `Object2dArrayIntf (Inst 20000)` 订阅线程 | 可直接在规划或融合节点将 2D 视觉语义（类别/置信度）与 `Inst 20001` 的 3D 雷达框做**前融合/后融合（投影匹配）** |

### 4.5 遥控器与 DroneCAN 好盈电调接入（MCU 侧）

- **遥控器（RC）接入**（`gp4_to_gp3.c`）：接收机经 CAN 转接挂载在 `SDK_CAN_CHL04`，`0x187` 承载 4 轴主摇杆（`0x0160~0x06A0` 映射到 `0~65535`），`0x188/0x189` 承载 7 路功能拨杆（手动/自动切换、人工起降、急停、飞控复位），经 GP4 核间传递到 GP2 飞控律，提供最高优先级的安全接管兜底。
- **好盈 DroneCAN 电调接入**（`gp3_to_gp2.c`、`socketcan.c`）：在 AUTOSAR CP 实时核上移植开源 **libcanard**（8KB 静态内存池，无动态堆分配风险），将原 Linux SocketCAN 接口重写适配到 MDC MCU `SDK_CanTransmit/Receive(SDK_CAN_CHL01)`（29 位扩展帧）；GP3 周期下发 `NodeStatus`、`SafetyState`、`ArmingStatus` 与 6 路 `[0, 8191]` `RawCommand` 驱动电机，同时回采 6 路电调的 `ESC Status`（转速、电压、电流、温度、功率百分比）并经 GP2 实时回传地面站监控动力健康。

---

## 5. 找实习面试必讲的 6 个硬核工程亮点

这些都是在代码中真实存在、经得起面试官追问的实战细节：

1. **双 CAN 接口 Socket 饥饿（Starvation）定位与修复**（`双CAN接口饥饿问题修复记录.md`）：
   - **现象**：雷达模块初始化等待高度计 `0x003` 超时，但规划模块正常。
   - **根因**：`can0`（100Hz 惯导）速率远高于 `can2`（低频高度计），雷达侧处理慢导致 `can0` 内核缓冲常驻有数据，原 `poll()` 循环在 `i=0` 读完 1 帧后立即 `return true`，导致 `i=1` 的 `can2` 永远被饿死。
   - **解决**：改为遍历所有 `POLLIN` 就绪描述符并批量非阻塞 `read()` 直至 `EAGAIN`（加单次上限防主线程卡死），一举根治饥饿与缓冲积压。
2. **相机 MBUF 零拷贝防断流与 UYVY 格式适配**：
   - 解决实机相机私有 `imageType (1004)` 导致 HAF/DVPP 拒绝处理的坑，实现基于帧字节数自动推断 + `UYVY → YUV422SP` 转换，并在转换后**第一时间释放原 MBUF**，避免共享内存池耗尽引发断流；同时解决 OM 导出图二次 sigmoid 导致置信度饱和为 `1.0` 的部署问题。
3. **车规级多协议异构通信桥接（AUTOSAR AP/CP + DDS + SOME/IP + DroneCAN + NCLink UDP）**：
   - 深入打通华为 MDC610 异构双平台：SoC（AUTOSAR AP）侧大吞吐图像用 DDS+MBUF 零拷贝、模块间用 DDS 域隔离；SoC↔MCU 跨核用 SOME/IP；MCU（TriCore TC39x AUTOSAR CP）侧用 GP4/GP2/GP3 多核解耦 + `SDK_SendSwcData` 核间通信；动力层用裸机移植版 `libcanard` 跑 DroneCAN；机地数传用自定义紧凑二进制 NCLink（含状态机解析、XOR 校验、50 点轨迹降采样防超 UDP MTU、双频日志落盘与遥测转发）。
4. **安全优先的工程闭环设计（SoC + MCU 双重防护）**：
   - 遥控器手动接管进入 `MANUAL_CTRL` 时规划器主动**总线静默**；MCU 侧对航向角设计了**跨越 ±180° 归一化的 30° 跳变拦截 + 50 帧持续异常防锁死机制**（避免误拦截真实重启/转向）；激光高度计在 SoC（动态速率滤波）与 MCU（1.0m 限幅）两侧均做抗毛刺保护；雷达点云采用**有界丢旧队列**保低延迟；SOME/IP 订阅端采用**批量排空读取**防止旧指令堆积。
5. **无动态内存分配的 DroneCAN (`libcanard`) 嵌入式移植**：
   - 针对实时安全核（TC39x）不允许随意的堆分配、且无 Linux SocketCAN 的特点，采用 8KB 静态内存池 + 29-bit 扩展帧标志位转换层，把原本面向 Linux 的 `escnode-c` 移植到 `SDK_CanTransmit/Receive`，实现 6 路好盈电调的指令下发与全量健康遥测回传。
6. **零代码侵入的 HIL 全链路硬件在环闭环**：
   - 利用 HIL 动力学模拟机（USBCAN-II + Simulink 100Hz 六旋翼动力学 + `/drone_shm` 无锁时间戳双读快照）联动 Windows AirSim，并将仿真点云封包为 **RS-LiDAR-M1 原生 MSOP/DIFOP 报文**，让 MDC610 机载算法在**不改一行感知/规划/飞控代码**的前提下完成全链路实测验证。
