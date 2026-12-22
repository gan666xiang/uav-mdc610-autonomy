# Autonomous UAV Perception, Planning & Cross-Core Communication on Huawei MDC610 (`uav-mdc610-autonomy`)

![Platform](https://img.shields.io/badge/Platform-Huawei%20MDC610%20(SoC%20%2B%20TC39x%20MCU)-blue)
![OS](https://img.shields.io/badge/OS-Embedded%20Linux%20(ARM64)%20%2F%20AUTOSAR%20AP%2BCP-green)
![Language](https://img.shields.io/badge/Language-C%2B%2B14%20%2F%20Shell%20%2F%20Python-orange)
![Protocols](https://img.shields.io/badge/Protocols-SocketCAN%20%7C%20DDS%20%7C%20SOME%2FIP%20%7C%20NCLink%20UDP-purple)

面向六旋翼无人机低空自主避障飞行的 **华为 MDC610 异构计算平台（昇腾 ARM64 SoC + 英飞凌 TC39x 实时 MCU）** 嵌入式软件核心模块与系统架构精选。本仓库展示 SoC 嵌入式 Linux 侧**纯自研核心源码**（激光雷达感知聚类与多目标跟踪、WGS84/NED→ENU 坐标变换、EgoPlanner 多频规划适配、NCLink 自定义二进制 UDP 协议与 SOME/IP 接口定义、Clang aarch64 交叉编译与事务型多进程守护脚本）及完整工程排障复盘。

> ⚠️ **开源合规说明**：本项目依托华为 MDC610 商业 SDK 开发，为遵守第三方软件版权与保密规范，本仓库**已彻底剔除**所有含华为版权声明的 SDK 模板/自动生成文件（`outputcfg/`、`generated/`、`third_party/`、预训练 `.om` 权重及商业驱动头文件），仅保留**纯自研 C++ 核心业务模块、通信配置与运维脚本**，并通过详尽的架构文档与排障记录呈现全链路工程实现。

> 📖 全链路系统架构与 5 层通信协议详解：[docs/ARCHITECTURE_AND_PROTOCOLS.md](docs/ARCHITECTURE_AND_PROTOCOLS.md)  
> 🔧 双路 SocketCAN `poll()` 饥饿排障实录：[docs/SOCKETCAN_POLL_STARVATION_FIX.md](docs/SOCKETCAN_POLL_STARVATION_FIX.md)

---

## 🎬 户外实机试飞演示

### 1. 户外多障碍自主避障飞行实录

https://github.com/user-attachments/assets/09e2677c-1c85-4891-9804-2e714cc2b3ab

### 2. 自主起降与悬停稳定性测试

https://github.com/user-attachments/assets/66cfa711-02f0-45d7-883b-4b57bad1312d

---

## 系统异构架构与 5 层通信选型

系统充分利用 MDC610 内部 **SoC（高算力感知与规划）+ MCU（硬实时飞控与安全兜底）** 异构双芯片架构，针对不同链路的带宽、实时性与硬件边界选型 5 种通信机制：

```mermaid
flowchart TB
    subgraph SENSORS["机载传感器与地面端"]
        CAM["单目相机 1080p@30fps\nUYVY 图像流"]
        LIDAR["RS-LiDAR-M1 固态雷达\n千兆以太网 UDP 组播 + gPTP"]
        CAN_BUS["双路物理 CAN (500kbps)\ncan0: 组合惯导 / can2: 激光高度计"]
        GCS["地面站 PC\n无线数传电台链路"]
    end

    subgraph SOC["MDC610 SoC 端 (Embedded Linux / ARM64 / AUTOSAR AP)"]
        CAM_PROC["CameraDetectionExecutable\nDVPP 硬件预处理 + 昇腾 NPU YOLOv5"]
        LIDAR_PROC["LidarDetectionExecutable\nPatchwork 地面分割 + 聚类跟踪 + ENU 变换"]
        PLAN_PROC["PlanningExecutable\nEgoPlanner (2Hz 规划 + 100Hz 控制 + 50Hz 发布)"]
        SRV_PROC["SomeipServerGateway\n地面站 + 规划双源异步聚合下发"]
        CLI_PROC["SomeipClientGateway\n高频 300MB 轮转黑匣子 + 10Hz 遥测转发"]
    end

    subgraph MCU["MDC610 MCU 端 (TriCore TC39x / AUTOSAR CP)"]
        FCS["多核硬实时飞控\nGP4 CAN采集 / GP2 串级PID / GP3 DroneCAN 6路电调"]
    end

    CAM -- "1. DDS + MBUF 共享内存零拷贝" --> CAM_PROC
    LIDAR -- "UDP Socket (:2368/:7788)" --> LIDAR_PROC
    CAN_BUS -- "4. Linux SocketCAN\n(CAN_RAW_FILTER + 多进程扇出)" --> LIDAR_PROC
    CAN_BUS -- "4. Linux SocketCAN" --> PLAN_PROC

    CAM_PROC -- "2. DDS (Object2dArray)" --> PLAN_PROC
    LIDAR_PROC -- "2. DDS (Object3dArray)" --> PLAN_PROC
    PLAN_PROC -- "2. DDS (50Hz 速度指令)" --> SRV_PROC

    GCS -- "5. UDP NCLink 二进制协议" --> PLAN_PROC
    PLAN_PROC -- "5. UDP NCLink (5Hz 轨迹遥测)" --> GCS
    GCS -- "5. UDP NCLink (PID/任务指令)" --> SRV_PROC
    CLI_PROC -- "5. UDP NCLink (10Hz 飞控遥测)" --> GCS

    SRV_PROC -- "3. SOME/IP over UDP (:35002)" --> FCS
    FCS -- "3. SOME/IP over UDP (:51797, <=1396B)" --> CLI_PROC
```

### 为什么需要这 5 种通信机制？

| 通信层级 | 机制与关键参数 | 工程选型原因 |
| :--- | :--- | :--- |
| **1. 相机图像接入** | **DDS + MBUF 共享内存零拷贝** | `1080p@30fps` YUV422 单帧 `4.14 MB`（`~124 MB/s`），通过 MBUF 句柄传递实现零拷贝，规避用户态/内核态拷贝开销 |
| **2. SoC 算法间通信** | **DDS Pub/Sub**（`Domain 30` 隔离） | 障碍物与 50Hz 速度指令属结构化小数据，松耦合支持各算法进程独立启停与回调批量排空 |
| **3. SoC ↔ MCU 跨核** | **SOME/IP over UDP**（`is_reliable: false`, `≤1396 B`） | 飞控只关心最新控制律，禁用 TCP 避免丢包重传引发**队头阻塞（HoL Blocking）**；严控单包 `≤1396 B` 避免以太网 MTU 1500 IP 分片 |
| **4. 惯导 & 高度计** | **Linux SocketCAN**（`PF_CAN`, 500kbps） | 支持内核态 `CAN_RAW_FILTER` 过滤无关帧，且网络栈原生多进程扇出，雷达与规划节点可同时订阅 `can0`/`can2` 互不抢占 |
| **5. 机地无线数传** | **UDP + NCLink 二进制帧**（`#pragma pack(1)` + XOR 校验） | 无线电台带宽窄易断包，采用 `0xFF 0xFC` 帧头 + 大端长度 + XOR 校验 + `0xA1 0xA2` 帧尾的逐字节状态机解析，极省带宽且断包秒级重同步 |

---

## 六大嵌入式 Linux 核心工程亮点与排障复盘

1. **双路 SocketCAN `poll()` 饥饿（Socket Starvation）定位与根治**
   - **现象**：高频 `can0`（100~200Hz 组合惯导）与低频 `can2`（激光高度计 `0x003`）共用监听函数，雷达节点持续报高度计超时（`can2` 接收为 0 帧）。
   - **根因**：原 `poll(fds, 2, 0)` 循环在 `fds[0]` 读取 1 帧后即提前 `return true`，高频 `can0` 内核 `sk_buff` 常驻非空导致 `fds[1]` 永久饿死且 `can0` 自身积压旧帧。
   - **解决**：完整遍历所有 `POLLIN` 描述符，在 `O_NONBLOCK` 模式下循环 `read()` 排空直至 `EAGAIN`（带单次 64 帧上限防主线程卡死），双路恢复同步且接收线程 CPU 占用 `<5%`。
2. **相机 MBUF 共享内存池防断流与昇腾 DVPP/NPU 部署**
   - 针对深度为 5 的环形 MBUF 缓冲池，在 `UYVY → YUV422SP` 重排后**第一时间释放原 MBUF 句柄**并按工作线程预分配地址对齐的常驻 DVPP 内存；解决私有 `imageType (1004)` 识别与 ONNX→OM 二次 Sigmoid 置信度饱和问题，实测 5 类目标 **mAP@0.5 = 0.927**、端侧单帧 **48 ms（20.8 FPS）**。
3. **高实时并发模型：有界丢旧队列、`steady_clock` 与阻塞线程优雅退出**
   - 激光雷达 10Hz 点云处理平均 `60.9 ms`（峰值 `97 ms`），采用**有界丢旧队列（Drop-Oldest）**杜绝历史帧积压引发避障延迟；100Hz 调度采用 `std::chrono::steady_clock::sleep_until` 消除累计漂移与 NTP 跳变；在 `server_nclink_transceiver.cpp` 中通过 `SO_RCVTIMEO` + **`shutdown(fd, SHUT_RDWR)`** 安全唤醒阻塞的 `recvfrom()`（避免跨线程 `close(fd)` 的 FD 复用竞态），30s 心跳线程用带谓词 `condition_variable::wait_for` 实现毫秒级退出。
4. **跨核网关双源异步聚合与 300MB 轮转黑匣子解耦**
   - 上行 `ServerGateway` 使用 `while (batch < 100)` 排空 DDS 回调队列，通过双互斥锁聚合偶发地面站配置与 50Hz 规划速度；下行 `ClientGateway` 将高频全量遥测附加 8 字节毫秒时间戳以二进制流高速落盘（**满 300 MB 自动轮转切分**），独立后台线程以 10Hz 降频拆帧发往无线数传。
5. **实机炸机根因治理：16 位无符号航向溢出、坐标系对齐与总线静默**
   - 定位 `0x306` 航向报文按有符号 `int16_t` 解析导致 `>327.67°` 溢出反转，改用无符号提取 + 统一 NED/FRD → ENU/FLU 变换 + `GeographicLib` 局部切平面投影；在飞控侧加相位解缠绕 + 30° 跳变拦截/50 帧防锁死状态机；遥控器切 `MANUAL_CTRL` 时规划节点主动**总线静默**保障人工救机最高优先级。
6. **Clang `aarch64` 交叉编译与 `setsid` + `trap EXIT` 事务型守护脚本**
   - `build_cross_aarch64.sh` 自动检测 `CMakeCache.txt` 路径漂移并触发重配；`start_mdc_services.sh` 幂等配置 `eth0.12` 802.1Q VLAN，使用 `setsid` 将 4 个核心服务隔离至独立进程组，并通过 `trap cleanup_partial_start EXIT` 在任意服务启动失败时向整个进程组发送 `SIGTERM/SIGKILL` 原子回滚，杜绝孤儿进程占端口。

---

## 目录结构（精选纯自研核心源码）

```text
uav-mdc610-autonomy/
├── modules/
│   ├── nclink_gateway/                 # 自定义二进制 NCLink UDP 协议 + 跨核接口定义 + SOME/IP/DDS配置
│   │   ├── include/
│   │   │   ├── nclink_protocol.h       # 1字节对齐 NCLink 帧定义与 XOR 校验协议
│   │   │   ├── server_nclink_transceiver.h
│   │   │   ├── udp_communicator.h      # 非阻塞异步 UDP 收发器
│   │   │   ├── combined_data_def.h     # SoC -> MCU 聚合结构体 (gsData + planData)
│   │   │   ├── interface.h / expanded_interface.h
│   │   ├── src/
│   │   │   └── server_nclink_transceiver.cpp  # 逐字节状态机解析 + shutdown() 优雅退出
│   │   └── config/
│   │       ├── vsomeip.json            # 无连接 UDP SOME/IP (is_reliable: false)
│   │       ├── network_binding.json
│   │       └── dds.json                # Domain 30 片内 DDS 域隔离配置
│   ├── lidar_perception/               # 固态激光雷达驱动、地面分割、聚类跟踪与坐标变换
│   │   ├── include/                    # lidar_driver / nav_state / extrinsic / coordinate_transformer / foxglove
│   │   └── src/
│   │       ├── lidar_driver.cpp        # Pimpl 封装 RS-LiDAR-M1 UDP + gPTP 时钟同步
│   │       ├── planning_coordinate_transformer.cpp  # LiDAR -> Body -> Local ENU 坐标变换链
│   │       ├── geographic_lib_transformer.cpp       # WGS84 经纬度 -> 局部切平面 ENU 投影
│   │       ├── foxglove_obstacle_exporter.cpp       # 3D 聚类 UDP JSON 调试导出
│   │       └── algorithm/              # Patchwork 地面分割 + 欧氏聚类 + 3D外接框 + 卡尔曼跟踪
│   └── planning_adapter/               # EgoPlanner 9.2 工程适配与多频状态机
│       ├── include/                    # ego_planner_manager / planning_executor / real_io_adapter_impl
│       └── src/                        # 2Hz重规划 + 100Hz跟踪控制 + 50Hz发布与 MANUAL_CTRL 总线静默
├── scripts/
│   ├── build_cross_aarch64.sh          # Clang aarch64 + sysroot 交叉编译与缓存自校验脚本
│   ├── rebuild_third_party.sh          # 第三方依赖交叉编译脚本
│   ├── start_mdc_services.sh           # 802.1Q VLAN 配置 + setsid 进程组隔离 + trap 原子回滚启动
│   └── stop_mdc_services.sh            # 按依赖逆序向进程组发信号优雅停机
├── tools/
│   └── visualize_detections.py         # 离线视觉检测结果可视化工具
└── docs/
    ├── ARCHITECTURE_AND_PROTOCOLS.md   # 全链路系统架构（SoC + MCU + HIL）与五层通信协议参考
    └── SOCKETCAN_POLL_STARVATION_FIX.md # 双路 CAN poll() 饥饿问题定位与修复记录
```

---

## 构建与板端运行说明

由于完整可执行文件依赖华为 MDC610 商业交叉编译工具链（`Clang aarch64` + `sysroot` + `ara::com` / `HAF` SDK），本仓库用于核心代码与系统设计展示；在已部署 MDC 工具链的 Ubuntu 宿主机与 MDC610 板端，构建与运维流程如下：

```bash
# 1. 宿主机交叉编译（支持指定单目标与 --reconfigure）
export MDC_SCFI_ROOT=/path/to/mdc_scfi
./scripts/build_cross_aarch64.sh lidar_det_base planning_base_copy

# 2. MDC610 板端事务型拉起服务（自动配置 eth0.12 VLAN 并开启异常原子回滚）
./scripts/start_mdc_services.sh /opt/usr/uav_ws/uav_deploy

# 3. 优雅停止所有服务进程组
./scripts/stop_mdc_services.sh /opt/usr/uav_ws/uav_deploy
```
