# 双CAN接口饥饿问题修复记录

## 问题描述

### 现象
雷达模块 (`lidar_det_base`) 在初始化阶段超时失败：
```
[ERROR] Timeout waiting for UKF data
[ERROR] NodeManager initialization failed
```

### 日志分析
对比同一台MDC上先后运行的两个模块：

| 项目 | 雷达模块 (失败) | 规划模块 (成功) |
|------|----------------|----------------|
| 运行时间 | 10秒 | <0.01秒 |
| 总接收帧数 | 104 | 10 |
| 处理速度 | ~10 Hz | 接近瞬时 |
| **0x003(Altitude)** | **0** | **2** |
| 结果 | Timeout超时 | 正常运行 |

### 根本原因：Socket饥饿 (Socket Starvation)

虽然两个模块使用相同的解析代码，但处理速度差异触发了隐蔽逻辑漏洞：

1. **数据流速差异**：
   - can0（惯导）：~100 Hz 高频数据
   - can2（高度计）：低频数据

2. **处理速度差异**：
   - 雷达模块：主循环被点云处理占用，仅能以~10Hz调用 `ReceiveAndParse()`
   - 规划模块：简单数据搬运，处理速度远超数据流速

3. **代码逻辑缺陷**（修复前）：
```cpp
for (int i = 0; i < nfds; i++) {
    if (fds[i].revents & POLLIN) {
        read(fds[i].fd, &frame, sizeof(struct can_frame));
        ParseCanFrame(frame);
        return true;  // ❌ 读取一帧后立即返回
    }
}
```

4. **饥饿发生过程**：
   - 雷达模块处理慢 → can0缓冲区始终有数据
   - `poll()` 总是报告can0就绪
   - 循环总是命中 `i=0`，读取一帧can0后立即返回
   - 永远无法执行到 `i=1`，can2被"饿死"

---

## 解决方案

### 修改文件
- `components/lidar_det_base/src/common/integrated_inertial_parser.cpp`
- 函数：`ReceiveAndParse()` (第208-276行)

### 核心改动

```cpp
bool IntegratedInertialParser::ReceiveAndParse()
{
    // ... poll部分保持不变 ...

    bool received_any = false;  // ✅ 使用标志位代替立即返回

    // 遍历所有就绪的socket
    for (int i = 0; i < nfds; i++) {
        if (fds[i].revents & POLLIN) {
            // ✅ 批量读取：对每个socket读取所有可用数据
            int max_frames = 20;  // 单次最多读取20帧，避免卡死
            while (max_frames-- > 0) {
                ssize_t nbytes = read(fds[i].fd, &frame, sizeof(struct can_frame));
                if (nbytes < 0) {
                    if (errno == EAGAIN || errno == EWOULDBLOCK) {
                        break;  // 缓冲区已空，正常退出
                    }
                    // 错误处理...
                    break;
                }

                ParseCanFrame(frame);
                received_any = true;  // ✅ 继续处理，不立即返回
            }
        }
    }

    return received_any;
}
```

### 关键改进

| 改进点 | 修复前 | 修复后 |
|--------|--------|--------|
| 返回时机 | 读取一帧后立即返回 | 使用标志位，遍历所有socket |
| 读取策略 | 单次读取1帧 | 批量读取最多20帧 |
| can2处理 | 永远没有机会 | 每次调用都能处理 |
| 缓冲区积压 | 可能积压 | 清空缓冲区直到EAGAIN |

---

## 修复效果验证

### 修复前日志
```
[CAN Receive Count] Total: 100
  0x313(VelBody): 1
  0x311(VelNED): 23
  0x003(Altitude): 0    ❌
  0x308(Position): 4
  ...
[ERROR] Timeout waiting for UKF data
```

### 修复后日志
```
CAN 0x003 (Lidar Altimeter): altitude_cm=40, Relative Height=0.4 m
CAN 0x003 (Lidar Altimeter): altitude_cm=40, Relative Height=0.4 m
CAN 0x003 (Lidar Altimeter): altitude_cm=40, Relative Height=0.4 m
... (连续10条) ✅

[INFO] [NodeManager] Got UKF data at attempt 1
[INFO] [NodeManager] Sent 1 obstacles to planner
```

### 对比结果

| 指标 | 修复前 | 修复后 |
|------|--------|--------|
| 0x003接收 | 0帧 | >170帧 |
| UKF初始化 | 超时失败 | 成功 |
| 障碍物检测 | 未启动 | 正常检测 |
| 模块状态 | 初始化失败 | 正常运行 |

---

## 技术总结

### 为什么规划模块不需要修复？

规划模块处理速度极快（简单数据打印），能迅速清空can0缓冲区。当can0暂时无新数据时，`poll()` 才会报告can2就绪，因此不会触发饥饿问题。

### 为什么 `max_frames=20`？

1. **避免无限循环**：防止某个接口持续有数据时卡死主线程
2. **平衡性能**：20帧约200ms@100Hz，足够清空缓冲区又不影响实时性
3. **EAGAIN机制**：缓冲区真正为空时，`read()` 返回 `EAGAIN`，提前退出

### 适用场景

此修复方案适用于所有**低速处理 + 高速数据流 + 多接口**的场景：
- 多Socket监听
- 处理速度低于数据到达速度
- 需要保证所有接口都能被及时处理

---

## 附录：完整修改代码

```cpp
// 接收并解析CAN数据（修复Socket饥饿问题）
// 修改说明：在一次调用中遍历所有就绪的socket，并对每个socket批量读取数据
// 解决问题：当处理速度低于数据到达速度时，防止can2被can0"饿死"
bool IntegratedInertialParser::ReceiveAndParse()
{
    if ((can_socket_ == -1 && can_socket_alt_ == -1) || !is_initialized_) {
        return false;
    }

    struct can_frame frame;
    memset(&frame, 0, sizeof(frame));

    // 使用poll同时监听两个CAN socket
    struct pollfd fds[2];
    int nfds = 0;

    if (can_socket_ != -1) {
        fds[nfds].fd = can_socket_;
        fds[nfds].events = POLLIN;
        fds[nfds].revents = 0;
        nfds++;
    }

    if (can_socket_alt_ != -1) {
        fds[nfds].fd = can_socket_alt_;
        fds[nfds].events = POLLIN;
        fds[nfds].revents = 0;
        nfds++;
    }

    int ret = poll(fds, nfds, 0);
    if (ret < 0) {
        if (errno != EINTR) {
            LOG_SPACE::GetLoggerIns("INS")->LogError() << "CAN poll error: " << strerror(errno);
        }
        return false;
    }

    if (ret == 0) {
        return false;
    }

    bool received_any = false;

    // 遍历所有就绪的socket（不再读取一帧就立即返回）
    for (int i = 0; i < nfds; i++) {
        if (fds[i].revents & POLLIN) {
            // 对每个socket，批量读取所有可用数据（防止积压）
            // 使用while循环读取直到缓冲区为空（EAGAIN）或达到最大帧数
            int max_frames = 20;  // 单次最多读取20帧，避免单个接口卡死主线程
            while (max_frames-- > 0) {
                ssize_t nbytes = read(fds[i].fd, &frame, sizeof(struct can_frame));
                if (nbytes < 0) {
                    if (errno == EAGAIN || errno == EWOULDBLOCK) {
                        // 缓冲区已空，正常退出while循环
                        break;
                    }
                    LOG_SPACE::GetLoggerIns("INS")->LogError() << "CAN read error on fd " << fds[i].fd << ": " << strerror(errno);
                    break;
                }

                if (nbytes < (ssize_t)sizeof(struct can_frame)) {
                    LOG_SPACE::GetLoggerIns("INS")->LogWarn() << "Incomplete CAN frame received (" << nbytes << " bytes)";
                    continue;
                }

                ParseCanFrame(frame);
                received_any = true;
            }
        }
    }

    return received_any;
}
```

---

## 日期与版本

- **修复日期**：2025-01-27
- **影响版本**：uav_0113 雷达模块
- **修改文件**：`components/lidar_det_base/src/common/integrated_inertial_parser.cpp`
- **测试状态**：✅ 已验证通过
