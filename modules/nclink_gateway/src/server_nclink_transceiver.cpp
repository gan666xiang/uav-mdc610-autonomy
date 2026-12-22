#include <iostream>
#include <chrono>
#include <ctime>
#include <functional>
#include "server_nclink_transceiver.h"

NCLinkTransceiver::NCLinkTransceiver()
    : udpSocket_(-1), running_(false), useTransparent_(false) {
    // 初始化解析器状态
    memset(&parserState_, 0, sizeof(parserState_));
    memset(&transparentAddr_, 0, sizeof(transparentAddr_));
}

NCLinkTransceiver::~NCLinkTransceiver() {
    stop();
}

bool NCLinkTransceiver::initUDP(const std::string& localIP, uint16_t localPort,
                                const std::string& remoteIP, uint16_t remotePort) {
    // 创建UDP socket
    udpSocket_ = socket(AF_INET, SOCK_DGRAM, 0);
    if (udpSocket_ < 0) {
        std::cerr << "Failed to create UDP socket" << std::endl;
        return false;
    }

    // 设置socket选项
    int opt = 1;
    setsockopt(udpSocket_, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    // 让 recvfrom 周期性返回，避免 Stop() 时线程被永久阻塞。
    struct timeval timeout;
    timeout.tv_sec = 0;
    timeout.tv_usec = 500000;  // 500ms
    setsockopt(udpSocket_, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));

    // 绑定本地地址
    struct sockaddr_in localAddr;
    memset(&localAddr, 0, sizeof(localAddr));
    localAddr.sin_family = AF_INET;
    localAddr.sin_port = htons(localPort);
    localAddr.sin_addr.s_addr = inet_addr(localIP.c_str());

    if (bind(udpSocket_, (struct sockaddr*)&localAddr, sizeof(localAddr)) < 0) {
        std::cerr << "Failed to bind UDP socket" << std::endl;
        close(udpSocket_);
        return false;
    }

    // 设置远程地址
    memset(&remoteAddr_, 0, sizeof(remoteAddr_));
    remoteAddr_.sin_family = AF_INET;
    remoteAddr_.sin_port = htons(remotePort);
    remoteAddr_.sin_addr.s_addr = inet_addr(remoteIP.c_str());

    localIP_ = localIP;
    localPort_ = localPort;
    remoteIP_ = remoteIP;
    remotePort_ = remotePort;

    std::cout << "UDP initialized: " << localIP << ":" << localPort
              << " -> " << remoteIP << ":" << remotePort << std::endl;
    return true;
}

void NCLinkTransceiver::setTransparentModule(const std::string& ip, uint16_t port) {
    useTransparent_ = true;
    memset(&transparentAddr_, 0, sizeof(transparentAddr_));
    transparentAddr_.sin_family = AF_INET;
    transparentAddr_.sin_port = htons(port);
    transparentAddr_.sin_addr.s_addr = inet_addr(ip.c_str());

    std::cout << "Transparent module configured: " << ip << ":" << port << std::endl;
}

void NCLinkTransceiver::start() {
    if (running_) return;

    running_ = true;

    // 启动UDP接收线程
    if (udpSocket_ >= 0) {
        udpThread_ = std::thread(&NCLinkTransceiver::udpReceiveThread, this);
    }

    std::cout << "NCLink transceiver started (UDP only)" << std::endl;
}

void NCLinkTransceiver::stop() {
    if (!running_) return;

    running_ = false;

    // 先打断阻塞中的 recvfrom，再等待线程退出。
    if (udpSocket_ >= 0) {
        shutdown(udpSocket_, SHUT_RDWR);
    }

    // 等待线程结束
    if (udpThread_.joinable()) {
        udpThread_.join();
    }

    // 关闭socket
    if (udpSocket_ >= 0) {
        close(udpSocket_);
        udpSocket_ = -1;
    }

    std::cout << "NCLink transceiver stopped" << std::endl;
}

void NCLinkTransceiver::udpReceiveThread() {
    uint8_t buffer[1024];
    struct sockaddr_in clientAddr;
    socklen_t clientAddrLen = sizeof(clientAddr);

    while (running_) {
        ssize_t recvLen = recvfrom(udpSocket_, buffer, sizeof(buffer), 0,
                                  (struct sockaddr*)&clientAddr, &clientAddrLen);

        if (recvLen > 0) {
            // 添加详细的接收数据信息
            std::cout << "=== Received Data ===" << std::endl;
            std::cout << "Received " << recvLen << " bytes from "
                      << inet_ntoa(clientAddr.sin_addr) << ":" << ntohs(clientAddr.sin_port) << std::endl;

            // 打印接收到的数据内容（十六进制格式）
            std::cout << "Raw data: ";
            for (int i = 0; i < recvLen && i < 64; i++) { // 限制打印前64字节以避免输出过长
                printf("%02X ", buffer[i]);
            }
            if (recvLen > 64) std::cout << "... (truncated)";
            std::cout << std::endl;

            // 解析NCLink协议
            for (int i = 0; i < recvLen; i++) {
                parseNCLinkData(buffer[i]);
            }
            continue;
        }

        if (recvLen < 0) {
            if (!running_) {
                break;
            }
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                continue;
            }
            if (errno == EINTR) {
                continue;
            }

            std::cerr << "UDP recvfrom failed: " << strerror(errno) << std::endl;
            continue;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}

void NCLinkTransceiver::parseNCLinkData(uint8_t data) {
    static uint8_t RxBuffer[BufferSizeMax];
    static uint16_t _data_len = 0, _data_cnt = 0;
    static uint8_t _data_len_high = 0;
    static uint8_t state = 0;

    // 添加调试信息
    static int byte_count = 0;
    byte_count++;

    switch (state) {
        case 0: // 等待帧头第一个字节
            if (data == NCLink_Head0) {
                state = 1;
                RxBuffer[0] = data;
                std::cout << "Found NCLink_Head0 (0xFF)" << std::endl;
            }
            break;

        case 1: // 等待帧头第二个字节
            if (data == NCLink_Head1) {
                state = 2;
                RxBuffer[1] = data;
                std::cout << "Found NCLink_Head1 (0xFC)" << std::endl;
            } else {
                state = 0; // 重置状态
                std::cout << "Expected NCLink_Head1, got 0x" << std::hex << (int)data << std::dec << std::endl;
            }
            break;

        case 2: // 等待命令字节
            if (data < 0xF1) {
                state = 3;
                RxBuffer[2] = data;
                std::cout << "Found command byte: 0x" << std::hex << (int)data << std::dec << std::endl;
            } else {
                state = 0; // 重置状态
                std::cout << "Invalid command byte: 0x" << std::hex << (int)data << std::dec << std::endl;
            }
            break;

        case 3: // 等待数据长度第一个字节(高字节)
            state = 4;
            RxBuffer[3] = data;
            _data_len_high = data;
            break;

        case 4: // 等待数据长度第二个字节(低字节)
            state = 5;
            RxBuffer[4] = data;
            _data_len = (_data_len_high << 8) | data;
            _data_cnt = 0;
            std::cout << "Found data length: " << (int)_data_len << " bytes" << std::endl;
            break;

        case 5: // 接收数据字节
            RxBuffer[5 + _data_cnt++] = data;
            if (_data_cnt == _data_len) {
                state = 6;
                std::cout << "Finished receiving data bytes" << std::endl;
            }
            break;

        case 6: // 接收校验和字节
            state = 7;
            RxBuffer[5 + _data_len] = data;
            std::cout << "Found checksum: 0x" << std::hex << (int)data << std::dec << std::endl;
            break;

        case 7: // 等待帧尾第一个字节
            if (data == NCLink_End0) {
                state = 8;
                RxBuffer[5 + _data_len + 1] = data;
                std::cout << "Found NCLink_End0 (0xA1)" << std::endl;
            } else {
                state = 0; // 重置状态
                std::cout << "Expected NCLink_End0, got 0x" << std::hex << (int)data << std::dec << std::endl;
            }
            break;

        case 8: // 等待帧尾第二个字节
            if (data == NCLink_End1) {
                RxBuffer[5 + _data_len + 2] = data;
                std::cout << "Found NCLink_End1 (0xA2)" << std::endl;
                // 处理完整帧 (4(头)+2(len)+len+1(校验)+2(尾))
                processNCLinkFrame(RxBuffer, _data_len + 8);
                std::cout << "Processed complete frame" << std::endl;
            } else {
                std::cout << "Expected NCLink_End1, got 0x" << std::hex << (int)data << std::dec << std::endl;
            }
            state = 0; // 无论是否匹配，都重置状态
            break;
    }
}

void NCLinkTransceiver::processNCLinkFrame(uint8_t* data, nclink_len_t len) {
    std::cout << "=== Entering processNCLinkFrame ===" << std::endl;
    std::cout << "Frame length: " << (int)len << std::endl;

    // 提取2字节长度字段
    uint16_t data_len = (data[3] << 8) | data[4];

    // 校验和检查
    uint8_t sum = 0;
    // 校验和计算应该包括头、命令、2字节长度、数据（不包括校验和、帧尾）
    for (uint16_t i = 0; i < (2 + 1 + 2 + data_len); i++) {
        sum ^= data[i];
    }
    std::cout << "Calculated checksum: 0x" << std::hex << (int)sum
              << ", Expected checksum: 0x" << (int)data[5 + data_len] << std::dec << std::endl;

    if (sum != data[5 + data_len]) {
        std::cout << "Checksum error" << std::endl;
        return;
    }

    // 帧头帧尾检查
    if (data[0] != NCLink_Head0 || data[1] != NCLink_Head1) {
        std::cout << "Frame header error" << std::endl;
        return;
    }
    if (data[len - 2] != NCLink_End0 || data[len - 1] != NCLink_End1) {
        std::cout << "Frame tail error" << std::endl;
        return;
    }

    uint8_t cmd = data[2];

    std::cout << "=== Processed NCLink Frame ===" << std::endl;
    std::cout << "Received NCLink frame: CMD=0x" << std::hex << (int)cmd
              << ", LEN=" << std::dec << (int)data_len
              << ", Total Frame Size: " << (int)len << std::endl;

    // 打印帧的详细内容
    std::cout << "Frame content: ";
    for (int i = 0; i < len && i < 32; i++) { // 限制打印前32字节
        printf("%02X ", data[i]);
    }
    if (len > 32) std::cout << "... (truncated)";
    std::cout << std::endl;

    // 根据命令类型处理数据
    switch (cmd) {
        case CMD_CHECK_RESPONSE: {
            // 处理校验响应
            uint8_t responseCmd = data[5];
            uint8_t status = data[6];
            std::cout << "Check response: CMD=0x" << std::hex << (int)responseCmd
                      << ", STATUS=0x" << (int)status << std::dec << std::endl;
            break;
        }

        case NCLINK_SEND_EXTU_FCS: {
            // 处理ExtU_FCS数据
            std::cout << "Received ExtU_FCS data packet" << std::endl;
            // 显示实际接收到的数据长度
            std::cout << "Received data length: " << (int)data_len << " bytes" << std::endl;
            std::cout << "Expected ExtU_FCS_T size: " << sizeof(ExtU_FCS_T) << " bytes" << std::endl;

            // 解析ExtU_FCS数据 (数据从偏移5开始：2字节头+1字节命令+2字节长度)
            ExtU_FCS_T decodedData;
            if (parseExtU_FCSData(&data[5], data_len, &decodedData)) {
                std::cout << "Successfully parsed ExtU_FCS data" << std::endl;

                // 显示解码后的数据
                std::cout << "=== Decoded ExtU_FCS Data ===" << std::endl;
                std::cout << "PID Parameters:" << std::endl;
                std::cout << "  F_KaPHI: " << decodedData.F_KaPHI << std::endl;
                std::cout << "  F_KaP: " << decodedData.F_KaP << std::endl;
                std::cout << "  F_KaY: " << decodedData.F_KaY << std::endl;
                std::cout << "  F_IaY: " << decodedData.F_IaY << std::endl;
                std::cout << "  F_KaVy: " << decodedData.F_KaVy << std::endl;
                std::cout << "  F_IaVy: " << decodedData.F_IaVy << std::endl;
                std::cout << "  F_KaAy: " << decodedData.F_KaAy << std::endl;
                std::cout << "  F_KeTHETA: " << decodedData.F_KeTHETA << std::endl;
                std::cout << "  F_KeQ: " << decodedData.F_KeQ << std::endl;
                std::cout << "  F_KeX: " << decodedData.F_KeX << std::endl;
                std::cout << "  F_IeX: " << decodedData.F_IeX << std::endl;
                std::cout << "  F_KeVx: " << decodedData.F_KeVx << std::endl;
                std::cout << "  F_IeVx: " << decodedData.F_IeVx << std::endl;
                std::cout << "  F_KeAx: " << decodedData.F_KeAx << std::endl;
                std::cout << "  F_KrR: " << decodedData.F_KrR << std::endl;
                std::cout << "  F_IrR: " << decodedData.F_IrR << std::endl;
                std::cout << "  F_KrPSI: " << decodedData.F_KrPSI << std::endl;
                std::cout << "  F_KcH: " << decodedData.F_KcH << std::endl;
                std::cout << "  F_IcH: " << decodedData.F_IcH << std::endl;
                std::cout << "  F_KcHdot: " << decodedData.F_KcHdot << std::endl;
                std::cout << "  F_IcHdot: " << decodedData.F_IcHdot << std::endl;
                std::cout << "  F_KcAz: " << decodedData.F_KcAz << std::endl;

                std::cout << "Command Information:" << std::endl;
                std::cout << "  CmdIdx: " << decodedData.CmdIdx << std::endl;
                std::cout << "  CmdMission: " << decodedData.CmdMission << std::endl;
                std::cout << "  CmdMissionVal: " << decodedData.CmdMissionVal << std::endl;

                // 如果设置了回调函数，则调用它
                std::cout << "Checking if callback function is set..." << std::endl;
                if (extU_FCSCallback_) {
                    std::cout << "Calling ExtU_FCS callback function" << std::endl;
                    extU_FCSCallback_(&decodedData);
                    std::cout << "ExtU_FCS callback function called successfully" << std::endl;
                } else {
                    std::cout << "No callback function registered" << std::endl;
                }
            } else {
                std::cout << "Failed to parse ExtU_FCS data" << std::endl;
            }
            break;
        }

        default:
            std::cout << "Unhandled command: 0x" << std::hex << (int)cmd << std::dec << std::endl;
            break;
    }
}
void NCLinkTransceiver::sendNCLinkFrame(uint8_t cmd, uint8_t* data, nclink_len_t len) {
    std::lock_guard<std::mutex> lock(sendMutex_);

    uint8_t frame[BufferSizeMax];
    nclink_len_t frameLen = 0;

    // 帧头
    frame[frameLen++] = NCLink_Head0;
    frame[frameLen++] = NCLink_Head1;

    // 命令和2字节数据长度 (大端序)
    frame[frameLen++] = cmd;
    frame[frameLen++] = static_cast<uint8_t>((len >> 8) & 0xFF); // 高字节
    frame[frameLen++] = static_cast<uint8_t>(len & 0xFF);        // 低字节

    // 数据
    if (len > 0 && data != nullptr) {
        memcpy(&frame[frameLen], data, len);
        frameLen += len;
    }

    // 校验和
    uint8_t sum = 0;
    for (nclink_len_t i = 0; i < frameLen; i++) {
        sum ^= frame[i];
    }
    frame[frameLen++] = sum;

    // 帧尾
    frame[frameLen++] = NCLink_End0;
    frame[frameLen++] = NCLink_End1;

    // 打印发送的帧信息
    std::cout << "=== Sending Frame ===" << std::endl;
    std::cout << "Frame details - CMD: 0x" << std::hex << (int)cmd
              << ", Data Length: " << std::dec << (int)len
              << ", Frame Length: " << (int)frameLen << std::endl;

    // 打印发送的原始数据（十六进制）
    std::cout << "Frame data: ";
    for (int i = 0; i < frameLen && i < 64; i++) { // 限制打印前64字节
        printf("%02X ", frame[i]);
    }
    if (frameLen > 64) std::cout << "... (truncated)";
    std::cout << std::endl;


    /// 发送数据
    if (useTransparent_) {
        // 通过透传模块发送
        sendto(udpSocket_, frame, frameLen, 0,
               (struct sockaddr*)&transparentAddr_, sizeof(transparentAddr_));
        std::cout << "Sent frame through transparent module to "
                  << inet_ntoa(transparentAddr_.sin_addr) << ":" << ntohs(transparentAddr_.sin_port) << std::endl;
    } else {
        // 直接发送到目标
        sendto(udpSocket_, frame, frameLen, 0,
               (struct sockaddr*)&remoteAddr_, sizeof(remoteAddr_));
        std::cout << "Sent frame directly to "
                  << inet_ntoa(remoteAddr_.sin_addr) << ":" << ntohs(remoteAddr_.sin_port) << std::endl;
    }
}

// 实现设置回调函数的方法
void NCLinkTransceiver::setExtU_FCSCallback(const ExtU_FCSCallback& callback) {
    extU_FCSCallback_ = callback;
    std::cout << "ExtU_FCS callback function set successfully" << std::endl;
}

// 实现解析ExtU_FCS数据的函数
bool NCLinkTransceiver::parseExtU_FCSData(const uint8_t* rawData, nclink_len_t dataLen, ExtU_FCS_T* result) {
    // 检查数据长度是否足够
    if (dataLen < sizeof(ExtU_FCS_T)) {
        std::cout << "Insufficient data for ExtU_FCS structure. Expected at least "
                  << sizeof(ExtU_FCS_T) << " bytes, got "
                  << (int)dataLen << " bytes" << std::endl;
        return false;
    }

    int offset = 0;

    // 解析PID参数 (26个float参数，每个4字节)
    result->F_KaPHI = byte2Float(const_cast<uint8_t*>(&rawData[offset])); offset += 4;
    result->F_KaP = byte2Float(const_cast<uint8_t*>(&rawData[offset])); offset += 4;
    result->F_KaY = byte2Float(const_cast<uint8_t*>(&rawData[offset])); offset += 4;
    result->F_IaY = byte2Float(const_cast<uint8_t*>(&rawData[offset])); offset += 4;
    result->F_KaVy = byte2Float(const_cast<uint8_t*>(&rawData[offset])); offset += 4;
    result->F_IaVy = byte2Float(const_cast<uint8_t*>(&rawData[offset])); offset += 4;
    result->F_KaAy = byte2Float(const_cast<uint8_t*>(&rawData[offset])); offset += 4;
    result->F_KeTHETA = byte2Float(const_cast<uint8_t*>(&rawData[offset])); offset += 4;
    result->F_KeQ = byte2Float(const_cast<uint8_t*>(&rawData[offset])); offset += 4;
    result->F_KeX = byte2Float(const_cast<uint8_t*>(&rawData[offset])); offset += 4;
    result->F_IeX = byte2Float(const_cast<uint8_t*>(&rawData[offset])); offset += 4;
    result->F_KeVx = byte2Float(const_cast<uint8_t*>(&rawData[offset])); offset += 4;
    result->F_IeVx = byte2Float(const_cast<uint8_t*>(&rawData[offset])); offset += 4;
    result->F_KeAx = byte2Float(const_cast<uint8_t*>(&rawData[offset])); offset += 4;
    result->F_KrR = byte2Float(const_cast<uint8_t*>(&rawData[offset])); offset += 4;
    result->F_IrR = byte2Float(const_cast<uint8_t*>(&rawData[offset])); offset += 4;
    result->F_KrAy = byte2Float(const_cast<uint8_t*>(&rawData[offset])); offset += 4;
    result->F_KrPSI = byte2Float(const_cast<uint8_t*>(&rawData[offset])); offset += 4;
    result->F_KcH = byte2Float(const_cast<uint8_t*>(&rawData[offset])); offset += 4;
    result->F_IcH = byte2Float(const_cast<uint8_t*>(&rawData[offset])); offset += 4;
    result->F_KcHdot = byte2Float(const_cast<uint8_t*>(&rawData[offset])); offset += 4;
    result->F_IcHdot = byte2Float(const_cast<uint8_t*>(&rawData[offset])); offset += 4;
    result->F_KcAz = byte2Float(const_cast<uint8_t*>(&rawData[offset])); offset += 4;
    result->F_IgRPM = byte2Float(const_cast<uint8_t*>(&rawData[offset])); offset += 4;
    result->F_KgRPM = byte2Float(const_cast<uint8_t*>(&rawData[offset])); offset += 4;
    result->F_Scale_factor = byte2Float(const_cast<uint8_t*>(&rawData[offset])); offset += 4;

    // 【新增】解析附加参数 (4个float)
    result->XaccLMT = byte2Float(const_cast<uint8_t*>(&rawData[offset])); offset += 4;
    result->YaccLMT = byte2Float(const_cast<uint8_t*>(&rawData[offset])); offset += 4;
    result->Hground = byte2Float(const_cast<uint8_t*>(&rawData[offset])); offset += 4;
    result->AutoTakeoffHcmd = byte2Float(const_cast<uint8_t*>(&rawData[offset])); offset += 4;

    // 解析指令信息
    // CmdIdx (int32_t类型，4字节)
    int32_t cmdIdx;
    memcpy(&cmdIdx, &rawData[offset], sizeof(int32_t));
    result->CmdIdx = cmdIdx;
    offset += 4;

    // 详细调试信息：记录当前接收到的命令索引
    std::cout << "=== 接收到命令数据包 ===" << std::endl;
    std::cout << "当前接收的CmdIdx: " << cmdIdx << std::endl;

    // CmdMission (int32_t类型，4字节)
    int32_t CmdMission;
    memcpy(&CmdMission, &rawData[offset], sizeof(int32_t));
    result->CmdMission = CmdMission;

    // 详细调试信息：打印CmdMission原始字节和解析值
    std::cout << "CmdMission原始字节: [" << (int)rawData[offset] << ", " << (int)rawData[offset+1] << ", " << (int)rawData[offset+2] << ", " << (int)rawData[offset+3] << "]" << std::endl;
    std::cout << "解析得到的CmdMission值: " << CmdMission << std::endl;
    offset += 4;

    // CmdMissionVal (float类型，4字节)
    // 直接使用memcpy进行float类型解析，确保字节序处理正确
    float cmdMissionVal;
    memcpy(&cmdMissionVal, &rawData[offset], sizeof(float));
    result->CmdMissionVal = cmdMissionVal;

    // 详细调试信息：打印CmdMissionVal原始字节和解析值
    std::cout << "CmdMissionVal原始字节: [" << (int)rawData[offset] << ", " << (int)rawData[offset+1] << ", " << (int)rawData[offset+2] << ", " << (int)rawData[offset+3] << "]" << std::endl;
    std::cout << "解析得到的CmdMissionVal值: " << cmdMissionVal << std::endl;
    offset += 4;

    // 记录时间戳，帮助分析数据包发送频率
    auto now = std::chrono::system_clock::now();
    auto now_c = std::chrono::system_clock::to_time_t(now);
    std::cout << "接收时间: " << std::ctime(&now_c) << std::endl;

    return true;
}


// 发送ExtU_FCS数据
void NCLinkTransceiver::sendExtU_FCS(const ExtU_FCS_T* data) {
    std::cout << "==================================================" << std::endl;
    std::cout << "=== Preparing to Send ExtU_FCS Data ===" << std::endl;
    std::cout << "Command Index: " << data->CmdIdx << std::endl;
    std::cout << "Command Mission: " << data->CmdMission << std::endl;
    std::cout << "Command Mission Value: " << data->CmdMissionVal << std::endl;

    // 显示原始PID参数值
    std::cout << "Original PID Parameters:" << std::endl;
    std::cout << "  F_KaPHI: " << data->F_KaPHI << std::endl;
    std::cout << "  F_KaP: " << data->F_KaP << std::endl;
    std::cout << "  F_KaY: " << data->F_KaY << std::endl;
    std::cout << "  F_IaY: " << data->F_IaY << std::endl;
    std::cout << "  F_KaVy: " << data->F_KaVy << std::endl;
    std::cout << "  F_IaVy: " << data->F_IaVy << std::endl;
    std::cout << "  F_KaAy: " << data->F_KaAy << std::endl;
    std::cout << "  F_KeTHETA: " << data->F_KeTHETA << std::endl;
    std::cout << "  F_KeQ: " << data->F_KeQ << std::endl;
    std::cout << "  F_KeX: " << data->F_KeX << std::endl;
    std::cout << "  F_IeX: " << data->F_IeX << std::endl;
    std::cout << "  F_KeVx: " << data->F_KeVx << std::endl;
    std::cout << "  F_IeVx: " << data->F_IeVx << std::endl;
    std::cout << "  F_KeAx: " << data->F_KeAx << std::endl;
    std::cout << "  F_KrR: " << data->F_KrR << std::endl;
    std::cout << "  F_IrR: " << data->F_IrR << std::endl;
    std::cout << "  F_KrAy: " << data->F_KrAy << std::endl;
    std::cout << "  F_KrPSI: " << data->F_KrPSI << std::endl;
    std::cout << "  F_KcH: " << data->F_KcH << std::endl;
    std::cout << "  F_IcH: " << data->F_IcH << std::endl;
    std::cout << "  F_KcHdot: " << data->F_KcHdot << std::endl;
    std::cout << "  F_IcHdot: " << data->F_IcHdot << std::endl;
    std::cout << "  F_KcAz: " << data->F_KcAz << std::endl;
    std::cout << "  F_IgRPM: " << data->F_IgRPM << std::endl;
    std::cout << "  F_KgRPM: " << data->F_KgRPM << std::endl;
    std::cout << "  F_Scale_factor: " << data->F_Scale_factor << std::endl;

    uint8_t buffer[sizeof(ExtU_FCS_T)]; // 根据实际结构体大小调整
    int index = 0;

    // 打包PID参数
    float2Byte(data->F_KaPHI, &buffer[index]); index += 4;
    float2Byte(data->F_KaP, &buffer[index]); index += 4;
    float2Byte(data->F_KaY, &buffer[index]); index += 4;
    float2Byte(data->F_IaY, &buffer[index]); index += 4;
    float2Byte(data->F_KaVy, &buffer[index]); index += 4;
    float2Byte(data->F_IaVy, &buffer[index]); index += 4;
    float2Byte(data->F_KaAy, &buffer[index]); index += 4;
    float2Byte(data->F_KeTHETA, &buffer[index]); index += 4;
    float2Byte(data->F_KeQ, &buffer[index]); index += 4;
    float2Byte(data->F_KeX, &buffer[index]); index += 4;
    float2Byte(data->F_IeX, &buffer[index]); index += 4;
    float2Byte(data->F_KeVx, &buffer[index]); index += 4;
    float2Byte(data->F_IeVx, &buffer[index]); index += 4;
    float2Byte(data->F_KeAx, &buffer[index]); index += 4;
    float2Byte(data->F_KrR, &buffer[index]); index += 4;
    float2Byte(data->F_IrR, &buffer[index]); index += 4;
    float2Byte(data->F_KrAy, &buffer[index]); index += 4;
    float2Byte(data->F_KrPSI, &buffer[index]); index += 4;
    float2Byte(data->F_KcH, &buffer[index]); index += 4;
    float2Byte(data->F_IcH, &buffer[index]); index += 4;
    float2Byte(data->F_KcHdot, &buffer[index]); index += 4;
    float2Byte(data->F_IcHdot, &buffer[index]); index += 4;
    float2Byte(data->F_KcAz, &buffer[index]); index += 4;
    float2Byte(data->F_IgRPM, &buffer[index]); index += 4;
    float2Byte(data->F_KgRPM, &buffer[index]); index += 4;
    float2Byte(data->F_Scale_factor, &buffer[index]); index += 4;

    // 【新增】打包附加参数 (4个float)
    float2Byte(data->XaccLMT, &buffer[index]); index += 4;
    float2Byte(data->YaccLMT, &buffer[index]); index += 4;
    float2Byte(data->Hground, &buffer[index]); index += 4;
    float2Byte(data->AutoTakeoffHcmd, &buffer[index]); index += 4;

    // 打包指令信息
    // CmdIdx (int32_t类型，4字节)
    int32ToBytes(data->CmdIdx, &buffer[index]); index += 4;

    // CmdMission (int32_t类型，4字节)
    int32ToBytes(data->CmdMission, &buffer[index]); index += 4;

    // CmdMissionVal (float类型，4字节)
    float2Byte(data->CmdMissionVal, &buffer[index]); index += 4;

    // 打印即将发送的ExtU_FCS数据详情
    std::cout << "=== Sending ExtU_FCS Data ===" << std::endl;
    std::cout << "Command Index: " << data->CmdIdx << std::endl;
    std::cout << "Command Mission: " << data->CmdMission << std::endl;
    std::cout << "Command Mission Value: " << data->CmdMissionVal << std::endl;
    std::cout << "Data Buffer Size: " << index << " bytes" << std::endl;

    sendNCLinkFrame(NCLINK_SEND_EXTU_FCS, buffer, index);
    std::cout << "==================================================" << std::endl;
}
void NCLinkTransceiver::sendCheckResponse(uint8_t cmd, uint8_t status) {
    uint8_t buffer[2];
    buffer[0] = cmd;
    buffer[1] = status;

    sendNCLinkFrame(CMD_CHECK_RESPONSE, buffer, 2);
}

// 发送上线包
void NCLinkTransceiver::sendOnlinePacket() {
    std::cout << "=== Sending online heartbeat packet to ground station ===" << std::endl;
    // 使用命令字0x00，数据长度为0发送心跳包
    sendNCLinkFrame(0x00, nullptr, 0);
    std::cout << "✅ Online packet sent successfully" << std::endl;
}

// 工具函数实现
void NCLinkTransceiver::float2Byte(float value, uint8_t* bytes) {
    union {
        float f;
        uint8_t b[4];
    } u;
    u.f = value;

    // 根据MiniQGCLink.cpp中的实现，检测系统大小端模式
    static bool isLittleEndian = []() {
        int test = 1;
        return (*(char*)&test) == 1;
    }();

    if (isLittleEndian) {
        bytes[0] = u.b[0];
        bytes[1] = u.b[1];
        bytes[2] = u.b[2];
        bytes[3] = u.b[3];
    } else {
        bytes[0] = u.b[3];
        bytes[1] = u.b[2];
        bytes[2] = u.b[1];
        bytes[3] = u.b[0];
    }
}

float NCLinkTransceiver::byte2Float(uint8_t* bytes) {
    union {
        float f;
        uint8_t b[4];
    } u;

    u.b[0] = bytes[0];
    u.b[1] = bytes[1];
    u.b[2] = bytes[2];
    u.b[3] = bytes[3];

    return u.f;
}

void NCLinkTransceiver::int32ToBytes(int32_t value, uint8_t* bytes) {
    bytes[0] = (value >> 24) & 0xFF;
    bytes[1] = (value >> 16) & 0xFF;
    bytes[2] = (value >> 8) & 0xFF;
    bytes[3] = value & 0xFF;
}

int32_t NCLinkTransceiver::bytesToInt32(uint8_t* bytes) {
    return (bytes[0] << 24) | (bytes[1] << 16) | (bytes[2] << 8) | bytes[3];
}

uint8_t NCLinkTransceiver::calculateChecksum(uint8_t* data, uint8_t len) {
    uint8_t sum = 0;
    for (uint8_t i = 0; i < len; i++) {
        sum ^= data[i];
    }
    return sum;
}
