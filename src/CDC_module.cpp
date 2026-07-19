#include "CDC_module.h"

// ==================== SerialListener 实现 ====================

SerialListener::SerialListener(itas109::CSerialPort* sp) : m_sp(sp) {}

/**
 * @brief 串口有数据到达时的回调
 * 
 * 由 CSerialPort 内部线程触发。
 * 读到的原始数据按字符串处理，去除末尾 \r\n 后通过 stringCallback 通知上层。
 * （dataCallback 当前未使用，保留供后续结构化解析）
 */
void SerialListener::onReadEvent(const char* portName, unsigned int readBufferLen) {
    if (readBufferLen > 0) {
        char *data = new char[readBufferLen + 1];
        int recLen = m_sp->readData(data, readBufferLen);
        
        if (recLen > 0) {
            data[recLen] = '\0';
            
            // 当作字符串处理，去掉可能的尾部 \r\n
            // 注意：必须用带长度的构造，下位机回传可能包含 \0（如 "takk\0sd"）
            std::string str(data, recLen);
            while (!str.empty() && (str.back() == '\r' || str.back() == '\n')) {
                str.pop_back();
            }
            if (!str.empty() && stringCallback) {
                stringCallback(str);
            }
        }
        delete[] data;
    }
}

void SerialListener::setDataCallback(std::function<void(const serial_data&)> cb) {
    dataCallback = cb;
}

void SerialListener::setStringCallback(std::function<void(const std::string&)> cb) {
    stringCallback = cb;
}

// ==================== CDC 实现 ====================

/**
 * @brief double → uint16 速度值映射
 * 
 * 将物理速度值（-8.0 ~ +8.0）线性映射到 uint16（0 ~ 65535）。
 * 超过范围的值会被钳位。
 */
uint16_t CDC::map_double2uint16(double value) {
    if (value < MIN_CDC_VEL_VALUE) value = MIN_CDC_VEL_VALUE;
    if (value > MAX_CDC_VEL_VALUE) value = MAX_CDC_VEL_VALUE;
    return static_cast<uint16_t>((value + CDC_VEL_OFFSET) * CDC_VEL_SCALE);
}

/**
 * @brief 构造函数：打开串口，失败时自动扫描其他可用端口
 * 
 * 尝试顺序：
 *   1. 尝试打开指定 portName
 *   2. 扫描所有 ttyACM 端口（跳过已试过的）
 *   3. 扫描所有 ttyUSB 端口
 *   4. 全部失败则调用 exit(EXIT_FAILURE)
 * 
 * @param portName 首选串口设备路径
 */
CDC::CDC(std::string portName) {
    listener = new SerialListener(&serial);
    serial.init(portName.c_str(), itas109::BaudRate115200, 
                itas109::ParityNone, itas109::DataBits8, 
                itas109::StopOne, itas109::FlowNone, 4096);
    serial.connectReadEvent(listener);
    serial.setOperateMode(itas109::AsynchronousOperate);

    if (serial.open()) {
        ROS_INFO("Port opened: %s", portName.c_str());
    } else {
        std::string errorMsg = serial.getLastErrorMsg();
        ROS_INFO("Failed to open port: %s, ERROR MSG: %s", 
            portName.c_str(), errorMsg.c_str());
        
        // 获取所有可用串口
        std::vector<itas109::SerialPortInfo> portInfoList = itas109::CSerialPortInfo::availablePortInfos();
        
        bool opened = false;
        
        // 第1步：尝试所有 ttyACM 端口
        for (const auto& info : portInfoList) {
            if (strstr(info.portName, "ttyACM") != nullptr) {
                if (info.portName == portName) continue;  // 跳过已经试过的
                
                serial.close();
                serial.init(info.portName, itas109::BaudRate115200, 
                            itas109::ParityNone, itas109::DataBits8, 
                            itas109::StopOne, itas109::FlowNone, 4096);
                serial.connectReadEvent(listener);
                serial.setOperateMode(itas109::AsynchronousOperate);
                
                if (serial.open()) {
                    ROS_INFO("Port opened: %s", info.portName);
                    opened = true;
                    break;
                }
            }
        }
        
        // 第2步：如果 ACM 都连不上，尝试 ttyUSB 端口
        if (!opened) {
            for (const auto& info : portInfoList) {
                if (strstr(info.portName, "ttyUSB") != nullptr) {
                    serial.close();
                    serial.init(info.portName, itas109::BaudRate115200, 
                                itas109::ParityNone, itas109::DataBits8, 
                                itas109::StopOne, itas109::FlowNone, 4096);
                    serial.connectReadEvent(listener);
                    serial.setOperateMode(itas109::AsynchronousOperate);
                    
                    if (serial.open()) {
                        ROS_INFO("Port opened: %s", info.portName);
                        opened = true;
                        break;
                    }
                }
            }
        }
        
        // 第3步：全部失败，退出
        if (!opened) {
            ROS_ERROR("Failed to open any serial port (ACM or USB)!");
            exit(EXIT_FAILURE);
        }
    }
}

CDC::~CDC() {
    serial.close();
    delete listener;
}

// ============ 发送函数实现 ============

/**
 * @brief 发送纯字符串，末尾自动添加 \r\n
 */
bool CDC::send(const std::string& str) {
    std::string sendStr = str + "\r\n";
    int result = serial.writeData(sendStr.c_str(), sendStr.length());
    return result == sendStr.length();
}

/**
 * @brief 发送二进制结构体（固定 11 字节）
 */
bool CDC::send(const serial_data& data) {
    int result = serial.writeData(&data, sizeof(serial_data));
    return result == sizeof(serial_data);
}

/**
 * @brief 将字符串+3个double值打包成 serial_data 发送
 * 
 * double 值会经由 map_double2uint16 映射为 uint16。
 */
bool CDC::send(const std::string& str, double x, double y, double z) {
    serial_data data;
    strncpy(data.info, str.c_str(), 5);
    data.x_or_direct = map_double2uint16(x);
    data.y = map_double2uint16(y);
    data.z_or_omiga = map_double2uint16(z);
    return send(data);
}

/**
 * @brief 将字符串+三维向量打包发送（方便与 Eigen 向量配合）
 */
bool CDC::send(const std::string& str, Eigen::Vector3d& vec) {
    return send(str, vec[0], vec[1], vec[2]);
}

// ============ 分步发送（log_data + send_data） ============

/**
 * @brief 将数据暂存到 temp_data 缓冲区（准备发送）
 * 
 * 与 send_data() 配合使用，适用于高频循环中
 * 先填充数据再统一发送的场景。
 */
void CDC::log_data(const std::string& str, const double& x, const double& y, const double& z) {
    strncpy(temp_data.info, str.c_str(), 5);
    temp_data.x_or_direct = map_double2uint16(x);
    temp_data.y = map_double2uint16(y);
    temp_data.z_or_omiga = map_double2uint16(z);
}

void CDC::log_data(const std::string& str, const Eigen::Vector2d& vec, const double& w) {
    log_data(str, vec[0], vec[1], w);
    std::cout << "log_data: " << vec.transpose() << " " << w << std::endl;
}

/**
 * @brief 将 temp_data 缓冲区内容发送出去
 * @return true=发送成功
 */
bool CDC::send_data() {
    return send(temp_data);
}

// ============ 回调注册 ============

void CDC::setDataCallback(std::function<void(const serial_data&)> cb) {
    if (listener) listener->setDataCallback(cb);
}

void CDC::setStringCallback(std::function<void(const std::string&)> cb) {
    if (listener) listener->setStringCallback(cb);
}
