#ifndef CDC_module_H
#define CDC_module_H

#include <CSerialPort/SerialPort.h>
#include <CSerialPort/SerialPortInfo.h>
#include <cstring>
#include <iostream>
#include "ros/ros.h"
#include <eigen3/Eigen/Dense>
#include <functional>

// ==================== 速度值范围映射宏 ====================
// 将下位机物理速度范围 -8.0 ~ +8.0 映射到 uint16 (0 ~ 65535)
#define MIN_CDC_VEL_VALUE   -8.0
#define MAX_CDC_VEL_VALUE   8.0
#define CDC_VEL_RANGE       (MAX_CDC_VEL_VALUE - MIN_CDC_VEL_VALUE)
#define CDC_VEL_OFFSET      (CDC_VEL_RANGE / 2.0)   // 偏移量：将负值平移到非负区间
#define CDC_VEL_SCALE       (65535.0 / CDC_VEL_RANGE) // 缩放系数

#pragma pack(push, 1)
/**
 * @brief 串口通信协议结构体（1字节对齐，无填充）
 * 
 * 数据包格式（固定 11 字节）：
 *   info[5]      — 指令标识字符串（如 "cmdv\0"、"takk\0"），最多 5 字节
 *   x_or_direct  — X 方向速度或方向值（uint16, 0~65535）
 *   y            — Y 方向速度值（uint16）
 *   z_or_omiga   — Z 方向速度或角速度值（uint16）
 */
struct serial_data {
    serial_data() {
        strcpy(info, "null");
        x_or_direct = 0;
        y = 0;
        z_or_omiga = 0;
    }
    char info[5];          // 指令标识，以 '\0' 结尾的字符串
    uint16_t x_or_direct;  // X 方向值 或 方向编码
    uint16_t y;            // Y 方向值
    uint16_t z_or_omiga;   // Z 方向值 或 角速度
};
#pragma pack(pop)

/**
 * @brief 串口数据接收监听器
 * 
 * 继承 itas109::CSerialPortListener，在后台线程接收串口数据，
 * 解析后通过回调函数通知上层。
 */
class SerialListener : public itas109::CSerialPortListener {
public:
    SerialListener(itas109::CSerialPort* sp);
    /**
     * @brief 串口读事件回调（由 CSerialPort 内部线程触发）
     * @param portName      串口名称
     * @param readBufferLen 可读取的字节数
     */
    void onReadEvent(const char* portName, unsigned int readBufferLen) override;
    
    /** 设置原始结构体数据回调 */
    void setDataCallback(std::function<void(const serial_data&)> cb);
    /** 设置字符串数据回调（ROS 节点层使用此回调发布 feedback） */
    void setStringCallback(std::function<void(const std::string&)> cb);
    
private:
    itas109::CSerialPort* m_sp;                      // 关联的串口对象
    std::function<void(const serial_data&)> dataCallback;   // 结构体回调
    std::function<void(const std::string&)> stringCallback; // 字符串回调
};

/**
 * @brief CDC 下位机通信管理类
 * 
 * 封装串口打开/关闭、数据发送（支持多重重载）、
 * 速度值 double↔uint16 映射、接收回调注册。
 */
class CDC {
public:
    /**
     * @brief 构造：尝试打开指定串口，失败后自动扫描其他可用端口
     * @param portName 首选串口名，如 "/dev/ttyACM0"
     */
    CDC(std::string portName);
    ~CDC();
    
    // ============ 发送函数（重载） ============
    bool send(const std::string& str);              // 纯字符串（末尾自动加 \r\n）
    bool send(const serial_data& data);             // 结构体（二进制）
    bool send(const std::string& str, double x, double y, double z); // 字符串+3个double值
    bool send(const std::string& str, Eigen::Vector3d& vec);         // 字符串+三维向量
    
    // ============ 分步发送（log_data + send_data） ============
    /**
     * @brief 将数据暂存到 temp_data 缓冲区
     */
    void log_data(const std::string& str, const double& x, const double& y, const double& z);
    void log_data(const std::string& str, const Eigen::Vector2d& vec, const double& w);
    /**
     * @brief 将 temp_data 缓冲区内容发送出去
     * @return true=发送成功
     */
    bool send_data();
    
    // ============ 回调注册 ============
    void setDataCallback(std::function<void(const serial_data&)>);
    void setStringCallback(std::function<void(const std::string&)>);
    
    itas109::CSerialPort serial;    // CSerialPort 串口对象
    serial_data temp_data;          // 待发送的临时缓冲区
    
private:
    /**
     * @brief 将 double 速度值映射为 uint16 串口协议值
     * 
     * 映射公式：uint16 = (value + OFFSET) * SCALE
     * 输入范围：-8.0 ~ +8.0 → 输出范围：0 ~ 65535
     * 超出范围的输入会被钳位到边界值。
     */
    uint16_t map_double2uint16(double value);
    SerialListener* listener;  // 接收监听器
};

#endif
