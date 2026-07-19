#include "CDC_module.h"
#include "ros/ros.h"
#include "ros/callback_queue.h"
#include <std_msgs/String.h>
#include "geometry_msgs/Twist.h"
#include <thread>
#include <queue>
#include <deque>
#include <mutex>
#include <atomic>
#include <memory>
#include <fstream>
#include "cdc_download_pkg/start_cdc_sub.h"
#include "cdc_download_pkg/stop_cdc_sub.h"
#include "cdc_download_pkg/cmd_queue.h"

/**
 * @brief CDC 下载/通信 ROS 节点类
 * 
 * 职责：
 *   1. 通过 Service 接口接收外部"开始订阅"、"停止订阅"请求
 *   2. 订阅 ROS 速度话题，将收到的速度指令通过 CDC（串口）发送到下位机
 *   3. 维护一个指令队列（cmd_queue），支持一次性指令的下发和超时重发
 *   4. 通过 feedback_pub 发布下位机返回的反馈信息
 * 
 * 线程模型：
 *   - 主线程：处理 Service 回调（srv_callbackqueue）
 *   - subscribe_thread：订阅话题并高频发送数据到串口
 *   - cmd_queue_thread：独立处理一次性指令队列，支持超时重发
 * 
 * 全局锁层级（所有多锁操作使用 std::lock 避免死锁）：
 *   高优先级 → 低优先级：cmd_queue_mutex → cdc_mutex → cmd_vel_mutex
 */
class cdc_node {
private:
    // ============ 串口及状态 ============
    std::unique_ptr<CDC> cdc;        // CDC 串口通信对象
    std::atomic<bool> cdc_health;    // CDC 健康状态标志（当前未使用）

    // ============ 配置参数 ============
    int srv_check_frequency;         // 指令队列轮询频率 (Hz)
    double cmd_queue_timeout;        // 指令超时重发阈值 (秒)
    int behavior_subscriber_frequency; // 行为话题的订阅频率 (Hz)
    double subscribe_timeout;        // 订阅超时时间（= 2 × 1/frequency）
    
    // ============ 状态 ============
    std::atomic<bool> busy{false};   // 是否有活跃的订阅会话
    std::string subscribed_topic;    // 当前订阅的话题名

    // ============ ROS 句柄 ============
    ros::NodeHandle nh;                     // 私有节点句柄（~名称空间）
    ros::NodeHandle cmd_vel_update_nh;      // 速度更新专用句柄（独立 CallbackQueue）
    
    // ============ Service / Publisher ============
    ros::ServiceServer start_srv;           // 启动订阅的服务
    ros::ServiceServer stop_srv;            // 停止订阅的服务
    ros::ServiceServer cmd_queue_updater;   // 指令队列更新服务
    ros::Publisher feedback_pub;            // 下位机反馈发布者

    // ============ ROS 订阅 ============
    ros::Subscriber sub;                    // 订阅者对象（预留）

    // ============ 线程 ============
    std::thread subscribe_thread;           // 订阅循环线程
    std::thread cmd_queue_thread;           // 指令队列处理线程

    // ============ 互斥锁 ============
    std::mutex cmd_queue_mutex;         // 保护 cmd_queue / cmd_queue_timeout_map
    std::mutex cmd_vel_mutex;           // 保护 cmd_vel（行为速度）
    std::mutex cdc_mutex;               // 保护 CDC 串口发送
    std::mutex feedback_deque_mutex;    // 保护 feedback_deque

    // ============ 数据存储 ============
    geometry_msgs::Twist cmd_vel;                // 最新行为速度指令
    std::queue<std::pair<std::string, Eigen::Vector3i>> cmd_queue = {}; // 待发送的一次性指令队列
    /**
     * 超时重发映射表：
     *   key  = cmd + "sd"（指令标识+后缀）
     *   value = (发送时间戳, (指令字符串, x/y/z))
     *   超时未收到反馈时，重新入队
     */
    std::map<std::string, std::pair<ros::Time, std::pair<std::string, Eigen::Vector3i>>> cmd_queue_timeout_map = {};
    std::deque<std::string> feedback_deque = {};  // 最近收到的反馈（最多保留 3 条）
    
public:
    // 独立 CallbackQueue：服务请求走 srv_callbackqueue，话题回调走 cmd_vel_callbackqueue
    ros::CallbackQueue srv_callbackqueue;
    ros::CallbackQueue cmd_vel_callbackqueue;

    /**
     * @brief 构造函数
     * 
     * 初始化 CDC 串口、ROS Service/Publisher、回调函数注册、
     * 启动 cmd_queue_thread 独立线程处理指令队列。
     */
    cdc_node() :
        cdc(std::make_unique<CDC>("/dev/ttyACM0")),
        srv_check_frequency(100),
        cmd_queue_timeout(0.5),
        subscribed_topic("")
        {
        nh = ros::NodeHandle("~");
        cmd_vel_update_nh = ros::NodeHandle("~");

        nh.setCallbackQueue(&srv_callbackqueue);
        cmd_vel_update_nh.setCallbackQueue(&cmd_vel_callbackqueue);

        cmd_vel = geometry_msgs::Twist();

        start_srv = nh.advertiseService("cdc_start", 
            &cdc_node::startCallback, 
            this);
        stop_srv = nh.advertiseService("cdc_stop", 
            &cdc_node::stopCallback, 
            this);
        
        cmd_queue_updater = nh.advertiseService("cmd_queue", 
            &cdc_node::cmd_queue_update, 
            this);

        feedback_pub = nh.advertise<std_msgs::String>("cdc_feedback", 1);
        cmd_queue_thread = std::thread(&cdc_node::cmd_queue_download, this);

        // 注册 CDC 串口接收回调
        // 注意：仅非"sd"的反馈才发布到 ROS 话题以减少广播开销
        // "sd" 仅用于 cmd_queue 的超时匹配校验，不浪费带宽
        cdc->setStringCallback([this](const std::string& data) {
            // "sd" 是下位机对动作指令的确认回传，不入 ROS 话题
            if (data != "sd") {
                std_msgs::String msg;
                msg.data = data;
                this->feedback_pub.publish(msg);
            }
            this->feedback_deque_update(data);
        });
        ROS_INFO("cdc_download_ready"); 
    };

    // ============ Service 回调 ============
    /** 启动订阅服务回调 */
    bool startCallback(cdc_download_pkg::start_cdc_sub::Request &req, 
        cdc_download_pkg::start_cdc_sub::Response &res);
    /** 停止订阅服务回调 */
    bool stopCallback(cdc_download_pkg::stop_cdc_sub::Request &req, 
        cdc_download_pkg::stop_cdc_sub::Response &res);

    // ============ 订阅循环函数（在线程中运行） ============
    /**
     * @brief 行为话题订阅循环
     * 
     * 订阅一个话题，持续将接收到的速度指令通过 CDC 发送到下位机。
     * 使用独立的 cmd_vel_update_nh（cmd_vel_callbackqueue）处理话题回调，
     * 避免与服务回调互相阻塞。
     */
    void behavior_subscriber(const std::string& topic);
    /** 指令队列下载线程：发送一次性指令并处理超时重发 */
    void cmd_queue_download();

    // ============ 话题更新回调 ============
    /** 行为速度话题回调 */
    void behavior_subscriber_update(const geometry_msgs::Twist::ConstPtr& msg);
    /** 指令队列更新 Service 回调 */
    bool cmd_queue_update(cdc_download_pkg::cmd_queue::Request &req, cdc_download_pkg::cmd_queue::Response &res);
    
    /** 更新反馈 deque（最多保留最近 3 条） */
    void feedback_deque_update(const std::string&);
};
