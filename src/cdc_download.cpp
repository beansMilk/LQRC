#include "cdc_download.h"

// ================================
// feedback_deque_update
// 将下位机反馈追加到 deque，保留最近 3 条
// 这些反馈随后会被 cmd_queue_download 用来匹配超时映射
// ================================
void cdc_node::feedback_deque_update(const std::string& _data) {
    std::lock_guard<std::mutex> lock(feedback_deque_mutex);
    feedback_deque.push_back(_data);
    if (feedback_deque.size() > 3) {
        feedback_deque.pop_front();
    }
}

/**
 * @brief 指令队列下载线程主循环
 * 
 * 独立线程运行，负责：
 *   1. 将 cmd_queue 中的一次性指令通过串口依次发出
 *   2. 将发出指令记入 cmd_queue_timeout_map（附带时间戳）
 *   3. 检查 feedback_deque，匹配已确认的指令，从超时映射中移除
 *   4. 检查超时映射中超过 cmd_queue_timeout 的指令，重新入队重发
 * 
 * 锁安全：使用 std::lock 同时获取 cmd_queue_mutex 和 cdc_mutex，
 *         遵循全局锁层级（cmd_queue_mutex → cdc_mutex），避免死锁。
 */
void cdc_node::cmd_queue_download() {
    if (ros::ok()) {
        ros::Rate loop_rate(this->srv_check_frequency);
        while (ros::ok()) {
            // 第1步：发送 cmd_queue 中所有待发送指令
            while (!this->cmd_queue.empty()) {
                // std::lock 同时锁两个 mutex，避免死锁
                std::lock(this->cmd_queue_mutex, this->cdc_mutex);
                std::unique_lock<std::mutex> queue_lock(this->cmd_queue_mutex, std::adopt_lock);
                std::unique_lock<std::mutex> cdc_lock(this->cdc_mutex, std::adopt_lock);

                this->cdc->log_data(this->cmd_queue.front().first, 
                    this->cmd_queue.front().second.x(), 
                    this->cmd_queue.front().second.y(), 
                    this->cmd_queue.front().second.z());
                this->cdc->send_data();
                ros::Duration(0.1).sleep();

                // 先释放 cdc_mutex（后续不再需要 CDC 操作）
                cdc_lock.unlock();
                ROS_INFO("sent cmd: %s", this->cmd_queue.front().first.c_str());
                // 用 c_str() 去掉命令中可能含有的 \0（下位机忽略 \0，回传也不带 \0）
                this->cmd_queue_timeout_map[std::string(this->cmd_queue.front().first.c_str()) + "sd"] = 
                    std::make_pair(ros::Time::now(), this->cmd_queue.front());
                this->cmd_queue.pop();
                // queue_lock 在此作用域结束时自动释放
            }

            // 第2步：用 feedback_deque 匹配已确认的指令，从超时映射中移除
            if (!this->feedback_deque.empty()) {
                std::lock_guard<std::mutex> lock(this->feedback_deque_mutex);
                for (auto it = this->feedback_deque.begin();it != this->feedback_deque.end();) {
                    auto itt = this->cmd_queue_timeout_map.find(*it);
                    if (itt != this->cmd_queue_timeout_map.end()) {
                        this->cmd_queue_timeout_map.erase(*it);
                        it = this->feedback_deque.erase(it);
                    } else {
                        ++it;
                    }
                }
            }

            // 第3步：遍历超时映射，超时的指令重新入队重发
            for (auto it = this->cmd_queue_timeout_map.begin(); it != this->cmd_queue_timeout_map.end();) {
                if ((ros::Time::now() - it->second.first).toSec() > this->cmd_queue_timeout) {
                    // 只需锁 cmd_queue_mutex（cdc_mutex 不涉及）
                    std::lock_guard<std::mutex> lock(this->cmd_queue_mutex);
                    this->cmd_queue.push(it->second.second);
                    it = this->cmd_queue_timeout_map.erase(it);
                } else {
                    ++it;
                }
            }
            loop_rate.sleep();
        }
    }
}

/**
 * @brief 启动订阅 Service 回调
 * 
 * 流程：
 *   1. 如果有上一次订阅线程残留，等待它结束（join）
 *   2. 检查是否已有活跃订阅（busy），有则拒绝
 *   3. 检查话题名是否为空
 *   4. 设置 busy = true，记录订阅频率，启动行为订阅线程
 * 
 * @param req  请求：topic（话题名）, frequency（接收频率）
 * @param res  响应：success, busy_topic, error
 */
bool cdc_node::startCallback(cdc_download_pkg::start_cdc_sub::Request &req, 
    cdc_download_pkg::start_cdc_sub::Response &res) {
    res.success = false;
    if (this->subscribe_thread.joinable()) {
        this->subscribe_thread.join();
    }

    if (this->busy) {
        res.error = "CDC_download_busy: " + this->subscribed_topic;
        res.busy_topic = this->subscribed_topic;
        ROS_WARN("CDC_download_busy: %s", this->subscribed_topic.c_str());
        return true;
    }

    std::string topic = req.topic;
    if (topic.empty()) {
        res.error = "topic is empty";
        res.busy_topic =  "None";
        ROS_WARN("topic is empty");
        return true;
    }

    this->busy = true;
    this->behavior_subscriber_frequency = req.frequency;
    this->subscribe_timeout = 1.0 / this->behavior_subscriber_frequency * 2;

    // 直接启动 behavior_subscriber 线程
    try {
        this->subscribed_topic = topic;    
        subscribe_thread = std::thread(&cdc_node::behavior_subscriber, this, topic);
        res.success = true;
    } catch (const std::exception& e) {
        ROS_WARN("Failed to subscribe to topic: %s", e.what());
        this->busy = false;  // 异常时恢复状态
        res.success = false;
        res.error = "Failed to start subscription";
        res.busy_topic = "";
        return true;
    }

    if (res.success) {
        this->subscribed_topic = topic;
        res.error = "";
        res.busy_topic = this->subscribed_topic;
        ROS_INFO("CDC_download_start: %s", topic.c_str());
        return true;
    } else {
        res.error = "Failed to start subscription";
        res.busy_topic = "";
        ROS_WARN("Failed to start subscription");
        return true;
    }
}


/**
 * @brief 停止订阅 Service 回调
 * 
 * 流程：
 *   1. 检查是否当前有活跃订阅（busy），无则拒绝
 *   2. 校验请求的 busy_topic 是否匹配当前订阅话题
 *   3. 设置 busy = false → 订阅线程的 while 循环退出
 *   4. join 等待线程结束
 * 
 * @param req  请求：busy_topic（要停止的话题名）
 * @param res  响应：success, error
 */
bool cdc_node::stopCallback(cdc_download_pkg::stop_cdc_sub::Request &req, 
    cdc_download_pkg::stop_cdc_sub::Response &res) {
    res.success = false;
    if (!(this->busy)) {
        res.error = "CDC_download_free";
        ROS_WARN("CDC_download_free, can't stop any subscription");
        return true;
    }
    
    std::string busy_topic = req.busy_topic;
    if (busy_topic != this->subscribed_topic) {
        res.error = "Wrong busy_topic: please check the busy topic name, busy: " + this->subscribed_topic;
        ROS_INFO("subscribe stop fail: %s", res.error.c_str());
        return true;
    }
    std::cout << "subscribe stopping..." << std::endl;
    this->busy = false;
    if (this->subscribe_thread.joinable()) {
        this->subscribe_thread.join();
    }
    std::cout << "subscribe stopped" << std::endl;
    res.success = true;
    return true;
}

/**
 * @brief 行为话题订阅循环（运行在 subscribe_thread 中）
 * 
 * 订阅一个话题，持续将接收到的速度指令通过 CDC 发送到下位机。
 * 
 * 使用独立的 cmd_vel_update_nh（cmd_vel_callbackqueue）处理话题回调，
 * 避免与服务回调互相阻塞。
 * 
 * 锁安全：多锁区域使用 std::lock 同时获取 cdc_mutex 和 cmd_vel_mutex，
 *         遵循全局锁层级（cdc_mutex → cmd_vel_mutex），避免死锁。
 * 
 * 退出时发送停止命令 (cmdv 0,0,0) 并清理状态。
 */
void cdc_node::behavior_subscriber(const std::string& topic) {
    ros::Subscriber behavior_updater;
    ros::Rate loop_rate(100); // 循环频率 100Hz

    behavior_updater = this->cmd_vel_update_nh.subscribe(
        this->subscribed_topic, 
        this->behavior_subscriber_frequency, 
        &cdc_node::behavior_subscriber_update, 
        this);

    while (ros::ok() && this->busy) {
        // std::lock 同时锁 cdc_mutex 和 cmd_vel_mutex，避免死锁
        std::lock(this->cdc_mutex, this->cmd_vel_mutex);
        std::unique_lock<std::mutex> cdc_lock(this->cdc_mutex, std::adopt_lock);
        std::unique_lock<std::mutex> vel_lock(this->cmd_vel_mutex, std::adopt_lock);

        this->cdc->log_data("cmdv\0", 
            this->cmd_vel.linear.x, 
            this->cmd_vel.linear.y, 
            this->cmd_vel.angular.z);

        // 先释放 cmd_vel_mutex（后续不再需要速度数据）
        vel_lock.unlock();
        this->cdc->send_data();
        // cdc_lock 在此作用域结束时自动释放

        this->cmd_vel_callbackqueue.callAvailable(ros::WallDuration(0));
        loop_rate.sleep();
    }

    // 发送停止命令
    {
        std::lock_guard<std::mutex> lock(this->cdc_mutex);
        this->cdc->log_data(std::string("cmdv\0"), 0, 0, 0);
        this->cdc->send_data();
    }

    {
        std::lock_guard<std::mutex> lock(this->cmd_vel_mutex);
        this->cmd_vel = geometry_msgs::Twist();
    }

    this->subscribed_topic = "";
}


/**
 * @brief 行为速度话题回调
 * 
 * 将行为规划器发来的速度保存到 cmd_vel，
 * 后续由 behavior_subscriber 主循环消费。
 */
void cdc_node::behavior_subscriber_update(const geometry_msgs::Twist::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(this->cmd_vel_mutex);
    this->cmd_vel = *msg;
}

/**
 * @brief 指令队列更新 Service 回调
 * 
 * 外部可通过此服务向 cmd_queue 中添加一次性指令，
 * cmd_queue_download 线程会异步发送并超时重发。
 * 
 * @param req  请求：cmd（指令字符串）, x/y/z（三维值）
 * @param res  响应：success
 */
bool cdc_node::cmd_queue_update(cdc_download_pkg::cmd_queue::Request &req, cdc_download_pkg::cmd_queue::Response &res) { 
    std::lock_guard<std::mutex> lock(this->cmd_queue_mutex);
    this->cmd_queue.push(std::make_pair(req.cmd, Eigen::Vector3i(req.x, req.y, req.z)));
    res.success = true;
    return true;
}

/**
 * @brief 主函数
 * 
 * 1. 初始化 ROS 节点 "cdc_download_node"
 * 2. 构造 cdc_node 对象（自动注册 Service、启动 cmd_queue_thread）
 * 3. 进入主循环，仅处理 srv_callbackqueue 中的 Service 请求
 *    （话题回调由 cmd_vel_callbackqueue 在订阅线程中处理）
 * 4. 节点退出时打印日志
 */
int main(int argc, char** argv) {
    ros::init(argc, argv, "cdc_download_node");
    cdc_node node;
    ros::Rate loop_rate_main(100);  // 100Hz 足够
    
    // 主循环：仅处理服务回调队列
    while (ros::ok()) {
        node.srv_callbackqueue.callAvailable(ros::WallDuration(0));
        loop_rate_main.sleep();
    }
    
    ROS_INFO("CDC download node is shutting down");
    return 0;
}
