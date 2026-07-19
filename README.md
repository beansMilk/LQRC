# CDC_download_pkg

通过串口（CDC 虚拟串口）与下位机双向通信的 ROS 包。订阅速度话题实时下发，支持一次性指令队列 + 超时重发，并接收下位机反馈。

---

## 目录

1. [包概述](#1-包概述)
2. [快速开始](#2-快速开始)
3. [代码架构与数据流](#3-代码架构与数据流)
4. [串口识别逻辑](#4-串口识别逻辑)
5. [SD 回传校验协议](#5-sd-回传校验协议)
6. [循环频率说明](#6-循环频率说明)
7. [关键可调参数](#7-关键可调参数)
8. [ROS 接口说明](#8-ros-接口说明)
9. [伪代码流程](#9-伪代码流程)
10. [编译与依赖](#10-编译与依赖)
11. [已知问题与待改进 (TODO)](#11-已知问题与待改进-todo)
12. [代码质量评估](#12-代码质量评估)
13. [许可](#13-许可)

---

## 1. 包概述

**作用：** 通过串口（CDC 虚拟串口）与下位机（如达妙电机驱动板）通信，将 ROS 速度指令转发给底层，同时接收下位机反馈。

**适用场景：**
- 订阅 ROS `geometry_msgs/Twist` 速度话题，实时下发
- 通过 Service 发送一次性动作指令（带超时重发）

**文件结构：**

```
CDC_download_pkg/
├── include/
│   ├── CDC_module.h         # 串口通信层：串口打开/关闭、数据发送、接收回调
│   └── cdc_download.h       # ROS 节点层：Service、订阅、线程管理
├── src/
│   ├── CDC_module.cpp       # 串口通信层实现
│   └── cdc_download.cpp     # ROS 节点层实现
├── scripts/
│   ├── test_cdc_download.py     # 订阅测试（发布速度指令）
│   └── test_upload_and_cmd.py   # 指令队列测试
├── srv/
│   ├── start_cdc_sub.srv    # 启动订阅服务
│   ├── stop_cdc_sub.srv     # 停止订阅服务
│   └── cmd_queue.srv        # 指令队列服务
├── CMakeLists.txt
├── package.xml
├── LICENSE
└── README.md
```

---

## 2. 快速开始

### 2.1 启动节点

```bash
rosrun cdc_download_pkg cdc_download_node
```

成功启动后会打印 `cdc_download_ready`，串口自动扫描可用端口。

### 2.2 启动速度订阅

在另一个终端中：

```bash
rosservice call /cdc_download_node/cdc_start "{topic: '/cmd_vel', frequency: 30}"
```

之后向 `/cmd_vel` 发布 `geometry_msgs/Twist`，节点会实时通过串口转发到下位机。

### 2.3 停止订阅

```bash
rosservice call /cdc_download_node/cdc_stop "{busy_topic: '/cmd_vel'}"
```

### 2.4 发送一次性指令

```bash
rosservice call /cdc_download_node/cmd_queue "{cmd: 'takk\0', x: 8.0, y: 8.0, z: -8.0}"
```

### 2.5 查看反馈

```bash
rostopic echo /cdc_download_node/cdc_feedback
```

### 2.6 一键测试

两个 Python 测试脚本可直接运行：

```bash
# 测试 1：启动/停止订阅 + 发布速度指令
rosrun cdc_download_pkg test_cdc_download.py

# 测试 2：发送一次性指令 + 接收反馈
rosrun cdc_download_pkg test_upload_and_cmd.py
```

---

## 3. 代码架构与数据流

### 架构分层

```
┌──────────────────────────────────────────────────┐
│              ROS 节点层 (cdc_download)            │
│  ┌────────────────┐  ┌────────────────────────┐  │
│  │ Service 回调线程 │  │  subscribe_thread      │  │
│  │ (主线程)        │  │  (订阅话题 + 高频发送)   │  │
│  │  cdc_start      │  │  behavior_subscriber() │  │
│  │  cdc_stop       │  │                       │  │
│  │  cmd_queue      │  │                       │  │
│  └────────────────┘  └────────────────────────┘  │
│            │                    │                 │
│            ▼                    ▼                 │
│  ┌──────────────────────────────────────────┐    │
│  │  cmd_queue_thread (独立线程)              │    │
│  │  发一次性指令 + 超时重发                   │    │
│  └──────────────────────────────────────────┘    │
└──────────────────────┬───────────────────────────┘
                        │ CDC::log_data() + CDC::send_data()
                        ▼
┌──────────────────────────────────────────────────┐
│           串口通信层 (CDC_module)                  │
│  ┌────────────────┐  ┌────────────────────────┐  │
│  │ CDC::send()    │  │ SerialListener         │  │
│  │ (重载 ×4)      │  │ onReadEvent() 回调    │  │
│  └────────────────┘  └────────────────────────┘  │
│                │               │                  │
│                ▼               ▼                  │
│        ┌────────────────────────────┐            │
│        │  CSerialPort (itas109)      │            │
│        │  串口通信库                  │            │
│        └────────────────────────────┘            │
└──────────────────────────────────────────────────┘
```

### 锁安全策略

代码使用 `std::lock()` 同时获取多个 mutex，避免死锁。全局锁层级（从高到低）：

```
cmd_queue_mutex → cdc_mutex → cmd_vel_mutex
```

任何时候需要同时锁多个 mutex 时，必须遵循此顺序或使用 `std::lock()` 一次性获取。

### 数据流向

```
速度数据流向（高频）：
  ROS 话题 (cmd_vel) → behavior_subscriber_update()
    → cmd_vel (内存) → behavior_subscriber() 主循环
      → CDC::log_data() → CDC::send_data() → 串口 → 下位机

一次性指令流向（低频）：
   外部 Service 调用 cmd_queue → cmd_queue (队列)
     → cmd_queue_thread 主循环 → CDC::log_data() + CDC::send_data()
       → 下位机执行 → 回传"命令+sd" → onReadEvent()
         → stringCallback → feedback_pub + feedback_deque (超时匹配)
         → 注意：裸"sd"会被过滤不进 ROS 话题，但"命令+sd"是有效反馈正常发布

下位机反馈流向（"命令+sd"等有效反馈）：
  串口数据 → onReadEvent() → stringCallback
    → feedback_pub (ROS 话题 "/cdc_feedback")
    → feedback_deque_update() → feedback_deque
      → cmd_queue_thread 用 feedback_deque 匹配超时映射，确认指令已执行
```

---

## 4. 串口识别逻辑

### 优先级顺序

```
第1步：尝试打开指定端口（默认 /dev/ttyACM0）
  ├── 成功 → 直接使用
  └── 失败 → 进入自动扫描

第2步：扫描所有 ttyACM 端口（达妙等 CDC 设备）
  └── 跳过第1步已试过的端口，找到第一个可用的

第3步：扫描所有 ttyUSB 端口（CH340 等 USB 串口）
  └── 作为调试备选，连接成功即可用

第4步：全部失败 → exit(EXIT_FAILURE) 退出
```

**默认设备：** `/dev/ttyACM0`（达妙驱动板）
**备选设备：** `ttyUSB*`（CH340 调试器）
**波特率：** 115200（可在 `CDC_module.cpp` 构造函数中修改）

> 如果要调试模式，把达妙板拔掉插上 CH340，代码会自动识别 ttyUSB 端口。

---

## 5. SD 回传校验协议

下位机与上位机的约定：

- **速度指令（高频）** — 使用 `cmdv\0` 作为标识，**不需要** SD 回传校验
- **动作指令（低频）** — 如 `takk\0`，所有非 `cmdv` 的指令，**下位机执行完成后必须在收到的命令后面加上 `sd` 回传**（如发送 `takk` 则回传 `takksd`），上位机收到 `命令+sd` 后才认为指令执行完毕

### 超时重发机制

```
发出指令 → 记录到 cmd_queue_timeout_map（key = 命令+sd，带时间戳）
  ↓
等待下位机回传 "命令+sd" → 从超时映射中移除，确认成功
  ↓
超时（默认 0.5秒）未收到 → 重新入队 cmd_queue
  ↓
等待下一次发送机会 → 重复上述流程
```

### 回传匹配机制

下位机回传 `"命令+sd"`（如 `"takksd"`），代码将其用于 `feedback_deque` 的超时匹配，同时也发布到 ROS `/cdc_feedback` 话题（带命令标识的反馈有实际意义）。

回调中的 `data != "sd"` 检查仅过滤裸 `"sd"`（异常情况下的安全保护），正常的 `"命令+sd"` 不受影响。

```cpp
// cdc_node 构造函数中的回调注册
cdc->setStringCallback([this](const std::string& data) {
    if (data != "sd") {                     // 裸 "sd" 不入 ROS 话题（安全过滤）
        std_msgs::String msg;
        msg.data = data;                    // "命令+sd" 是有效反馈，正常发布
        this->feedback_pub.publish(msg);
    }
    this->feedback_deque_update(data);      // 始终进入 deque 做超时匹配
});
```

**重要：** 当前超时重试次数无上限，下位机一直不回确认会无限重试。建议后续加入最大重试次数。

---

## 6. 循环频率说明

### 当前所有循环

| 循环 | 代码位置 | 默认频率 | 说明 |
|------|---------|---------|------|
| 主循环 | `cdc_download.cpp` main() | 100 Hz | 处理 Service 回调 |
| 订阅循环 | `behavior_subscriber()` | 100 Hz | 发送速度到下位机 |
| 指令队列循环 | `cmd_queue_download()` | 100 Hz | 处理一次性指令 |

### 频率配置建议

**推荐频率：30 Hz** —— 超过此频率容易丢包。最高不建议超过 100 Hz。

**⚠️ 重要限制：** 如果要修改循环频率，**必须将所有涉及 `ros::Rate` / `ros::Duration` 的循环同步修改**。否则所有循环会按最低频率运行（具体原因未知，可能与 ROS 内部的时间调度机制有关，留待后续排查）。

> TODO：这是一个未解问题，后续可以深入排查 ROS Rate 在多线程下的同步行为。

---

## 7. 关键可调参数

### 7.1 串口参数（CDC_module.cpp）

```cpp
// === 在 CDC 构造函数中 ===
serial.init(
    portName.c_str(),
    itas109::BaudRate115200,   // ← 波特率，可改为 9600 / 57600 等
    itas109::ParityNone,       // ← 校验位
    itas109::DataBits8,        // ← 数据位
    itas109::StopOne,          // ← 停止位
    itas109::FlowNone,         // ← 流控制
    4096                       // ← 接收缓冲区大小
);
```

### 7.2 速度映射范围（CDC_module.h）

```cpp
#define MIN_CDC_VEL_VALUE   -8.0    // 速度下限
#define MAX_CDC_VEL_VALUE   8.0     // 速度上限
```

映射关系：物理值 -8.0 ~ +8.0 → uint16 0 ~ 65535。

### 7.3 接收回调注册位置（cdc_download.h，构造函数中）

```cpp
cdc->setStringCallback([this](const std::string& data) {
    // data 就是下位机回传的字符串
    // "sd" 用于内部超时校验，不进 ROS 话题
    if (data != "sd") {
        std_msgs::String msg;
        msg.data = data;
        this->feedback_pub.publish(msg);
    }
    this->feedback_deque_update(data);
});
```

### 7.4 指令队列超时（cdc_download.h，构造函数初始化列表）

```cpp
cmd_queue_timeout(0.5)  // 单位：秒，建议 0.2~2.0
```

### 7.5 队列轮询频率（cdc_download.h）

```cpp
srv_check_frequency(100)  // cmd_queue_thread 的循环频率 (Hz)
```

---

## 8. ROS 接口说明

### 提供 Service

#### cdc_start — 启动话题订阅

| 方向 | 字段 | 类型 | 说明 |
|------|------|------|------|
| Request | `topic` | `string` | 要订阅的话题名称（如 `/cmd_vel`） |
| Request | `frequency` | `int32` | 话题接收频率 (Hz) |
| Response | `success` | `bool` | 是否成功启动 |
| Response | `busy_topic` | `string` | 当前占用的话题名（失败时告知谁在占用） |
| Response | `error` | `string` | 错误描述 |

**行为：**
- 如果已有活跃订阅，拒绝新请求（`busy_topic` 告知占用者）
- 话题名为空则拒绝
- 成功后启动独立线程订阅指定话题

#### cdc_stop — 停止话题订阅

| 方向 | 字段 | 类型 | 说明 |
|------|------|------|------|
| Request | `busy_topic` | `string` | 要停止的话题名（必须与当前活跃话题匹配） |
| Response | `success` | `bool` | 是否成功停止 |
| Response | `error` | `string` | 错误描述 |

**行为：**
- 当前无活跃订阅则拒绝
- 话题名不匹配当前会话则拒绝
- 成功后停止订阅线程，发送停车指令

#### cmd_queue — 向指令队列添加一次性指令

| 方向 | 字段 | 类型 | 说明 |
|------|------|------|------|
| Request | `cmd` | `string` | 指令标识字符串（如 `"takk\0"`） |
| Request | `x` | `float64` | X 方向值 |
| Request | `y` | `float64` | Y 方向值 |
| Request | `z` | `float64` | Z 方向值 |
| Response | `success` | `bool` | 是否成功入队（队列无满的情况，始终为 true） |

**行为：**
- 指令入队后由 `cmd_queue_thread` 异步发送并等待 SD 回传确认
- 超时未确认则自动重发

### 发布 Topic

| 话题名 | 类型 | 说明 |
|--------|------|------|
| `/cdc_download_node/cdc_feedback` | `std_msgs/String` | 下位机反馈（"sd" 指令确认不回传此话题） |

### 订阅 Topic

由 `cdc_start` 服务动态指定，类型为 `geometry_msgs/Twist`。

---

## 9. 伪代码流程

### 9.1 节点启动流程

```
main()
├── ros::init("cdc_download_node")
├── cdc_node 构造
│   ├── 打开串口 (自动扫描 ACM → USB)
│   ├── 注册 Service (cdc_start, cdc_stop, cmd_queue)
│   ├── 注册 Publisher (cdc_feedback)
│   ├── 注册串口接收回调
│   │   └── data == "sd"? → 仅入 deque，不入 ROS 话题
│   │   └── data != "sd"? → 入 ROS 话题 + 入 deque
│   ├── 启动 cmd_queue_thread (一次性指令处理线程)
│   └── 打印 "cdc_download_ready"
└── while ros::ok()
    └── 处理 srv_callbackqueue (Service 请求)
```

### 9.2 启动订阅流程

```
外部调用 cdc_start Service
├── 检查是否已有活跃订阅 (busy?) → 有则拒绝
├── 检查话题名是否为空 → 空则拒绝
├── busy = true
├── 启动 subscribe_thread
│   └── behavior_subscriber()
│       ├── 订阅行为话题 (cmd_vel)
│       └── while(busy)
│           ├── std::lock(cdc_mutex, cmd_vel_mutex)
│           ├── CDC::log_data("cmdv", x, y, z)
│           ├── CDC::send_data()
│           └── sleep(100Hz)
└── 返回 success=true
```

### 9.3 停止订阅流程

```
外部调用 cdc_stop Service
├── 检查是否有活跃订阅 → 无则拒绝
├── 检查话题名是否匹配 → 不匹配则拒绝
├── busy = false
├── subscribe_thread 循环检测到 busy=false → 退出
│   ├── 发送停止命令 (cmdv 0,0,0)
│   ├── 清理 cmd_vel
│   └── 清理 subscribed_topic
├── join 等待线程结束
└── 返回 success=true
```

### 9.4 指令队列处理流程

```
cmd_queue_thread (独立线程，一直运行)
└── while ros::ok()
    ├── Step 1：发送队列中的所有指令
    │   └── while cmd_queue 不为空
    │       ├── std::lock(cmd_queue_mutex, cdc_mutex)  ← 防死锁
    │       ├── CDC::log_data(cmd, x, y, z)
    │       ├── CDC::send_data()
    │       ├── 等待 0.1 秒
    │       ├── 释放 cdc_mutex
    │       ├── 记录到 cmd_queue_timeout_map (key = cmd + "sd")
    │       ├── 弹出已发送的指令
    │       └── 释放 cmd_queue_mutex
    │
    ├── Step 2：用 feedback_deque 匹配确认
    │   ├── 遍历 feedback_deque
    │   └── 如果某条 feedback 匹配超时映射中的 key
    │       └── 从超时映射和 feedback_deque 中移除
    │
    ├── Step 3：超时重发
    │   └── 遍历 cmd_queue_timeout_map
    │       └── 如果超时 (>0.5秒)
    │           ├── 重新入队 cmd_queue
    │           └── 从超时映射中移除
    │
    └── sleep(100Hz)
```

### 9.5 cmd_queue 服务推荐用法

`cmd_queue` 服务配合 `cdc_feedback` 话题，可以实现**指令发送 + 等待下位机确认**的可靠交互模式。以下是两个经实战验证的封装函数，可直接复制到你的节点中使用：

#### 9.5.1 发送指令并等待反馈（wait_for_feedback）

```cpp
#include "cdc_download_pkg/cmd_queue.h"
#include <std_msgs/String.h>

bool wait_for_feedback(
    ros::ServiceClient& cdc_cmd_server,
    const std::string& cmd,
    double x, double y, double z,
    const std::string& feedback,    // 期望的反馈字符串
    double timeout) {               // 超时（秒）

    cdc_download_pkg::cmd_queue srv;
    srv.request.cmd = cmd;
    srv.request.x = x;
    srv.request.y = y;
    srv.request.z = z;

    if (!cdc_cmd_server.call(srv)) {
        ROS_ERROR("send cmd %s failed!", cmd.c_str());
        return false;
    }

    auto start = ros::Time::now();
    while (ros::ok()) {
        std_msgs::String::ConstPtr msg =
            ros::topic::waitForMessage<std_msgs::String>(
                "/cdc_download_node/cdc_feedback",
                ros::Duration(std::max(
                  timeout - (ros::Time::now() - start).toSec(), 0.0
                )));

        if (msg && msg->data == feedback)
            return true;  // 收到预期反馈

        if ((ros::Time::now() - start).toSec() > timeout)
            break;  // 超时
    }
    ROS_WARN("wait_for_feedback timeout: %s", cmd.c_str());
    return false;
};
```

**适用场景：** 取 KFS、上下楼梯、放物料等需要下位机确认完成的一次性动作。

#### 9.5.2 发送单次指令（send_cmd）

```cpp
bool send_cmd(
    ros::ServiceClient& cdc_cmd_server,
    const std::string& cmd,
    double x, double y, double z) {

    if (!ros::service::waitForService(
            "/cdc_download_node/cmd_queue", ros::Duration(5.0))) {
        ROS_ERROR("CDC cmd server not available!");
        return false;
    }

    cdc_download_pkg::cmd_queue srv;
    srv.request.cmd = cmd;
    srv.request.x = x;
    srv.request.y = y;
    srv.request.z = z;

    if (cdc_cmd_server.call(srv)) {
        ROS_INFO("send_cmd %s success", cmd.c_str());
        return true;
    } else {
        ROS_ERROR("send_cmd %s failed!", cmd.c_str());
        return false;
    }
};
```

**适用场景：** 停车、紧急停止等不需要等待确认的快速指令。

#### 9.5.3 典型使用流程

```
1. 构造 ros::ServiceClient（在构造函数中初始化）：
   cdc_cmd_server = nh.serviceClient<cdc_download_pkg::cmd_queue>(
       "/cdc_download_node/cmd_queue");

2. 发送取 KFS 指令并等待完成：
   wait_for_feedback(cdc_cmd_server, "takk", 1.2, 8, -8, "takkfn", 5.0);

3. 发送停车指令（不等待）：
   send_cmd(cdc_cmd_server, "cmdv", 0, 0, 0);
```

> **注意：** `waitForMessage` 在等待期间会阻塞当前线程。如果你的节点需要同时处理其他回调，建议在独立线程中使用，或使用 `ros::spinOnce()` + 轮询的方式代替。

---

## 10. 编译与依赖

### 环境要求

| 依赖 | 版本要求 | 说明 |
|------|---------|------|
| ROS | Melodic / Noetic | catkin 编译系统 |
| C++ | C++17 或更高 | `CMAKE_CXX_STANDARD 17` |
| CMake | ≥ 3.0.2 | |

### 外部依赖

#### CSerialPort（核心依赖）

本包使用 [itas109/CSerialPort](https://github.com/itas109/CSerialPort) 进行串口通信。推荐从源码编译安装：

```bash
git clone https://github.com/itas109/CSerialPort.git
cd CSerialPort
git checkout v4.3.1    # 推荐使用 tag 版本
mkdir build && cd build
cmake ..
make -j$(nproc)
sudo make install
```

安装后系统应有 `/usr/local/lib/libcserialport.so` 及对应头文件。

#### 其他系统依赖

```bash
sudo apt install libeigen3-dev libcereal-dev
```

### 编译

将本包放入 catkin 工作区后：

```bash
cd ~/catkin_ws
catkin_make --pkg cdc_download_pkg
# 或
catkin build cdc_download_pkg
```

编译后记得 source：

```bash
source ~/catkin_ws/devel/setup.bash
```

---

## 11. 已知问题与待改进 (TODO)

| 优先级 | 问题 | 说明 | 位置 |
|--------|------|------|------|
| 🟡 P1 | 超时重试无上限 | 下位机一直不回复 sd 会无限重发，建议加最大重试次数 | `cdc_download.cpp` `cmd_queue_download()` |
| 🟡 P1 | `SerialListener` 使用裸指针 | 应改为 `std::unique_ptr` | `CDC_module.h` / `CDC_module.cpp` |
| 🟡 P1 | 循环频率同步问题 | 所有循环的 Rate 需同步修改，否则按最低频率运行，原因未知 | 全局 |
| 🟢 P2 | `subscribe_timeout` 计算了但未使用 | 定义了一个 `subscribe_timeout` 变量但未实际使用 | `cdc_download.cpp` |
| 🟢 P2 | 无析构函数清理线程 | `cdc_node` 没有 join 线程，节点退出时可能残留未结束的线程 | `cdc_download.h` |
| 🟢 P2 | `#define` 宏应改为 `constexpr` | 宏不提供类型检查，建议用 `constexpr` 或 `inline constexpr` | `CDC_module.h` |
| 🟢 P3 | `"sd"` 后缀含义不直观 | `cmd_queue_timeout_map` 的 key 拼接了 `+ "sd"`，建议用结构体或枚举 | `cdc_download.cpp` |

### 已修复的问题

| 问题 | 修复内容 |
|------|---------|
| 🔴 锁顺序不一致可能导致死锁 | `cmd_queue_download` 和 `behavior_subscriber` 的多锁区域均已改用 `std::lock()` 一次性获取，遵循全局锁层级 |
| 🔴 `subscribeTopic` 异常时返回 `true` | 已将订阅逻辑内联到 `startCallback` 中，异常时 `busy = false` 并返回 `false` |
| 🟡 SD 回传浪费带宽 | `"sd"` 不再发布到 ROS `/cdc_feedback` 话题，仅用于内部超时匹配 |
| 🟡 align 双话题模式 | 已删除整个 align 功能（`with_align_subscriber`、`align_subscriber_update`、相关变量和锁） |

---

## 12. 代码质量评估

### 总体评分：⭐⭐⭐✩✩（中上，6.5 / 10）

### 优点

- **分层架构清晰**：CDC 串口通信层与 ROS 节点层职责分离，`CDC_module` 可独立于 ROS 使用
- **串口容错机制实用**：自动扫描 ACM → USB，在开发和生产环境中都很省心
- **指令闭环设计完整**：队列 + 超时映射 + 反馈匹配，实现了一个简易的可靠传输协议
- **线程隔离正确**：Service 使用独立的 CallbackQueue，不阻塞话题回调
- **使用了现代 C++ 特性**：`unique_ptr` / `atomic` / `Eigen` / `std::function` / `std::lock`，代码风格较新
- **锁粒度合理**：按资源分锁而非一把大锁，多锁区域使用 `std::lock()` 防死锁

### 需要改进的主要方面

1. **异常处理 (P0)** — 已修复 `subscribeTopic` 异常返回问题
2. **多线程安全 (P0)** — 已修复锁顺序不一致问题
3. **资源管理 (P1)** — `SerialListener` 裸指针、线程未在析构中 join，虽然短期内不会 crash 但属于惯用法缺陷
4. **边界条件 (P1)** — 超时重试无上限、队列空时 lock / unlock 的效率损失，在实际长期运行中可能暴露问题
5. **可维护性 (P2)** — 魔数、宏、命名不一致，这些不影响运行但增加后续维护成本

### 总结

整体代码**能跑、够用、设计思路正确**。几个主要风险（锁顺序、异常处理边界、SD 广播浪费）已在最新版本中修复。

---

## 13. 许可

本项目采用 **MIT License**。

```
MIT License

Copyright (c) 2026 beansMilk

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.
```

**简要说明：** 你可以自由使用、修改、分发本代码，但必须保留原始版权声明和许可声明。作者不承担任何担保责任。

---

*文档版本：v2.0 / 最后更新：2026-07-19*
