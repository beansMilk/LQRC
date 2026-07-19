#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
test_cdc_download.py — CDC 下载节点功能测试

测试目标：
  1. 通过 cdc_start Service 启动话题订阅
  2. 以 30Hz 频率向 /cmd_vel 发布速度指令（线性递增：-5 → +4）
  3. 通过 cdc_stop Service 停止订阅
  4. 验证停止后能否再次启动订阅

使用方式：
  rosrun cdc_download_pkg test_cdc_download.py

【注意事项】
  - 当前为无限循环（while True），需要 Ctrl+C 手动终止
  - finally 块中的第二次 start_service 在 stop 之后立即执行
"""

import rospy
from geometry_msgs.msg import Twist
from cdc_download_pkg.srv import start_cdc_sub, stop_cdc_sub
import time

rospy.init_node('test_cdc_download', anonymous=True)

# 创建服务代理
start_service = rospy.ServiceProxy('/cdc_download_node/cdc_start', start_cdc_sub)
stop_service = rospy.ServiceProxy('/cdc_download_node/cdc_stop', stop_cdc_sub)

# 创建发布器
pub = rospy.Publisher("cmd_vel", Twist, queue_size=1)

# === 第1步：启动订阅 ===
rospy.loginfo("Starting subscription...")
# 参数：(topic, frequency)
response = start_service("/cmd_vel", 30)
if response.success:
    rospy.loginfo(f"Start success! Busy topic: {response.busy_topic}")
else:
    rospy.logerr(f"Start failed: {response.error}")

# === 第2步：持续发布速度指令 ===
rospy.loginfo("Publishing")
rate = rospy.Rate(30)
start_time = time.time()
i = 0

msg = Twist()  # 全部初始化为 0

try:
    while True:
        # 线性值在 -5 ~ +4 之间循环
        msg.linear.x = i
        i += 1
        if i >= 5:
            rospy.loginfo("finish a sendloop")
            i = -5

        pub.publish(msg)
        rate.sleep()

finally:
    # === 第3步：停止订阅 ===
    stop_response = stop_service("/cmd_vel")
    if stop_response.success:
        rospy.loginfo("Stop success!")
    else:
        rospy.logerr(f"Stop failed: {stop_response.error}")

    # === 第4步：再次启动订阅（验证能否在 stop 后重新 start） ===
    rospy.loginfo("Starting subscription...")
    response = start_service("/cmd_vel", 30)
    if response.success:
        rospy.loginfo(f"Start success! Busy topic: {response.busy_topic}")
    else:
        rospy.logerr(f"Start failed: {response.error}")
