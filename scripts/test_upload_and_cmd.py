#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
test_upload_and_cmd.py — 指令队列（cmd_queue）功能测试

测试目标：
  1. 通过 cmd_queue Service 向 CDC 节点发送一次性指令
  2. 订阅 /cdc_feedback 话题接收下位机返回的确认信息
  3. 验证指令能否正常下发和反馈

使用方式：
  rosrun cdc_download_pkg test_upload_and_cmd.py

发送的指令内容：
  - cmd = "takk\0"（指令标识）
  - x=8, y=8, z=-8（对应速度值）
"""

import rospy
from cdc_download_pkg.srv import cmd_queue
from std_msgs.msg import String

rospy.init_node('test_cdc_download', anonymous=True)

# 创建 cmd_queue 服务代理
cmd_service = rospy.ServiceProxy('/cdc_download_node/cmd_queue', cmd_queue)
print("connect success")

# 订阅 feedback 话题，接收下位机反馈
def callback(data):
    print("[feedback]uploaded: [%s]", data.data)

receiver = rospy.Subscriber("/cdc_download_node/cdc_feedback", String, callback)
print("feedback connect success")

# 发送一条测试指令
print("sent_takk")
res = cmd_service.call("takk\0", 8, 8, -8)

# 保持节点运行，等待 feedback 回调
rospy.spin()
