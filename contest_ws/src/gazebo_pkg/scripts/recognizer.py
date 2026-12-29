#!/usr/bin/env python3
# Slightly modified from Hou Qingyang
# Main logic reserved

# should be run under venv:overturn-recognition (on tav's device)

import os
import time
import rospy
import cv2
import cv_bridge
import numpy as np
from ultralytics import YOLO
from datetime import datetime
from sensor_msgs.msg import Image
from std_msgs.msg import String
from tav_lib.srv import Simple, SimpleRequest

# 照片保存路径
PICTURES_PATH = "/home/tav/Share/WProjects/OverturnContest/contest_ws/src/gazebo_pkg/captures/"
# 模型路径
PT_PATH = "/home/tav/Share/WProjects/OverturnContest/contest_ws/src/gazebo_pkg/train_outputs/best.pt"
# Simple.code
RECOGNIZER = 2

# 获取图像函数
def get_img(bridge):
    try:
        # 只接受收到任务 150ms 后采集的图像
        min_stamp = rospy.Time.now() + rospy.Duration(0.15)
        deadline = time.monotonic() + 2.0

        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise RuntimeError("等待新图像超时")

            img_msg = rospy.wait_for_message("/cam", Image, timeout=remaining)
            if img_msg.header.stamp >= min_stamp:
                break
        rospy.logwarn("已收到一帧 /cam 图像消息")
        img = bridge.imgmsg_to_cv2(img_msg, "bgr8")
        # 保存到本地
        file_name = datetime.now().strftime("%Y-%m-%d_%H:%M:%S_%f") + ".jpg"
        path = os.path.join(PICTURES_PATH, file_name)
        try:
            if cv2.imwrite(path, img):
                rospy.logwarn("图像保存成功：%s", path)
            else:
                rospy.logwarn("图像保存失败！")
        except cv2.error as e:
            rospy.logwarn("图像保存失败：%s", str(e))
        return True, img
    except rospy.ROSInterruptException:
        raise
    except Exception as e:
        rospy.logwarn("出错：%s", str(e))
        return False, str(e)

# 识别图像函数
def recognize(model, img):
    results = model.predict(img, conf=0.25, verbose=False)
    result = results[0]
    boxes = result.boxes
    names = result.names

    if len(boxes) == 0:
        return False, "未识别到物品！"
    if len(boxes) > 1:
        return False, "识别到大于 1 个物品！"

    # 保留同类物品；不要去重
    predictions = []
    for cls_id, conf in zip(boxes.cls, boxes.conf):
        object_name = names[int(cls_id.item())]
        object_confidence = conf.item()
        predictions.append((object_name, object_confidence))
        rospy.logwarn("识别到物品：%s，置信度 %.2f%%", object_name, object_confidence * 100)
    return True, predictions

# 提交一轮完整结果
def submit_result(data):
    submit = SimpleRequest()
    submit.code = RECOGNIZER
    submit.data = data
    response = sched_client(submit)
    if response.success:
        rospy.logwarn("识别结果已提交：%s", data)
    else:
        rospy.logwarn("Scheduler 拒绝结果：%s", response.message)

# 任务接收回调函数
def on_task(msg):
    if msg.data != "recognizer|start":
        return

    rospy.logwarn("收到新的识别任务")
    try:
        ok, attach = get_img(bridge)
        if ok:
            ok, attach = recognize(model, attach)
        if ok:
            data = "success|" + "|".join(str(name) for name, _ in attach)
        else:
            data = "failure|" + str(attach).replace("|", "/")
    except rospy.ROSInterruptException:
        raise
    except Exception as e:
        data = "failure|" + str(e).replace("|", "/")

    try:
        submit_result(data)
    except rospy.ServiceException as e:
        rospy.logerr("提交识别结果失败：%s", str(e))

# 初始化节点
rospy.init_node("recognizer")

# 调整输出格式
os.environ["ROSCONSOLE_FORMAT"] = "Recognizer  ${walltime:%H:%M:%S.%f}\n  ${message}"

# 先完成模型加载，再接受任务
bridge = cv_bridge.CvBridge()
model = YOLO(PT_PATH)
rospy.logwarn("YOLO 模型已加载：%s", PT_PATH)
model.predict(np.zeros((1080, 1920, 3), dtype=np.uint8), conf=0.25, verbose=False)
rospy.logwarn("已预热")

# 状态提交客户端
sched_client = rospy.ServiceProxy("/scheduler/submit", Simple)
rospy.logwarn("正在等待调度器服务端...")
rospy.wait_for_service("/scheduler/submit")
rospy.logwarn("已连接：/scheduler/submit")

# 任务接收订阅者
task_sub = rospy.Subscriber("/scheduler/task", String, on_task, queue_size=1)
rospy.logwarn("已就绪，等待识别任务")
rospy.spin()
