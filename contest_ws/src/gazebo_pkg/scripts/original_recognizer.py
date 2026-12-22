# Slightly modified from Hou Qingyang
# Main logic reserved

import rospy
import cv2
import cv_bridge
from ultralytics import YOLO
from datetime import datetime
from sensor_msgs.msg import Image
from std_msgs.msg import String
from tav_lib.srv import Simple, SimpleRequest

PICTURES_PATH = "/home/tav/Share/OverturnContest/contest_ws/gazebo_pkg/captures/"
PT_PATH = "/home/tav/Share/WProjects/OverturnContest/contest_ws/src/gazebo_pkg/train_outputs/best.pt"

# 获取图像函数
def get_img(bridge):
    try:
        # 取一帧 Image
        img_msg = rospy.wait_for_message("/cam", Image, timeout=1.0)
        rospy.logwarn("已收到一帧 /cam 图像消息")
        # 转换成 cv 图像
        img = bridge.imgmsg_to_cv2(img_msg, "bgr8")
        # 以日期时间当做文件名
        file_name = datetime.now().strftime("%Y-%m-%d_%H:%M:%S_%f")
        # 保存到本地
        ret = cv2.imwrite(PICTURES_PATH + file_name + ".jpg", img)
        if ret:
            rospy.logwarn("图像保存成功：%s.jpg", PICTURES_PATH + file_name)
        else:
            rospy.logwarn("图像保存失败！")
        return True, img
    except rospy.ROSInterruptException:
        raise
    except Exception as e:
        # 捕获 ROS 错误并直接打印
        rospy.logwarn("出错：%s", str(e))
        return False, str(e)

# 识别图像函数
def recognize(model, img):
    results = model.predict(img, conf=0.25, verbose=False)
    result = results[0]
    boxes = result.boxes
    names = result.names
    # 判断框框数量
    if len(boxes) == 0:
        rospy.logwarn("未识别到物品！")
        return False, "未识别到物品！"
    if len(boxes) > 2:
        rospy.logwarn("识别到大于 2 个物品！")
        return False, "识别到大于 2 个物品！"
    # 框框数量符合预期
    predictions = []
    for cls_id, conf in zip(boxes.cls, boxes.conf):
        object_name = names[int(cls_id.item())]
        object_confidence = conf.item()
        predictions.append((object_name, object_confidence))
        rospy.logwarn("识别到物品：%s，置信度 %.2f%%", object_name, object_confidence*100)
    return True, predictions

# 任务接收回调函数
def on_task(msg: String):
    global bridge, model, sched_client
    if(msg.data == "recognizer|start"):
        rospy.logwarn("收到新的导航任务")
        ok, attach = get_img(bridge)
        if ok:
            result = recognize(model, attach)
            if result[0]:
                for prediction in result[1]:
                    submit = SimpleRequest()
                    submit.code = 0
                    submit.data = f"{prediction[0]}|{prediction[1]*100:.2f}%"
                    sched_client(submit)
            else:
                submit = SimpleRequest()
                submit.code = 0
                submit.data = f"failure|{result[1]}"
                sched_client(submit)
        else:
            submit = SimpleRequest()
            submit.code = 0
            submit.data = f"failure|{attach}"
            sched_client(submit)
        rospy.logwarn("结果已提交")

# 初始化节点
rospy.init_node("recognizer")
# 状态提交客户端
sched_client = rospy.ServiceProxy("/scheduler/submit", Simple)
rospy.logwarn("正在等待服务端可用...")
rospy.wait_for_service("/scheduler/submit", timeout=5.0)
rospy.logwarn("已连接：/scheduler/submit")
# 任务接收订阅者
task_sub = rospy.Subscriber("/scheduler/task", String, on_task)
rospy.logwarn("事件接收订阅者已创建：/scheduler/task")
# CV Bridge 对象
bridge = cv_bridge.CvBridge()
# YOLO 模型对象
model = YOLO(PT_PATH)
rospy.logwarn("YOLO 模型已加载：%s", PT_PATH)
# 监听事件
rospy.spin()




