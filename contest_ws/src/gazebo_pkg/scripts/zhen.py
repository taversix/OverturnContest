# The original version of recognizer.py

from pathlib import Path
from datetime import datetime
import cv2
import rospy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from ultralytics import YOLO
from std_msgs.msg import String


def save_next_image(directory, bridge, topic):
    try:
        if directory is None or not directory.is_dir():
            return (False, "请先选好保存文件夹", None)

        msg = rospy.wait_for_message(topic, Image, timeout=3.0)
        img = bridge.imgmsg_to_cv2(msg, "bgr8")

        name = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        save_path = directory / f"image_{name}.png"
        cv2.imwrite(str(save_path), img)

        return (True, str(save_path), img)

    except rospy.ROSException:
        return (False, "收不到图片，超时或者话题不对", None)
    except Exception as e:
        return (False, f"保存出错：{e}", None)


if __name__ == "__main__":
    rospy.init_node("img_node")
    pub=rospy.Publisher("results",String,queue_size=1)

    bridge = CvBridge()
    topic = "cam"
    model = YOLO(r"/home/tav/Share/WProjects/OverturnContest/contest_ws/src/gazebo_pkg/train_outputs/best.pt")

    directory = Path("/home/tav/Share/WProjects/OverturnContest/contest_ws/src/gazebo_pkg/images")
    directory.mkdir(parents=True, exist_ok=True)

    ok, info, img = save_next_image(directory, bridge, topic)
    print(ok, info)
    end="识别错误"
    if ok:
        res = model.predict(img, conf=0.1)
        print("YOLO检测完成")
        for r in res:
            if(r.boxes.shape[0]<2):
                print("识别错误")
                end="识别错误"
            else:
                boxes = r.boxes
                tmp=[]
                # 同时遍历类别、置信度
                for cls_id, conf in zip(boxes.cls, boxes.conf):
                    name = r.names[int(cls_id)]
                    line=f"物品：{name}，置信度：{conf.item():.4f}"
                    print(line)
                    tmp.append(line)
                end= ";".join(tmp)

    msg=String()
    msg.data=end
    pub.publish(msg)
    rospy.signal_shutdown("取完一帧结束")
