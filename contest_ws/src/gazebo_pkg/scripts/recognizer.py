# Slightly modified from Hou Qingyang
# Main logic reserved

import rospy
import cv2
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from ultralytics import YOLO
from std_msgs.msg import String
from tav_lib.srv import Simple

from pathlib import Path
from datetime import datetime

# 初始化节点
rospy.init_node("recognizer")
# 状态服务器
sched_cient = rospy.ServiceProxy("/scheduler/submit", Simple)
# 消息发布



