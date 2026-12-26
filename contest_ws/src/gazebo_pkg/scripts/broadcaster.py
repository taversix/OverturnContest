import rospy
from std_msgs.msg import String
from tav_lib.srv import Simple, SimpleRequest
import os
import dashscope
from dashscope.audio.tts_v2 import SpeechSynthesizer
import subprocess

BROADCASTER = 3
AUDIO_PATH = "/tmp/tts.mp3"


def ali_tts(text):
    synthesizer = SpeechSynthesizer(model="cosyvoice-v3-flash", voice="longanyang")
    audio = synthesizer.call(text)
    with open(AUDIO_PATH, "wb") as f:
        f.write(audio)
    subprocess.run(["mpv", "--no-video", "--volume=200", "--speed=2.0", AUDIO_PATH], check=True, timeout=15)


def on_task(msg):
    data = msg.data.split("|")
    
    if data[0] == "broadcaster":
        objects = data[1:]

        rospy.logwarn("在识别区识别到：" + " ".join(objects))

        submit = SimpleRequest()
        submit.code = BROADCASTER
        submit.data = "done"
        client(submit)

        text = "在识别区识别到" + "、".join(objects)
        ali_tts(text)


# 初始化 TTS
dashscope.api_key = os.environ["DASHSCOPE_API_KEY"]
#ali_tts("侯庆洋。你好。")

# 初始化 ROS
rospy.init_node("broadcaster")
client = rospy.ServiceProxy("/scheduler/submit", Simple)
sub = rospy.Subscriber("/scheduler/task", String, on_task, queue_size=1)
rospy.spin()