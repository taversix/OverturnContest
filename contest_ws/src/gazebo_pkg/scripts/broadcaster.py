import rospy
from std_msgs.msg import String
from tav_lib.srv import Simple, SimpleRequest
import os
import io
import wave
import dashscope
from dashscope.audio.tts_v2 import SpeechSynthesizer
import subprocess

# Simple.code
BROADCASTER = 3
# TTS 保存路径
TTS_DIR = "/home/tav/Share/WProjects/OverturnContest/contest_ws/src/gazebo_pkg/tts"

# 拼接音频（在内存拼接，所以要用到 io）
def concat_audios(items: list) -> bytes:
    buffer = io.BytesIO()

    with wave.open(buffer, "wb") as output:
        output.setnchannels(1)
        output.setsampwidth(2)
        output.setframerate(24000)

        for i, name in enumerate(["prefix", *items]):
            if i:
                output.writeframes(b"\x00\x00" * 1200)

            with wave.open(f"{TTS_DIR}/{name}.wav", "rb") as audio:
                output.writeframes(audio.readframes(audio.getnframes()))

    return buffer.getvalue()

# 播放音频
def play_audio(audio: bytes, speed: float = 1.0, volume: float = 100.0):
    subprocess.run(
        [
            "mpv",
            "--no-video",
            "--no-terminal",
            f"--speed={speed}",
            f"--volume={volume}",
            "-"
        ],
        input=audio,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        check=True
    )

# 接收任务回调
def on_task(msg):
    data = msg.data.split("|")
    
    if data[0] == "broadcaster":
        objects = data[1:]

        rospy.logwarn("\n在识别区识别到：" + " ".join(objects))

        submit = SimpleRequest()
        submit.code = BROADCASTER
        submit.data = "done"
        client(submit)

        # 播放音频
        play_audio(concat_audios(objects), speed=2.0, volume=120)
        
# 初始化 TTS
dashscope.api_key = os.environ["DASHSCOPE_API_KEY"]
# 初始化 ROS
rospy.init_node("broadcaster")
# 调整输出格式
os.environ["ROSCONSOLE_FORMAT"] = "Broadcaster  ${walltime:%H:%M:%S.%f}\n  ${message}"
# 提交任务客户端
client = rospy.ServiceProxy("/scheduler/submit", Simple)
rospy.logwarn("正在等待调度器服务端...")
client.wait_for_service()
rospy.logwarn("已连接 /scheduler/submit")
# 接收任务订阅者
sub = rospy.Subscriber("/scheduler/task", String, on_task, queue_size=1)
# 事件监听
rospy.spin()