#!/usr/bin/env python3

import math
import os
from queue import Queue, Empty

import rospy
from std_msgs.msg import String
from actionlib_msgs.msg import GoalID
from dynamic_reconfigure.client import Client
from tav_lib.srv import Simple

# 导航器 Simple.code
NAVIGATOR = 1
# 动态调参常量
SIMPLE, CORRIDOR = 0, 1
POSITION_ONLY, FULL_POSE = 0, 1

# 赛道正交轴相对于 map 的角度偏移（deg）
MAP_YAW = 1.7778

# 航点、运动模式、行进方向、锁头方向、终点策略
# 行进方向与锁头方向相对于赛道正交轴，单位为 deg
# SIMPLE 不使用这两个方向参数；FULL_POSE 使用 waypoints.xml 中的目标姿态
ROUTES = {
    "c1": [
        ("C1", CORRIDOR,   0, 0, POSITION_ONLY),
        ("C2", CORRIDOR, -90, 0, POSITION_ONLY),
        ("C3", CORRIDOR,   0, 0, POSITION_ONLY),
        ("C4", CORRIDOR,  90, 0, POSITION_ONLY),
        ("C5", CORRIDOR,   0, 0, POSITION_ONLY),
        ("C6", CORRIDOR, -90, 0, POSITION_ONLY),
        ("C7", CORRIDOR, 180, 0, POSITION_ONLY),
        ("C8", CORRIDOR,  90, 0, POSITION_ONLY),

        # E1 到位后再向西转头，随后保持朝西平移出迷宫
        ("E1", CORRIDOR, 180,   0, FULL_POSE),
        ("T",  CORRIDOR, -90, -90, POSITION_ONLY),
        ("R",  CORRIDOR, 180, -90, POSITION_ONLY),
        ("E2", CORRIDOR, -90, -90, POSITION_ONLY),
    ],

    # 三次独立识别：每项任务到达一个识别点后交还 Scheduler
    "settle1": [
        ("B1", SIMPLE, 0, 0, FULL_POSE),
    ],
    "settle2": [
        ("B2", SIMPLE, 0, 0, FULL_POSE),
    ],
    "settle3": [
        ("B3", SIMPLE, 0, 0, FULL_POSE),
    ],

    "return": [
        # 在开阔区完成朝西的姿态调整，再锁头横穿出口
        ("E2", SIMPLE,    0,   0, FULL_POSE),
        ("R",  CORRIDOR, 90, -90, FULL_POSE),
    ],

    "p1": [
        ("T",   CORRIDOR,   0, -90, POSITION_ONLY),
        # E1R 与 E1 同位置，但终点朝向恢复到 0°
        ("E1R", CORRIDOR,  90, -90, FULL_POSE),
        ("C8",  CORRIDOR,   0,   0, POSITION_ONLY),
        ("C7",  CORRIDOR, -90,   0, POSITION_ONLY),
        ("A",   CORRIDOR,   0,   0, POSITION_ONLY),
        ("P1",  CORRIDOR,  90,   0, POSITION_ONLY),
    ],

    "p2": [
        ("T",   CORRIDOR,   0, -90, POSITION_ONLY),
        ("E1R", CORRIDOR,  90, -90, FULL_POSE),
        ("C8",  CORRIDOR,   0,   0, POSITION_ONLY),
        ("C7",  CORRIDOR, -90,   0, POSITION_ONLY),
        ("C6",  CORRIDOR,   0,   0, POSITION_ONLY),
        ("C5",  CORRIDOR,  90,   0, POSITION_ONLY),
        ("C4",  CORRIDOR, 180,   0, POSITION_ONLY),
        ("C3",  CORRIDOR, -90,   0, POSITION_ONLY),
        ("P2",  CORRIDOR, 180,   0, POSITION_ONLY),
    ],
}

tasks = Queue()
results = Queue()

# 赛道角度转 map 角度
def map_angle(degrees):
    angle = math.radians(degrees + MAP_YAW)
    return math.atan2(math.sin(angle), math.cos(angle))

# 接收 Scheduler 任务
def on_task(msg):
    role, _, task = msg.data.partition("|")
    if role == "navigator":
        tasks.put(task)

# 接收 Waterplus 导航结果
def on_result(msg):
    results.put(msg.data.strip().lower())

# 前往单个航点
def navigate(waypoint, mode, course, lock, policy):
    # 配置当前航段，只修改运动语义，不覆盖 RQT 调好的 PID 等参数
    config = {
        "motion_mode": mode,
        "goal_policy": policy,
    }
    if mode == CORRIDOR:
        config["course_yaw"] = map_angle(course)
        config["target_yaw"] = map_angle(lock)
    cfg.update_configuration(config)

    # 清除上一次任务留下的导航结果
    while True:
        try:
            results.get_nowait()
        except Empty:
            break

    rospy.logwarn("前往 %s | %s | %s",
                  waypoint,
                  "CORRIDOR" if mode == CORRIDOR else "SIMPLE",
                  "FULL_POSE" if policy == FULL_POSE else "POSITION_ONLY")

    # 由 wp_navi_server 接收航点名称并执行导航
    goal_pub.publish(String(data=waypoint))

    # 等待 Waterplus 返回 done / failure
    try:
        result = results.get(timeout=timeout)
    except Empty:
        # 沿用旧版超时取消，不通过 Action Client 发送导航目标。
        cancel_pub.publish(GoalID())
        raise RuntimeError("航点 " + waypoint + " 导航超时")
    if result != "done":
        raise RuntimeError("航点 " + waypoint + " 导航失败：" + result)

    rospy.logwarn("航点 %s 到达", waypoint)

# 顺序执行一个任务的所有航段
def execute_task(task):
    route = ROUTES[task]

    # 仅用于调试：允许从出迷宫路线的指定航点开始。
    if task == "c1" and start != "C1":
        index = [step[0] for step in route].index(start)
        route = route[index:]

    for step in route:
        navigate(*step)

# 主函数
def run():
    # Python 真麻烦
    global cfg, goal_pub, cancel_pub, timeout, start
    # 初始化节点
    rospy.init_node("navigator")
    # 调整输出格式
    os.environ["ROSCONSOLE_FORMAT"] = "Navigator  ${walltime:%H:%M:%S.%f}\n ${message}"
    # 参数
    move_base = rospy.get_param("~move_base", "/move_base")
    planner = rospy.get_param("~planner", move_base + "/TavLocalPlanner")
    timeout = float(rospy.get_param("~timeout", 45.0))
    start = rospy.get_param("~start", "C1")
    # TavLocalPlanner 参数
    cfg = Client(planner, timeout=10.0)
    # 目标话题发布者
    goal_pub = rospy.Publisher("/waterplus/navi_waypoint", String, queue_size=1)
    # 结果话题订阅者
    result_sub = rospy.Subscriber("/waterplus/navi_result", String, on_result, queue_size=10)
    # 取消任务发布者
    cancel_pub = rospy.Publisher(move_base + "/cancel", GoalID, queue_size=1)

    # 等待 Waterplus 双向话题连接，避免丢失首条任务或结果
    while not rospy.is_shutdown():
        if goal_pub.get_num_connections() and result_sub.get_num_connections():
            break
        rospy.sleep(0.1)
    if rospy.is_shutdown():
        return

    rospy.wait_for_service("/scheduler/submit")
    submit = rospy.ServiceProxy("/scheduler/submit", Simple)
    task_sub = rospy.Subscriber("/scheduler/task", String, on_task, queue_size=1)

    rospy.logwarn("已初始化，等待 Scheduler 发布任务")

    while not rospy.is_shutdown():
        try:
            task = tasks.get(timeout=0.2)
        except Empty:
            continue

        rospy.logwarn("收到任务 %s", task)
        try:
            execute_task(task)
            result = "done"
        except rospy.ROSInterruptException:
            break
        except Exception as e:
            rospy.logerr("%s", str(e))
            result = "failure|" + str(e).replace("|", "/")

        if not rospy.is_shutdown():
            submit(NAVIGATOR, result)

if __name__ == "__main__":
    try:
        run()
    except rospy.ROSInterruptException:
        pass
