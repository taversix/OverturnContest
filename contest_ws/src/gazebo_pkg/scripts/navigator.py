#!/usr/bin/env python3
# Navigator
# 接收 Scheduler 的任务，执行 Waterplus 导航并提交结果

import math
import time
from queue import Queue, Empty

import rospy
from std_msgs.msg import String
from actionlib_msgs.msg import GoalStatus, GoalID
from move_base_msgs.msg import MoveBaseActionResult
from dynamic_reconfigure.client import Client
from tav_lib.srv import Simple, SimpleRequest

NAVIGATOR = 1
SIMPLE, CORRIDOR = 0, 1
POSITION_ONLY, FULL_POSE = 0, 1

# map 系相对于赛道正交轴的角度补偿
MAP_YAW = math.radians(1.7778)

# 出迷宫任务 c1（任务名不变，XML 航点名改为大写）
# (航点名称, 运动模式, 行进方向)
CORRIDOR_ROUTE = [
    ("C1", CORRIDOR,   0),
    ("C2", CORRIDOR, -90),
    ("C3", CORRIDOR,   0),
    ("C4", CORRIDOR,  90),
    ("C5", CORRIDOR,   0),
    ("C6", CORRIDOR, -90),
    ("C7", CORRIDOR, 180),
    ("C8", CORRIDOR,  90),
    ("E1", SIMPLE,   180),
    ("E2", SIMPLE,   -90),
    ("E3", SIMPLE,   180),
]

# 过渡点 E1～E4；B1/B2 识别点；R 播报点；A 为 P1 入口。
# 停车任务从 R 出发，先返回迷宫，再沿走廊分段平移。
WAYPOINTS = {
    "settle1": ["E4", "B1"],
    "settle2": ["B2"],
    "return":  ["E4", "E3", "R"],
    "p1":      ["E3", "E2", "E1", "C8", "C7", "A", "P1"],
    "p2":      ["E3", "E2", "E1", "C8", "C7", "C6", "C5", "C4", "C3", "P2"],
}

# 停车返程：目的航点对应的入段方向，而非 XML 的终点朝向。
# 未列出的过渡点使用 SIMPLE。
PARK_COURSES = {
    "p1": {"C8": 0, "C7": -90, "A": 0, "P1": 90},
    "p2": {"C8": 0, "C7": -90, "C6": 0, "C5": 90,
           "C4": 180, "C3": -90, "P2": 180},
}


# 任务、导航结果分别存入队列；主线程顺序执行任务
tasks = Queue()
events = Queue()


# 归一化角度
def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


# 接收 Scheduler 的任务
def on_task(msg):
    parts = msg.data.split("|")
    if len(parts) == 2 and parts[0] == "navigator":
        tasks.put(parts[1])


# 获取任务对应的航点序列
def get_route(task):
    if task == "c1":
        # 允许从中间航点开始，默认从 C1 开始
        index = [wp for wp, _, _ in CORRIDOR_ROUTE].index(start)
        return [(wp, mode, heading, POSITION_ONLY)
                for wp, mode, heading in CORRIDOR_ROUTE[index:]]

    if task not in WAYPOINTS:
        raise ValueError("未知的导航任务：" + task)

    waypoints = WAYPOINTS[task]
    route = []
    for i, waypoint in enumerate(waypoints):
        # 识别观测点必须调整到 XML 中保存的相机观测朝向
        final_observation = task in ("settle1", "settle2") and i == len(waypoints) - 1
        policy = FULL_POSE if final_observation else POSITION_ONLY
        courses = PARK_COURSES.get(task, {})
        if waypoint in courses:
            route.append((waypoint, CORRIDOR, courses[waypoint], policy))
        else:
            route.append((waypoint, SIMPLE, 0, policy))
    return route


# 前往单个航点
def navigate(waypoint, mode, heading_deg, goal_policy):
    course_yaw = normalize_angle(math.radians(heading_deg) + MAP_YAW)

    # 下发运动语义；PID、滤波、前瞻距离等保留当前动态参数
    applied = cfg.update_configuration({
        "motion_mode": mode,
        "goal_policy": goal_policy,
        "course_yaw": course_yaw,
        "target_yaw": locked_yaw,
    })
    if (int(applied["motion_mode"]) != mode or
            int(applied["goal_policy"]) != goal_policy or
            abs(normalize_angle(applied["course_yaw"] - course_yaw)) > 0.001 or
            abs(normalize_angle(applied["target_yaw"] - locked_yaw)) > 0.001):
        raise RuntimeError("运动模式、终点策略或角度参数未正确应用")

    # 清理上一段的结果
    while True:
        try:
            events.get_nowait()
        except Empty:
            break

    if mode == CORRIDOR:
        rospy.logwarn("Navigator: 前往 %s | CORRIDOR | course=%.2f° | lock=%.2f°",
                      waypoint, math.degrees(course_yaw), math.degrees(locked_yaw))
    else:
        rospy.logwarn("Navigator: 前往 %s | SIMPLE | %s", waypoint,
                      "FULL_POSE" if goal_policy == FULL_POSE else "POSITION_ONLY")

    # 发布航点；不直接向底盘发速度
    goal_pub.publish(String(data=waypoint))

    # 同时等待 Waterplus 和 move_base 的成功结果
    got_waterplus = got_action = False
    deadline = time.monotonic() + timeout
    try:
        while not rospy.is_shutdown():
            if got_waterplus and got_action:
                rospy.logwarn("Navigator: 航点 %s 到达", waypoint)
                return

            if time.monotonic() >= deadline:
                raise RuntimeError("航点 %s 导航超时" % waypoint)

            try:
                source, value = events.get(timeout=0.2)
            except Empty:
                continue

            if source == "move_base":
                if value != GoalStatus.SUCCEEDED:
                    raise RuntimeError("航点 %s action 状态=%s" % (waypoint, value))
                got_action = True
            elif source == "waterplus":
                if value != success_text:
                    raise RuntimeError("航点 %s Waterplus 结果=%s" % (waypoint, value))
                got_waterplus = True

        raise rospy.ROSInterruptException("Navigator 节点已停止")
    except Exception:
        # 比赛中 Navigator 是唯一的导航任务发布者
        if not rospy.is_shutdown():
            cancel_pub.publish(GoalID())
        raise


# 执行 Scheduler 下发的一整项任务
def execute_task(task):
    rospy.logwarn("Navigator: 收到任务 %s", task)

    route = get_route(task)
    if not route:
        raise ValueError("导航任务没有航点：" + task)

    for waypoint, mode, heading, policy in route:
        if rospy.is_shutdown():
            raise rospy.ROSInterruptException("Navigator 节点已停止")
        navigate(waypoint, mode, heading, policy)

    rospy.logwarn("Navigator: 任务 %s 完成", task)


# 向 Scheduler 提交整个任务的执行结果，而非每个航点
def submit_result(data):
    submit = SimpleRequest()
    submit.code = NAVIGATOR
    submit.data = data

    response = sched_client(submit)
    if not response.success:
        rospy.logwarn("Navigator: Scheduler 拒绝结果：%s", response.message)


# 主函数
def run():
    global cfg, sched_client, goal_pub, cancel_pub
    global start, locked_yaw, timeout, success_text

    rospy.init_node("navigator")

    move_base = rospy.get_param("~move_base", "/move_base").rstrip("/")
    planner = rospy.get_param("~planner", move_base + "/TavLocalPlanner")
    success_text = rospy.get_param("~success_text", "done").strip().lower()
    timeout = float(rospy.get_param("~timeout", 45.0))
    start = str(rospy.get_param("~start", "C1"))
    locked_yaw_deg = float(rospy.get_param("~locked_yaw_deg", 0.0))
    locked_yaw = normalize_angle(math.radians(locked_yaw_deg) + MAP_YAW)

    # 支持从 launch / 命令行覆盖各任务的航点列表
    for task, default in WAYPOINTS.items():
        value = rospy.get_param("~" + task, default)
        WAYPOINTS[task] = [str(wp) for wp in value] if isinstance(value, list) else [str(value)]

    # Waterplus / move_base 结果监听
    result_sub = rospy.Subscriber(
        "/waterplus/navi_result", String,
        lambda msg: events.put(("waterplus", msg.data.strip().lower())),
        queue_size=10
    )
    action_sub = rospy.Subscriber(
        move_base + "/result", MoveBaseActionResult,
        lambda msg: events.put(("move_base", msg.status.status)),
        queue_size=10
    )

    goal_pub = rospy.Publisher("/waterplus/navi_waypoint", String, queue_size=1)
    cancel_pub = rospy.Publisher(move_base + "/cancel", GoalID, queue_size=1)
    cfg = Client(planner, timeout=10.0)

    # 等待导航设施连接
    deadline = time.monotonic() + 10.0
    while not rospy.is_shutdown():
        if (goal_pub.get_num_connections() > 0 and
                result_sub.get_num_connections() > 0 and
                action_sub.get_num_connections() > 0):
            break
        if time.monotonic() > deadline:
            raise RuntimeError("Waterplus/move_base 话题尚未连接")
        time.sleep(0.05)
    if rospy.is_shutdown():
        return

    # 原临时脚本的终点精度，只在启动时配置一次
    # 之后仍允许你通过 rqt_reconfigure 调整
    cfg.update_configuration({
        "terminal_reach_distance": float(rospy.get_param("~terminal_reach_distance", 0.04)),
        "terminal_reach_angular": float(rospy.get_param("~terminal_reach_angular", 0.05)),
    })

    # 状态提交客户端
    rospy.wait_for_service("/scheduler/submit")
    sched_client = rospy.ServiceProxy("/scheduler/submit", Simple)

    # 所有导航设施就绪后才订阅任务
    task_sub = rospy.Subscriber("/scheduler/task", String, on_task, queue_size=1)
    rospy.logwarn("Navigator: 已初始化，等待 Scheduler 下发任务")

    # 主线程依次执行任务；ROS 的订阅回调继续接收导航结果
    while not rospy.is_shutdown():
        try:
            task = tasks.get(timeout=0.2)
        except Empty:
            continue

        try:
            execute_task(task)
            result = "done"
        except rospy.ROSInterruptException:
            break
        except Exception as e:
            rospy.logerr("Navigator: 任务 %s 失败：%s", task, str(e))
            result = "failure|" + str(e).replace("|", "/")

        if rospy.is_shutdown():
            break
        try:
            submit_result(result)
        except rospy.ServiceException as e:
            rospy.logerr("Navigator: 提交结果失败：%s", str(e))


if __name__ == "__main__":
    try:
        run()
    except rospy.ROSInterruptException:
        pass
    except (RuntimeError, ValueError, rospy.ROSException) as e:
        rospy.logerr("Navigator: %s", str(e))
