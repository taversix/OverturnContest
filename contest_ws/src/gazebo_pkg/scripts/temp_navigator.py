#!/usr/bin/env python3
import math
import time
from queue import Queue, Empty

import rospy
from std_msgs.msg import String
from actionlib_msgs.msg import GoalStatus, GoalID
from move_base_msgs.msg import MoveBaseActionResult
from dynamic_reconfigure.client import Client

SIMPLE, CORRIDOR = 0, 1
POSITION_ONLY, FULL_POSE = 0, 1
MAP_YAW = math.radians(1.7778)

# (目的航点, 这一段的运动模式, 这一段的行进朝向)
# 注意：行进朝向不是目的航点 XML 中的终点朝向。
ROUTE = [
    ("1",  CORRIDOR,   0),
    ("2",  CORRIDOR, -90),
    ("3",  CORRIDOR,   0),
    ("4",  CORRIDOR,  90),
    ("5",  CORRIDOR,   0),
    ("6",  CORRIDOR, -90),
    ("7",  CORRIDOR, 180),
    ("8",  CORRIDOR,  90),
    ("12", SIMPLE,   180),
    ("13", SIMPLE,   -90),
    ("9",  SIMPLE,   180),
]


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def run():
    rospy.init_node("temp_navigator")
    move_base = rospy.get_param("~move_base", "/move_base").rstrip("/")
    planner = rospy.get_param("~planner", move_base + "/TavLocalPlanner")
    success_text = rospy.get_param("~success_text", "done").strip().lower()
    timeout = float(rospy.get_param("~timeout", 45.0))
    start = str(rospy.get_param("~start", "1"))
    # 相对于赛道正交轴的锁头角；MAP_YAW 用于补偿 map 系旋转。
    locked_yaw_deg = float(rospy.get_param("~locked_yaw_deg", 0.0))
    locked_yaw = normalize_angle(math.radians(locked_yaw_deg) + MAP_YAW)
    # 中间航点一律只判断位置；可选在最终航点调整 XML 中的终点姿态。
    final_full_pose = bool(rospy.get_param("~final_full_pose", False))

    events = Queue()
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

    route = ROUTE[[wp for wp, _, _ in ROUTE].index(start):]

    # 新版走廊判定只使用总宽度阈值，不再使用假墙和宽度历史。
    cfg.update_configuration({
        "lookahead_distance": 0.15,
        "detection_distance": 0.05,
        "corridor_width_thres": 0.60,
    })
    active = False
    try:
        for waypoint, mode, heading_deg in route:
            if rospy.is_shutdown():
                break
            course_yaw = normalize_angle(math.radians(heading_deg) + MAP_YAW)
            policy = FULL_POSE if final_full_pose and waypoint == route[-1][0] else POSITION_ONLY
            applied = cfg.update_configuration({
                "motion_mode": mode,
                "goal_policy": policy,
                "course_yaw": course_yaw,
                "target_yaw": locked_yaw,
                "terminal_reach_distance": 0.04,
                "terminal_reach_angular": 0.05,
            })
            if (int(applied["motion_mode"]) != mode or
                    int(applied["goal_policy"]) != policy or
                    abs(normalize_angle(applied["course_yaw"] - course_yaw)) > 0.001 or
                    abs(normalize_angle(applied["target_yaw"] - locked_yaw)) > 0.001):
                raise RuntimeError("运动模式、终点策略或角度参数未正确应用")

            # 丢弃上一段已完成的结果；测试期间只允许本节点发导航目标。
            while True:
                try:
                    events.get_nowait()
                except Empty:
                    break

            if mode == CORRIDOR:
                rospy.loginfo("Navigator: 前往 %s | CORRIDOR | course=%.2f° | lock=%.2f°",
                              waypoint, math.degrees(course_yaw), math.degrees(locked_yaw))
            else:
                rospy.loginfo("Navigator: 前往 %s | SIMPLE", waypoint)
            active = True
            goal_pub.publish(String(data=waypoint))

            # Waterplus 的字符串没有 goal_id，因此额外确认 move_base 成功。
            got_waterplus = got_action = False
            deadline = time.monotonic() + timeout
            while not rospy.is_shutdown() and not (got_waterplus and got_action):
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
                elif value == success_text:
                    got_waterplus = True
                else:
                    raise RuntimeError("航点 %s Waterplus 结果=%s" % (waypoint, value))

            if rospy.is_shutdown():
                break
            active = False
            rospy.loginfo("Navigator: 航点 %s 到达", waypoint)

        if not rospy.is_shutdown():
            rospy.loginfo("Navigator: 已走出迷宫，到达 Exit (9)")
    finally:
        # 只用于单一导航客户的仿真测试；取消尚未完成的导航。
        if active and not rospy.is_shutdown():
            cancel_pub.publish(GoalID())


if __name__ == "__main__":
    try:
        run()
    except rospy.ROSInterruptException:
        pass
    except (RuntimeError, ValueError, rospy.ROSException) as exc:
        rospy.logerr("Navigator: %s", exc)
