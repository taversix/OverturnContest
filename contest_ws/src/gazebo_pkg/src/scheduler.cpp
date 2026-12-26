#include <ros/ros.h>
#include <ros/console.h>
#include <boost/algorithm/string.hpp>
#include <std_msgs/String.h>
#include <tav_lib/Simple.h>

#include <string>
#include <vector>
#include <map>

// 状态
enum State {
    STATE_SILENT = 0,
    STATE_IDLE,
    STATE_CORRIDOR,
    STATE_SETTLE1,
    STATE_RECOGNIZE1,
    STATE_SETTLE2,
    STATE_RECOGNIZE2,
    STATE_SETTLE3,
    STATE_RECOGNIZE3,
    STATE_RETURN,
    STATE_BROADCAST,
    STATE_PARK
};
// SimpleRequest.code
enum Code {
    GOD         = 0,
    SCHEDULER   = 0,
    NAVIGATOR   = 1,
    RECOGNIZER  = 2,
    BROADCASTER = 3
};
// YOLO 标签 : 名称、价值
struct Object {
    std::string name;
    int value;
};
// 状态机服务端、任务发布者
ros::ServiceServer sched_server;
ros::Publisher task_pub;
// 当前状态
State global_state = STATE_SILENT;
// 识别结果
std::vector<std::string> objects;
int total_value = 0;
// 单个观测点最多识别 3 次
constexpr int MAX_RECOGNIZE_ATTEMPTS = 3;
int recognize_attempts = 0;
const std::map<std::string, Object> object_table = {
    // 水果
    {"xigua",     {"西瓜", 2}},
    {"pingguo",   {"苹果", 2}},
    {"xiangjiao", {"香蕉", 2}},
    // 蔬菜
    {"caijiao",   {"菜椒", 3}}, 
    {"tomato",    {"西红柿", 3}},
    {"potato",    {"土豆", 3}},
    // 甜品
    {"coke",      {"可乐", 5}},
    {"milk",      {"牛奶", 5}},
    {"cake",      {"蛋糕", 5}}
};

//# 发布任务
void publishTask(const std::string &task) {
    std_msgs::String msg;
    msg.data = task;
    task_pub.publish(msg);
    ROS_WARN("Scheduler: 已发布任务 %s", task.c_str());
}

//# 状态机业务（进入新状态时执行一次）
void stateMachine(State new_state) {
    global_state = new_state;

    switch(new_state) {
        // 静默（默认）
        case STATE_SILENT:
            break;
        // 空闲
        case STATE_IDLE:
            ROS_WARN("Scheduler: 等待开始指令");
            break;
        // 走出迷宫
        case STATE_CORRIDOR:
            // c1 为完整的出迷宫任务，而非单个 C1 航点
            publishTask("navigator|c1");
            break;
        // 去第一个识别点
        case STATE_SETTLE1:
            publishTask("navigator|settle1");
            break;
        // 第一次识别
        case STATE_RECOGNIZE1:
            recognize_attempts = 1;
            publishTask("recognizer|start");
            break;
        // 去第二个识别点
        case STATE_SETTLE2:
            publishTask("navigator|settle2");
            break;
        // 第二次识别
        case STATE_RECOGNIZE2:
            recognize_attempts = 1;
            publishTask("recognizer|start");
            break;
        // 去第三个识别点
        case STATE_SETTLE3:
            publishTask("navigator|settle3");
            break;
        // 第三次识别
        case STATE_RECOGNIZE3:
            recognize_attempts = 1;
            publishTask("recognizer|start");
            break;
        // 返回，去播报区
        case STATE_RETURN:
            publishTask("navigator|return");
            break;
        // 播报
        case STATE_BROADCAST: 
            publishTask("broadcaster|" + boost::algorithm::join(objects, "|"));
            break;
        // 停车
        case STATE_PARK:
            // 总价为奇数 -> 停车点 1；偶数 -> 停车点 2
            ROS_WARN("Scheduler: 总价 %d 元，前往停车点 %d", total_value, total_value % 2 == 1 ? 1 : 2);
            publishTask(total_value % 2 == 1 ? "navigator|p1" : "navigator|p2");
            break;
    }
}

//# 处理识别失败
void retryRecognition(const std::string &reason) {
    ROS_WARN("Scheduler: 本轮识别失败：%s", reason.c_str());
    // 初次识别失败后最多重试 2 次
    if(recognize_attempts < MAX_RECOGNIZE_ATTEMPTS) {
        ++recognize_attempts;
        publishTask("recognizer|start");
    } else {
        ROS_ERROR("Scheduler: 识别次数已用尽，任务终止");
        // 转空闲状态
        stateMachine(STATE_IDLE);
    }
}

//# 处理一轮完整的识别结果
void onRecognized(const std::vector<std::string> &data) {
    // success|物品
    // failure|失败原因
    // 识别失败，输出错误原因，并重试
    if(data[0] == "failure") {
        retryRecognition(data.size() > 1 ? data[1] : "识别失败");
        return;
    }
    // 每个观测点只允许识别一个物品
    if(data[0] != "success" || data.size() != 2) {
        retryRecognition("本轮应识别一个物品");
        return;
    }
    // 检查识别结果是否合法
    if(object_table.count(data[1]) == 0) {
        retryRecognition("未知的 YOLO 标签：" + data[1]);
        return;
    }
    // 保存识别结果
    const auto &object = object_table.at(data[1]);
    objects.push_back(object.name);
    total_value += object.value;
    ROS_WARN("Scheduler: 目前共识别 %zu 个物品，总价值 %d 元", objects.size(), total_value);
    // 转移状态
    if(global_state == STATE_RECOGNIZE1) {
        stateMachine(STATE_SETTLE2);
    } else if(global_state == STATE_RECOGNIZE2) {
        stateMachine(STATE_SETTLE3);
    } else {
        stateMachine(STATE_RETURN);
    }
}

//# 服务回调函数
bool onSubmit(tav_lib::SimpleRequest &req, tav_lib::SimpleResponse &res) {
    res.success = false;
    res.message = "当前状态不接受该指令";

    std::vector<std::string> data;
    boost::split(data, req.data, boost::is_any_of("|"));
    if(data.empty() || data[0].empty()) {
        res.message = "指令为空，无效";
        return true;
    }

    switch(static_cast<Code>(req.code)) {
        // 上帝发送请求
        case GOD:
            // 开始一次比赛；只允许在空闲状态下开始
            if((global_state == STATE_IDLE) && data[0] == "start") {
                // 清理所有物品
                objects.clear();
                // 重置总价
                total_value = 0;
                // 重置识别重试次数
                recognize_attempts = 0;
                // 开始了，IDLE -> CORRIDOR
                stateMachine(STATE_CORRIDOR);
                res.success = true;
            }
            break;
        // Navigator 发送请求
        case NAVIGATOR:
            // 只有导航状态接受导航器的结果
            if((global_state != STATE_CORRIDOR) && (global_state != STATE_SETTLE1) && (global_state != STATE_SETTLE2) && (global_state != STATE_SETTLE3) && (global_state != STATE_RETURN) && (global_state != STATE_PARK)) {
                break;
            }
            // 导航失败
            if(data[0] == "failure") {
                ROS_ERROR("Scheduler: 导航失败：%s", req.data.c_str());
                // 截断，转出到 IDLE
                stateMachine(STATE_IDLE);
                res.success = true;
                break;
            }
            // 导航成功
            if(data[0] != "done") {
                break;
            }

            switch(global_state) {
                case STATE_CORRIDOR:
                    stateMachine(STATE_SETTLE1);
                    break;
                case STATE_SETTLE1:
                    stateMachine(STATE_RECOGNIZE1);
                    break;
                case STATE_SETTLE2:
                    stateMachine(STATE_RECOGNIZE2);
                    break;
                case STATE_SETTLE3:
                    stateMachine(STATE_RECOGNIZE3);
                    break;
                case STATE_RETURN:
                    stateMachine(STATE_BROADCAST);
                    break;
                case STATE_PARK:
                    ROS_WARN("Scheduler: 比赛任务全部完成！");
                    stateMachine(STATE_IDLE);
                    break;
                default:
                    break;
            }
            res.success = true;
            break;
        // Recognizer 发送请求
        case RECOGNIZER:
            if(global_state == STATE_RECOGNIZE1 || global_state == STATE_RECOGNIZE2 || global_state == STATE_RECOGNIZE3) {
                onRecognized(data);
                res.success = true;
            }
            break;
        // Broadcaster 发送请求
        case BROADCASTER:
            if(global_state != STATE_BROADCAST) {
                break;
            }
            if(data[0] == "done") {
                stateMachine(STATE_PARK);
                res.success = true;
            } else if(data[0] == "failure") {
                ROS_ERROR("Scheduler: 播报失败：%s", req.data.c_str());
                stateMachine(STATE_IDLE);
                res.success = true;
            }
            break;
        default:
            res.message = "无效 Code";
            break;
    }

    if(res.success) {
        res.message = "已处理";
    } else {
        ROS_WARN("Scheduler: 拒绝消息 code=%d data=%s", req.code, req.data.c_str());
    }
    
    return true;
}

//# 主函数
int main(int argc, char **argv) {
    setlocale(LC_ALL, "");
    ros::init(argc, argv, "scheduler");
    // 换输出格式
    ros::console::g_formatter.tokens_.clear();
    ros::console::g_formatter.init("${message}");
    // 买办政府
    ros::NodeHandle pnh("~");
    // 任务发布者
    task_pub = pnh.advertise<std_msgs::String>("task", 16);
    // 状态机提交服务端
    sched_server = pnh.advertiseService("submit", onSubmit);
    // 初始化状态机
    stateMachine(STATE_IDLE);
    ROS_WARN("Scheduler: 已初始化，等待各节点就绪后发送 start");
    // 监听
    ros::spin();

    return 0;
}
