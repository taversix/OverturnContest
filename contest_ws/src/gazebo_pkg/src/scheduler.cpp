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

// 状态机服务端、任务发布者
ros::ServiceServer sched_server;
ros::Publisher task_pub;

// 当前状态
State global_state = STATE_SILENT;

// 识别结果（允许同类物品重复出现）
std::vector<std::string> objects;
int total_value = 0;

// 单个观测点最多识别 3 次
constexpr int MAX_RECOGNIZE_ATTEMPTS = 3;
int recognize_attempts = 0;

// YOLO 标签 -> 播报名称、价值
// 根据实际训练集的 classes/names 调整此处
struct Object {
    std::string name;
    int value;
};

const std::map<std::string, Object> object_table = {
    {"watermelon", {"西瓜", 2}}, {"西瓜", {"西瓜", 2}},
    {"apple",      {"苹果", 2}}, {"fruit", {"苹果", 2}}, {"苹果", {"苹果", 2}},
    {"banana",     {"香蕉", 2}}, {"香蕉", {"香蕉", 2}},
    {"pepper",     {"菜椒", 3}}, {"vage",  {"菜椒", 3}}, {"菜椒", {"菜椒", 3}},
    {"tomato",     {"西红柿", 3}}, {"西红柿", {"西红柿", 3}},
    {"potato",     {"土豆", 3}}, {"土豆", {"土豆", 3}},
    {"coke",       {"可乐", 5}}, {"可乐", {"可乐", 5}},
    {"milk",       {"牛奶", 5}}, {"牛奶", {"牛奶", 5}},
    {"cake",       {"蛋糕", 5}}, {"蛋糕", {"蛋糕", 5}}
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
        case STATE_SILENT:
            break;

        case STATE_IDLE:
            ROS_WARN("Scheduler: 等待开始指令");
            break;

        case STATE_CORRIDOR:
            // c1 为完整的出迷宫任务，而非单个 C1 航点
            publishTask("navigator|c1");
            break;

        case STATE_SETTLE1:
            publishTask("navigator|settle1");
            break;

        case STATE_RECOGNIZE1:
            recognize_attempts = 1;
            publishTask("recognizer|start");
            break;

        case STATE_SETTLE2:
            publishTask("navigator|settle2");
            break;

        case STATE_RECOGNIZE2:
            recognize_attempts = 1;
            publishTask("recognizer|start");
            break;

        case STATE_RETURN:
            publishTask("navigator|return");
            break;

        case STATE_BROADCAST:
            // 例：broadcaster|可乐|可乐|香蕉
            publishTask("broadcaster|" + boost::algorithm::join(objects, "|"));
            break;

        case STATE_PARK:
            // 总价为奇数 -> 停车点 1；偶数 -> 停车点 2
            ROS_WARN("Scheduler: 总价 %d 元，前往停车点 %d",
                     total_value, total_value % 2 == 1 ? 1 : 2);
            publishTask(total_value % 2 == 1 ? "navigator|p1" : "navigator|p2");
            break;
    }
}

//# 处理识别失败
void retryRecognition(const std::string &reason) {
    ROS_WARN("Scheduler: 本轮识别失败：%s", reason.c_str());

    if(recognize_attempts < MAX_RECOGNIZE_ATTEMPTS) {
        ++recognize_attempts;
        publishTask("recognizer|start");
    } else {
        ROS_ERROR("Scheduler: 识别次数已用尽，任务终止");
        stateMachine(STATE_IDLE);
    }
}

//# 处理一轮完整的识别结果
void onRecognized(const std::vector<std::string> &data) {
    // success|物品1|物品2 或 success|物品3
    // failure|失败原因
    if(data[0] == "failure") {
        retryRecognition(data.size() > 1 ? data[1] : "识别失败");
        return;
    }

    const size_t expected = global_state == STATE_RECOGNIZE1 ? 2 : 1;
    if(data[0] != "success" || data.size() != expected + 1) {
        retryRecognition("识别物品数量不符合当前观测点的预期");
        return;
    }

    // 先验证这一轮的所有物品，再统一存入结果，避免重试造成重复计数
    std::vector<std::string> recognized;
    int value = 0;
    for(size_t i = 1; i < data.size(); ++i) {
        const std::string label = boost::algorithm::to_lower_copy(
            boost::algorithm::trim_copy(data[i]));
        auto it = object_table.find(label);
        if(it == object_table.end()) {
            retryRecognition("未知的 YOLO 标签：" + data[i]);
            return;
        }
        recognized.push_back(it->second.name);
        value += it->second.value;
    }

    objects.insert(objects.end(), recognized.begin(), recognized.end());
    total_value += value;
    ROS_WARN("Scheduler: 已识别 %s，目前共 %zu 个，%d 元",
             boost::algorithm::join(recognized, " ").c_str(),
             objects.size(), total_value);

    if(global_state == STATE_RECOGNIZE1) {
        stateMachine(STATE_SETTLE2);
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
        res.message = "指令为空";
        return true;
    }

    switch(static_cast<Code>(req.code)) {
        case GOD:
            // 开始一次比赛；只允许在空闲状态下开始
            if(global_state == STATE_IDLE && data[0] == "start") {
                objects.clear();
                total_value = 0;
                recognize_attempts = 0;
                stateMachine(STATE_CORRIDOR);
                res.success = true;
            }
            break;

        case NAVIGATOR:
            // 只有导航状态接受导航器的结果
            if(global_state != STATE_CORRIDOR &&
               global_state != STATE_SETTLE1 &&
               global_state != STATE_SETTLE2 &&
               global_state != STATE_RETURN &&
               global_state != STATE_PARK) {
                break;
            }

            if(data[0] == "failure") {
                ROS_ERROR("Scheduler: 导航失败：%s", req.data.c_str());
                stateMachine(STATE_IDLE);
                res.success = true;
                break;
            }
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

        case RECOGNIZER:
            if(global_state == STATE_RECOGNIZE1 ||
               global_state == STATE_RECOGNIZE2) {
                onRecognized(data);
                res.success = true;
            }
            break;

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
            res.message = "无效的角色 Code";
            break;
    }

    if(res.success) {
        res.message = "已处理";
    } else {
        ROS_WARN("Scheduler: 拒绝消息 code=%d data=%s", req.code, req.data.c_str());
    }

    // ROS 服务成功返回；业务结果由 res.success 表示
    return true;
}

//# 主函数
int main(int argc, char **argv) {
    ros::init(argc, argv, "scheduler");

    // 买办政府（NodeHandle 必须在 ros::init 之后创建）
    ros::NodeHandle pnh("~");

    // 服务端与任务发布者
    task_pub = pnh.advertise<std_msgs::String>("task", 16);
    sched_server = pnh.advertiseService("submit", onSubmit);

    stateMachine(STATE_IDLE);
    ROS_WARN("Scheduler: 已初始化，等待各节点就绪后发送 start");

    // 单线程回调，所有业务在 onSubmit 中顺序执行
    ros::spin();

    return 0;
}
