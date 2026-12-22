#include <ros/ros.h>
#include <ros/console.h>
#include <boost/algorithm/string.hpp>
#include <std_msgs/String.h>
#include <tav_lib/Simple.h>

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
const constexpr int STATE_COUNT = 10;

// SimpleRequest.code
enum Code {
    GOD         = 0,
    SCHEDULER   = 0,
    NAVIGATOR   = 1,
    RECOGNIZER  = 2,
    BROADCASTER = 3
};

// 买办政府
ros::NodeHandle pnh("~");
// 状态机服务端
ros::ServiceServer sched_server;
// 任务发布者
ros::Publisher task_pub;
// 状态
State global_state;

// 服务回调函数
void onSubmit(const tav_lib::SimpleRequest &req, tav_lib::SimpleResponse& res) {
    switch (static_cast<int>(req.code))
    {
        case GOD:
            
            break;

        
        default:
            break;
    }
}

// 状态机业务
void stateMachine(State new_state, std::string message) {
    switch(global_state) {
        case State::SILENT:

            break;

    }
}

// 主函数
int main(int argc, char **argv) {
    // 初始化节点
    ros::init(argc, argv, "scheduler");
    // 服务端
    sched_server = pnh.advertiseService<tav_lib::Simple>("submit", onSubmit);
    // 任务发布者
    task_pub = pnh.advertise<std_msgs::String>("task", 16);
    ROS_WARN("");
    // 更新状态
    global_state = State::SILENT;

    // 跑起来
    ros::spin();

    return 0;
}