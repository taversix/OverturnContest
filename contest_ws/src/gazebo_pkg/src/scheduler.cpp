#include <ros/ros.h>
#include <ros/console.h>
#include <boost/algorithm/string.hpp>
#include <std_msgs/String.h>
#include <tav_lib/Simple.h>

// 状态
enum class State {
    SILENT,
    IDLE,
    CORRIDOR,
    SETTLE1,
    RECOGNIZE1,
    SETTLE2,
    RECOGNIZE2,
    RETURN,
    BROADCAST,
    PARK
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
    ROS_WARN("Scheduler");
    // 更新状态
    global_state = State::SILENT;

    // 跑起来
    ros::spin();

    return 0;
    // 还是写不习惯 OOP
}