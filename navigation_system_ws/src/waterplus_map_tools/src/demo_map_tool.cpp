#include <ros/ros.h>
#include <std_msgs/String.h>

// 订阅回调函数：接收导航结果消息
void NavResultCallback(const std_msgs::String &msg)
{
    // 打印接收到的导航结果
    ROS_WARN("[NavResultCallback] %s", msg.data.c_str());
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "demo_map_tool");// 初始化 ROS 节点，节点名称为 demo_map_tool

    ros::NodeHandle n;

    // 创建一个发布者，发布消息到 /waterplus/navi_waypoint 话题
    ros::Publisher nav_pub = n.advertise<std_msgs::String>("/waterplus/navi_waypoint", 10);

    // 创建一个订阅者，订阅 /waterplus/navi_result 话题，接收到消息后调用 NavResultCallback 回调函数
    ros::Subscriber res_sub = n.subscribe("/waterplus/navi_result", 10, NavResultCallback);

    ros::Rate wait_rate(10);// 设置循环频率为 10Hz

    // 在发布消息之前，等待直到至少有一个订阅者
    while (ros::ok() && nav_pub.getNumSubscribers() == 0)
    {
        
        ros::spinOnce();// 处理回调函数，检查订阅者是否已连接
        wait_rate.sleep();// 睡眠，等待下一次循环
    }
    
    // 创建一个字符串消息并赋值为 "1"，表示第一个航点
    std_msgs::String nav_msg;
    nav_msg.data = "1";

    // 输出发布的航点信息
    ROS_INFO("Publish demo waypoint: %s", nav_msg.data.c_str());

    // 发布消息到 /waterplus/navi_waypoint 话题
    nav_pub.publish(nav_msg);

    // 进入消息处理循环
    ros::spin();

    return 0;
}