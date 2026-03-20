/*********************************************************************
* Software License Agreement (BSD License)
*********************************************************************/
/* @author Zhang Wanjie */

#include <ros/ros.h>
#include <std_msgs/String.h>
#include <waterplus_map_tools/GetNumOfWaypoints.h>      // 获取航点数量服务
#include <waterplus_map_tools/GetWaypointByIndex.h>     // 根据索引获取航点服务

#include <deque>
#include <string>

static std::deque<std::string> wp_queue;   // 航点名称队列
static ros::Publisher nav_pub;             // 航点导航发布器
static bool waiting_result = false;        // 是否正在等待导航结果

void NavResultCallback(const std_msgs::String &msg)
{
    ROS_WARN("[NavResultCallback] %s", msg.data.c_str()); // 打印导航结果
    if (waiting_result)
    {
        waiting_result = false;                           // 收到结果，允许下一个航点
    }
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "demo_map_tool_multi");         // 初始化 ROS 节点

    ros::NodeHandle nh;                                   // 创建节点句柄
    nav_pub = nh.advertise<std_msgs::String>(
        "/waterplus/navi_waypoint", 10);                  // 发布航点名称
    ros::Subscriber res_sub =
        nh.subscribe("/waterplus/navi_result", 10,
                     NavResultCallback);                  // 订阅导航结果

    ros::ServiceClient cliGetNum =
        nh.serviceClient<waterplus_map_tools::GetNumOfWaypoints>(
            "waterplus/get_num_waypoint");                // 获取航点数量客户端

    ros::ServiceClient cliGetIdx =
        nh.serviceClient<waterplus_map_tools::GetWaypointByIndex>(
            "waterplus/get_waypoint_index");              // 获取航点名称客户端

    ros::service::waitForService(
        "waterplus/get_num_waypoint");                    // 等待航点数量服务上线
    ros::service::waitForService(
        "waterplus/get_waypoint_index");                  // 等待航点索引服务上线

    waterplus_map_tools::GetNumOfWaypoints srvNum;        // 航点数量服务对象
    if (!cliGetNum.call(srvNum))                          // 调用服务
    {
        ROS_ERROR("Failed to call service get_num_waypoint");
        return 1;
    }

    waterplus_map_tools::GetWaypointByIndex srvIdx;       // 按索引查询航点
    for (int i = 0; i < static_cast<int>(srvNum.response.num); ++i)
    {
        srvIdx.request.index = i;                         // 设置航点索引
        if (cliGetIdx.call(srvIdx))                       // 调用服务
        {
            wp_queue.push_back(srvIdx.response.name);     // 加入航点队列
            ROS_INFO("Queue waypoint: %s",
                     srvIdx.response.name.c_str());
        }
        else
        {
            ROS_ERROR("Failed to call service get_waypoint_index");
        }
    }

    ros::Rate r(2.0);                                     // 主循环频率 2Hz
    while (ros::ok())
    {
        if (!waiting_result && !wp_queue.empty())         // 未在导航且队列非空
        {
            std_msgs::String nav_msg;
            nav_msg.data = wp_queue.front();              // 取队首航点
            wp_queue.pop_front();                          // 删除队首
            nav_pub.publish(nav_msg);                     // 发布导航目标
            waiting_result = true;                        // 进入等待状态
            ROS_INFO("Go to waypoint: %s",
                     nav_msg.data.c_str());
        }

        ros::spinOnce();                                  // 处理回调
        r.sleep();                                        // 控制循环频率
    }

    return 0;
}
