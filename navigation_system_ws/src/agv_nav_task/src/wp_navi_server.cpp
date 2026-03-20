#include <ros/ros.h>
#include <std_msgs/String.h>
#include <move_base_msgs/MoveBaseAction.h>                          // move_base action 定义
#include <actionlib/client/simple_action_client.h>                 // actionlib 客户端
#include <tf/transform_listener.h>
#include <visualization_msgs/Marker.h>
#include <waterplus_map_tools/Waypoint.h>
#include <waterplus_map_tools/GetWaypointByName.h>                 // 航点名→航点位姿 的服务

static bool bNewCmd = false;                                       // 是否收到新的导航命令
ros::ServiceClient cliGetWPName;                                   // “按航点名查询位姿”的服务客户端
static geometry_msgs::Pose wp_pose;                                // 当前要导航的目标位姿
static ros::Publisher result_pub;                                  // 发布导航结果
static std_msgs::String result_msg;                                // 结果消息

typedef actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction> MoveBaseClient; // move_base action 客户端类型

void NaviWaypointCB(const std_msgs::String::ConstPtr &msg)
{
    waterplus_map_tools::GetWaypointByName srvN;                    // 服务请求/响应对象
    srvN.request.name = msg->data;                                  // 请求：航点名称（来自话题 waterplus/navi_waypoint）
    if (cliGetWPName.call(srvN))                                    // 调用服务：航点名→位姿
    {
        wp_pose = srvN.response.pose;                               // 保存航点位姿，后面发给 move_base
        std::string name = srvN.response.name;                      // 返回的航点名（可能是模糊匹配后的全名）
        float x = srvN.response.pose.position.x, y = srvN.response.pose.position.y; // 打印用
        ROS_INFO("Get_wp_name: name = %s (%.2f,%.2f)", name.c_str(), x, y);
    }
    else
    {
        ROS_ERROR("Failed to call service get_waypoint_name");      // 服务调用失败（wp_manager 未启动/服务名不对/无航点等）
    }
    bNewCmd = true;                                                 // 标记：主循环开始执行导航
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "wp_navi_server");                         // 节点：航点导航服务器（航点名→move_base）

    ros::NodeHandle n;
    ros::Subscriber navi_name_sub =
        n.subscribe("waterplus/navi_waypoint", 10, NaviWaypointCB);  // 订阅“航点名称”命令（String）
    result_pub =
        n.advertise<std_msgs::String>("waterplus/navi_result", 10);  // 发布导航结果（done/failure）
    cliGetWPName =
        n.serviceClient<waterplus_map_tools::GetWaypointByName>(
            "waterplus/get_waypoint_name");                          // 创建服务客户端：按名称查询航点位姿

    MoveBaseClient ac("move_base", true);                             // 连接 move_base action server（true=独立线程）
    move_base_msgs::MoveBaseGoal goal;                                // move_base 目标结构

    ros::Rate r(30);                                                  // 主循环 30Hz

    while(ros::ok())
    {
        if(bNewCmd)                                                   // 收到新航点命令后才执行一次导航
        {
            while(!ac.waitForServer(ros::Duration(5.0)))              // 等待 move_base action server 启动
            {
                if(!ros::ok()) break;
                ROS_INFO("Waiting for the move_base action server to come up");
            }

            goal.target_pose.header.frame_id = "map";                 // 目标位姿坐标系（这里固定 map）
            goal.target_pose.header.stamp = ros::Time::now();         // 时间戳
            goal.target_pose.pose = wp_pose;                          // 使用回调里查到的航点位姿
            ac.sendGoal(goal);                                        // 发送导航目标
            ac.waitForResult();                                       // 阻塞等待完成（到达/失败/取消等）

            if(ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED) // 判断导航是否成功
            {
                ROS_INFO("Arrived at WayPoint !");
                result_msg.data = "done";                             // 成功：done
            }
            else
            {
                ROS_WARN("Failed to get to WayPoint ...");
                result_msg.data = "failure";                          // 失败：failure
            }
            result_pub.publish(result_msg);                           // 发布结果给上层节点（例如 demo_map_tool_multi）
            bNewCmd = false;                                          // 清除标志，等待下一条航点命令
        }

        ros::spinOnce();                                              // 处理订阅回调
        r.sleep();                                                    // 控制循环频率
    }

    return 0;
}
