#ifndef AGV_LOCAL_PLANNER_H
#define AGV_LOCAL_PLANNER_H

#include <ros/ros.h>
#include <nav_core/base_local_planner.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>

#include <tf/transform_listener.h>
#include <costmap_2d/costmap_2d_ros.h>

namespace agv_local_planner
{

class AgvLocalPlanner : public nav_core::BaseLocalPlanner
{
public:
    AgvLocalPlanner();
    ~AgvLocalPlanner();

    void initialize(std::string name,
                    tf2_ros::Buffer *tf,
                    costmap_2d::Costmap2DROS *costmap_ros);   // 初始化

    bool setPlan(const std::vector<geometry_msgs::PoseStamped> &plan);  // 设置全局路径

    bool computeVelocityCommands(geometry_msgs::Twist &cmd_vel);        // 计算速度

    bool isGoalReached();                                               // 是否到达目标

private:
    tf::TransformListener *tf_listener_;        // TF 变换
    costmap_2d::Costmap2DROS *costmap_ros_;     // 代价地图

    std::vector<geometry_msgs::PoseStamped> global_plan_;  // 全局路径
    int target_index_;                                     // 前瞻点索引
    bool pose_adjusting_;                                  // 最终姿态调整中
    bool goal_reached_;                                    // 是否到达终点
};

} // namespace agv_local_planner

#endif
