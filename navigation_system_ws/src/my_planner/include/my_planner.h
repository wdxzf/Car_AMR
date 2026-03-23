#ifndef MY_PLANNER_H_
#define MY_PLANNER_H_

#include <geometry_msgs/PoseStamped.h>
#include <nav_core/base_local_planner.h>
#include <ros/ros.h>
#include <tf2_ros/buffer.h>

#include "pid.h"

namespace my_planner
{
    // 局部规划器的阶段状态机，用于区分普通跟踪、终点减速和最终对姿态。
    enum class PlannerState
    {
        TRACKING,  // 正常路径跟踪阶段：沿全局路径选取临时目标点并输出跟踪速度
        NEAR_GOAL, // 接近终点阶段：不再追踪中间路径点，直接朝最终目标低速靠近
        ALIGN_YAW, // 姿态调整阶段：位置已基本到达，只保留角速度使机器人朝向对正
        ARRIVED    // 到达完成阶段：位置和朝向均满足容差，输出零速度并返回目标完成
    };

    // 路径跟踪参数集合，便于统一加载和管理。
    struct PathTrackerConfig
    {
        double lookahead_dist; // 选取临时目标点时要求的前视距离
        double linear_gain;    // 根据目标点前向距离生成线速度的比例系数
        double max_vel_x;      // 普通跟踪阶段的最大线速度
        double max_vel_theta;  // 普通跟踪阶段的最大角速度
        float  pid_kp;         // 角速度 PID 的比例项
        float  pid_ki;         // 角速度 PID 的积分项
        float  pid_kd;         // 角速度 PID 的微分项
        double rotate_in_place_angle_threshold; // 偏航误差过大时先原地转向
    };

    class MyPlanner : public nav_core::BaseLocalPlanner
    {
    public:
        MyPlanner();
        ~MyPlanner();

        void initialize(std::string name, tf2_ros::Buffer *tf, costmap_2d::Costmap2DROS *costmap_ros);
        bool setPlan(const std::vector<geometry_msgs::PoseStamped> &plan);
        bool computeVelocityCommands(geometry_msgs::Twist &cmd_vel);
        bool isGoalReached();

    private:
        // 参数和基础状态管理。
        void loadParameters(const ros::NodeHandle &nh_planner);
        void resetControllerState();
        void resetCommand(geometry_msgs::Twist &cmd_vel) const;

        // 坐标和状态处理。
        bool transformPoseToRobotFrame(const geometry_msgs::PoseStamped &input_pose,
                                       geometry_msgs::PoseStamped &output_pose,
                                       const char *failure_log) const;
        bool buildLocalPlanSegment(std::vector<geometry_msgs::PoseStamped> &local_plan) const;
        void updatePlannerState(double goal_dist);
        bool handleGoalState(const geometry_msgs::PoseStamped &pose_final,
                             double goal_yaw,
                             geometry_msgs::Twist &cmd_vel);
        bool selectTrackingTarget(const std::vector<geometry_msgs::PoseStamped> &local_plan,
                                  geometry_msgs::PoseStamped &target_pose,
                                  int &selected_global_index) const;
        void computeTrackingCommand(const geometry_msgs::PoseStamped &target_pose,
                                    geometry_msgs::Twist &cmd_vel);
        double computeTrackingAngularVelocity(double lateral_error);
        double maxTrackingAngularVelocity() const;
        void stopRobot(geometry_msgs::Twist &cmd_vel) const;

        bool w_bInitialized;
        std::string w_global_frame_id;     // 代价地图的全局坐标系
        std::string w_robot_base_frame_id; // 机器人基座坐标系 代价地图的局部坐标系

        // 这两个对象由 move_base 外部创建，这里只保存借用指针，不负责释放。
        costmap_2d::Costmap2DROS *w_costmap_ros;
        costmap_2d::Costmap2D *w_costmap; // 代价地图

        // 直接借用 move_base 注入的 tf2 Buffer，不再在插件内部重复创建监听器。
        tf2_ros::Buffer *tf_buffer_;
        PidTypeDef angular_pid_;

        std::vector<geometry_msgs::PoseStamped> w_global_plan; // 全局路径
        int target_index_;                                     // 路径索引
        bool goal_reached_;
        PlannerState planner_state_;

        // 路径跟踪控制器相关参数，由 PathTracker 实际消费。
        PathTrackerConfig tracking_config_;

        // 终点状态机相关参数。
        double near_goal_dist_;
        double goal_dist_tolerance_;
        double goal_yaw_tolerance_;
        double near_goal_linear_gain_;
        double near_goal_max_vel_x_;
        double yaw_align_gain_;
    };
} // namespace my_planner

#endif // MY_PLANNER_H_
