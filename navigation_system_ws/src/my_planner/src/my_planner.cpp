#include "my_planner.h"
#include <algorithm>
#include <cmath>
#include <pluginlib/class_list_macros.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

PLUGINLIB_EXPORT_CLASS(my_planner::MyPlanner, nav_core::BaseLocalPlanner)

namespace my_planner
{

    MyPlanner::MyPlanner() 
    {
        setlocale(LC_ALL, "");
    }

    MyPlanner::~MyPlanner()
    {
    }

    void MyPlanner::loadParameters(const ros::NodeHandle &nh_planner)
    {
        // 路径跟踪相关参数统一注入 tracking_config_，再交给 PathTracker 使用。
        nh_planner.param("tracking_lookahead_dist", tracking_config_.lookahead_dist, 0.8f);
        nh_planner.param("tracking_linear_gain", tracking_config_.linear_pid_kp, 4.2f);
        nh_planner.param("linear_pid_ki", tracking_config_.linear_pid_ki, 0.0f);
        nh_planner.param("linear_pid_kd", tracking_config_.linear_pid_kd, 0.0f);
        nh_planner.param("max_vel_x", tracking_config_.max_vel_x, 1.0f);
        nh_planner.param("max_vel_theta", tracking_config_.max_vel_theta, 1.0f);
        nh_planner.param("pid_kp", tracking_config_.pid_kp, 1.4f);
        nh_planner.param("pid_ki", tracking_config_.pid_ki, 0.0f);
        nh_planner.param("pid_kd", tracking_config_.pid_kd, 1.1f);
        nh_planner.param("rotate_in_place_angle_threshold",
                         tracking_config_.rotate_in_place_angle_threshold, 0.4f);
        nh_planner.param("near_goal_dist", near_goal_dist_, 1.0f);
        nh_planner.param("goal_dist_tolerance", goal_dist_tolerance_, 0.15f);
        nh_planner.param("goal_yaw_tolerance", goal_yaw_tolerance_, 0.12f);
        nh_planner.param("near_goal_max_vel_x", near_goal_max_vel_x_, 0.2f);
        nh_planner.param("yaw_align_gain", yaw_align_gain_, 1.5f);
    }

    void MyPlanner::resetControllerState()//重置
    {
        // 每次收到新路径时，都从初始跟踪状态重新开始。
        target_index_ = 0;
        goal_reached_ = false;
        planner_state_ = PlannerState::TRACKING;
        linear_pid_.max_out = tracking_config_.max_vel_x;
        PID_clear(&linear_pid_);
        PID_clear(&angular_pid_);
        PID_clear(&yaw_align_pid_);
    }

    void MyPlanner::resetCommand(geometry_msgs::Twist &cmd_vel) const //速度停止
    {
        cmd_vel.linear.x = 0.0;
        cmd_vel.linear.y = 0.0;
        cmd_vel.angular.z = 0.0;
    }
    
    //将输入位姿转化到机器人坐标系输出
    bool MyPlanner::transformPoseToRobotFrame(const geometry_msgs::PoseStamped &input_pose,
                                              geometry_msgs::PoseStamped &output_pose,
                                              const char *failure_log) const
    {
        // 统一把路径点或终点位姿变换到机器人坐标系，减少主流程里的重复 TF 代码。
        geometry_msgs::PoseStamped stamped_pose = input_pose;
        stamped_pose.header.stamp = ros::Time(0);
        try
        {
            tf_buffer_->transform(stamped_pose, output_pose, w_robot_base_frame_id);
            return true;
        }
        catch (tf2::TransformException &ex)
        {
            ROS_WARN_THROTTLE(1.0, "%s: %s", failure_log, ex.what());
            return false;
        }
    }

    //构建局部路径段 把全局路径转换成“机器人视角下的局部路径”
    bool MyPlanner::buildLocalPlanSegment(std::vector<geometry_msgs::PoseStamped> &local_plan) const
    {
        local_plan.clear();
        local_plan.reserve(w_global_plan.size() - target_index_); //预分配内存

        // 只从当前跟踪索引开始截取局部路径，避免每次都从全局路径起点重复处理。
        for (int i = target_index_; i < w_global_plan.size(); ++i)
        {
            geometry_msgs::PoseStamped pose_base;
            if (!transformPoseToRobotFrame(w_global_plan[i], pose_base, "路径点位姿变换失败"))
            {
                return false;
            }
            local_plan.push_back(pose_base);
        }

        return !local_plan.empty();
    }

    void MyPlanner::updatePlannerState(float goal_dist)
    {
        // 状态机状态切换
        if (planner_state_ == PlannerState::TRACKING && goal_dist < near_goal_dist_)
        {
            planner_state_ = PlannerState::NEAR_GOAL;
            linear_pid_.max_out = near_goal_max_vel_x_;
            PID_clear(&linear_pid_);
            PID_clear(&angular_pid_);
            PID_clear(&yaw_align_pid_);
        }

        if (planner_state_ == PlannerState::NEAR_GOAL && goal_dist < goal_dist_tolerance_)
        {
            planner_state_ = PlannerState::ALIGN_YAW;
            PID_clear(&linear_pid_);
            PID_clear(&angular_pid_);
            PID_clear(&yaw_align_pid_);
        }
    }

    //状态机任务
    bool MyPlanner::handleGoalState(const geometry_msgs::PoseStamped &pose_final,
                                    float goal_yaw,
                                    geometry_msgs::Twist &cmd_vel)
    {
        switch (planner_state_)
        {
            case PlannerState::TRACKING:  //正常路径
                return false;

            case PlannerState::NEAR_GOAL:// 接近终点后，直接朝最终目标低速逼近，同时保留横向误差修正。
            {
                const float heading_error = std::atan2(
                    pose_final.pose.position.y, pose_final.pose.position.x);

                cmd_vel.angular.z = PID_Calc(&angular_pid_, 0.0f, heading_error);

                if (std::fabs(heading_error) > tracking_config_.rotate_in_place_angle_threshold)
                {
                    PID_clear(&linear_pid_);
                    cmd_vel.linear.x = 0.0;
                }
                else
                {
                    cmd_vel.linear.x = PID_Calc(
                        &linear_pid_,
                        0.0f,
                        pose_final.pose.position.x);
                }
                return true;
            }

            case PlannerState::ALIGN_YAW: // 位置已经满足要求后，只保留角速度控制来完成最终姿态对齐。
            
                if (std::fabs(goal_yaw) < goal_yaw_tolerance_)
                {
                    planner_state_ = PlannerState::ARRIVED;
                    ROS_WARN("到达终点并完成朝向调整！");
                    stopRobot(cmd_vel);
                    return true;
                }

                cmd_vel.angular.z = PID_Calc(&yaw_align_pid_, 0.0f, goal_yaw);
                return true;

            case PlannerState::ARRIVED:
                goal_reached_ = true; //反馈目标到达
                stopRobot(cmd_vel);
                return true;
        }

        return false;
    }

    /** 
 *  @fn      bool MyPlanner::selectTrackingTarget(const std::vector<geometry_msgs::PoseStamped> &local_plan,
 *                                                geometry_msgs::PoseStamped &target_pose,
 *                                                int &selected_global_index) const
 *  @brief   该函数用于从局部路径 `local_plan` 中选择一个合适的目标点，作为机器人的跟踪目标。
 *           选择目标点的条件是目标点与机器人之间的距离必须大于前视距离 `lookahead_dist`。 
 *           如果所有局部路径点都太近，则选择最后一个路径点作为目标点。
 *  @param [in]  local_plan  局部路径点集合，每个路径点包含位置和朝向信息。
 *  @param [out] target_pose  选中的目标点，函数返回时会更新该变量。
 *  @param [out] selected_global_index  选中目标点在全局路径中的索引，函数返回时会更新该变量。
 *  @return  如果成功选择目标点，返回 `true`；如果局部路径为空，返回 `false`。
 *           如果所有路径点都很近，则选择最后一个路径点作为目标，并返回 `true`。
 */
    bool MyPlanner::selectTrackingTarget(const std::vector<geometry_msgs::PoseStamped> &local_plan,
                                         geometry_msgs::PoseStamped &target_pose,
                                         int &selected_global_index) const
    {
        if (local_plan.empty())//如果路径为空
        {
            return false;
        }

        // 选择第一个满足前视距离要求的点作为临时目标点。
        for (std::size_t i = 0; i < local_plan.size(); ++i)
        {
            const geometry_msgs::PoseStamped &pose_base = local_plan[i];
            const float dist = std::sqrt(
                pose_base.pose.position.x * pose_base.pose.position.x + 
                pose_base.pose.position.y * pose_base.pose.position.y);

            if (dist > tracking_config_.lookahead_dist)
            {
                target_pose = pose_base;
                selected_global_index = target_index_ + static_cast<int>(i);
                return true;
            }
        }

        // 如果局部路径都很近，则退化为跟踪最后一个点。
        target_pose = local_plan.back();
        selected_global_index = target_index_ + static_cast<int>(local_plan.size()) - 1;
        return true;
    }

    void MyPlanner::computeTrackingCommand(const geometry_msgs::PoseStamped &target_pose,
                                           geometry_msgs::Twist &cmd_vel)
    {
        const fp32 heading_error = std::atan2(
            target_pose.pose.position.y,
            target_pose.pose.position.x);

        cmd_vel.angular.z = PID_Calc(&angular_pid_, 0.0f, heading_error);

        if (std::fabs(heading_error) > tracking_config_.rotate_in_place_angle_threshold)
        {
            PID_clear(&linear_pid_);
            cmd_vel.linear.x = 0.0;
            return;
        }

        cmd_vel.linear.x = PID_Calc(&linear_pid_, 0.0f, target_pose.pose.position.x);
    }

    void MyPlanner::stopRobot(geometry_msgs::Twist &cmd_vel) const
    {
        resetCommand(cmd_vel);
    }

    // 设置局部规划器的初始状态，加载所需的参数
    void MyPlanner::initialize(std::string name, tf2_ros::Buffer *tf, costmap_2d::Costmap2DROS *costmap_ros)
    {
        if (!w_bInitialized)
        {
            // 保存 move_base 传入的代价地图对象，这里只借用不持有其生命周期。
            w_costmap_ros = costmap_ros;
            w_costmap = w_costmap_ros->getCostmap();
            tf_buffer_ = tf;

            // 读取全局坐标系与局部坐标系
            w_global_frame_id = w_costmap_ros->getGlobalFrameID();
            w_robot_base_frame_id = w_costmap_ros->getBaseFrameID();

            // 先加载参数，再同步给路径跟踪模块。
            ros::NodeHandle nh_planner("~/" + name); //创建私有命名空间
            loadParameters(nh_planner);
            const fp32 linear_pid_gain[3] = {
                tracking_config_.linear_pid_kp,
                tracking_config_.linear_pid_ki,
                tracking_config_.linear_pid_kd};
            const fp32 pid_gain[3] = {
                tracking_config_.pid_kp,
                tracking_config_.pid_ki,
                tracking_config_.pid_kd};
            const fp32 yaw_align_pid_gain[3] = {
                yaw_align_gain_,
                0.0f,
                0.0f};

            PID_init(
                &linear_pid_,
                PID_POSITION,
                linear_pid_gain,
                tracking_config_.max_vel_x,
                tracking_config_.max_vel_x);
            PID_init(
                &angular_pid_,
                PID_POSITION,
                pid_gain,
                tracking_config_.max_vel_theta,
                tracking_config_.max_vel_theta);
            PID_init(
                &yaw_align_pid_,
                PID_POSITION,
                yaw_align_pid_gain,
                tracking_config_.max_vel_theta,
                tracking_config_.max_vel_theta);

            w_bInitialized = true;
            ROS_INFO("局部规划器插件初始化成功");
        }
        else
        {
            ROS_WARN("局部规划器插件重复初始化");
        }
    }

    // 为局部规划器提供全局路径。
    bool MyPlanner::setPlan(const std::vector<geometry_msgs::PoseStamped> &plan)
    {
        w_global_plan = plan;
        resetControllerState();
        return true;
    }

    // 根据当前的机器人状态、目标位置、传感器数据和代价地图，计算出机器人应该如何移动（即生成速度指令）
    bool MyPlanner::computeVelocityCommands(geometry_msgs::Twist &cmd_vel)
    {
        // 速度清零，避免异常分支遗留上周期速度。
        resetCommand(cmd_vel);

        if (!w_bInitialized)
        {
            ROS_ERROR("局部规划器尚未初始化");
            return false;
        }

        if (w_global_plan.empty())
        {
            ROS_WARN_THROTTLE(1.0, "全局路径为空，无法计算速度。");
            return false;
        }

        // 先处理终点相关位姿，因为状态机切换依赖终点距离和终点朝向。
        geometry_msgs::PoseStamped pose_final;
        if (!transformPoseToRobotFrame(w_global_plan[w_global_plan.size() - 1], pose_final, "终点位姿变换失败"))
        {
            return false;
        }

        const fp32 goal_x = pose_final.pose.position.x;
        const fp32 goal_y = pose_final.pose.position.y;
        const fp32 goal_dist = std::sqrt(goal_x * goal_x + goal_y * goal_y); //算出距离终点距离
        const fp32 goal_yaw = tf2::getYaw(pose_final.pose.orientation); //提取终点的偏航角
        
        updatePlannerState(goal_dist);// 先根据终点距离更新状态机状态


        if (handleGoalState(pose_final, goal_yaw, cmd_vel)) //处理状态机状态
        {
            return true;
        }

        // 普通跟踪阶段先构造局部路径，再交给 PathTracker 选点和输出速度。
        std::vector<geometry_msgs::PoseStamped> local_plan_segment;
        if (!buildLocalPlanSegment(local_plan_segment))
        {
            return false;
        }

        geometry_msgs::PoseStamped target_pose;
        int selected_index = target_index_;
        if (!selectTrackingTarget(local_plan_segment, target_pose, selected_index))
        {
            ROS_WARN_THROTTLE(1.0, "无法选择有效的局部跟踪目标点。");
            return false;
        }
        target_index_ = selected_index;
   
        const float dist = std::sqrt(target_pose.pose.position.x * target_pose.pose.position.x + 
                                    target_pose.pose.position.y * target_pose.pose.position.y);

        ROS_WARN_THROTTLE(0.5, "选择第 %d 个路径点作为临时目标，距离=%.2f", target_index_, dist);
        computeTrackingCommand(target_pose, cmd_vel);

        return true;
    }
    // 检查局部规划器是否已经到达目标点
    bool MyPlanner::isGoalReached()
    {
        return goal_reached_;
    }

} // namespace my_planner
