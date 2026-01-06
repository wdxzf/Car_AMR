#include <agv_local_planner.h>
#include <pluginlib/class_list_macros.h>

#include <opencv2/highgui/highgui.hpp>
#include <opencv2/imgproc/imgproc.hpp>

#include <tf/tf.h>
#include <tf/transform_datatypes.h>

// 导出插件
PLUGINLIB_EXPORT_CLASS(agv_local_planner::AgvLocalPlanner, nav_core::BaseLocalPlanner)

namespace agv_local_planner
{

  AgvLocalPlanner::AgvLocalPlanner()
  {
    setlocale(LC_ALL, "");
    tf_listener_ = nullptr;      // TF 监听器
    costmap_ros_ = nullptr;      // 代价地图句柄

    target_index_ = 0;           // 前瞻索引
    pose_adjusting_ = false;     // 最终姿态调整标志
    goal_reached_ = false;       // 是否到达目标
  }

  AgvLocalPlanner::~AgvLocalPlanner()
  {
    if (tf_listener_)            // 释放 TF 监听器
      delete tf_listener_;
  }

  void AgvLocalPlanner::initialize(std::string name, tf2_ros::Buffer *tf, costmap_2d::Costmap2DROS *costmap_ros)
  {
    ROS_WARN("本地规划器初始化！");
    tf_listener_ = new tf::TransformListener();   // 创建 TF 监听器
    costmap_ros_ = costmap_ros;                   // 保存代价地图
  }

  bool AgvLocalPlanner::setPlan(const std::vector<geometry_msgs::PoseStamped> &plan)
  {
    target_index_ = 0;            // 重置路径索引
    global_plan_ = plan;          // 保存全局路径
    pose_adjusting_ = false;      // 还没进入姿态调整
    goal_reached_ = false;        // 还没到目标
    return true;
  }

  bool AgvLocalPlanner::computeVelocityCommands(geometry_msgs::Twist &cmd_vel)
  {
    // ------- 代价地图 -------
    costmap_2d::Costmap2D *costmap = costmap_ros_->getCostmap();  // 地图对象
    unsigned char *map_data = costmap->getCharMap();              // 地图数据
    unsigned int size_x = costmap->getSizeInCellsX();             // 地图宽度
    unsigned int size_y = costmap->getSizeInCellsY();             // 地图高度

    cv::Mat map_image(size_y, size_x, CV_8UC3, cv::Scalar(128, 128, 128));  // 地图图像

    // 绘制代价地图
    for (unsigned int y = 0; y < size_y; y++)
    {
      for (unsigned int x = 0; x < size_x; x++)
      {
        int map_index = y * size_x + x;               // 索引
        unsigned char cost = map_data[map_index];     // 代价值
        cv::Vec3b &pixel = map_image.at<cv::Vec3b>(map_index); // 像素

        if (cost == 0) pixel = cv::Vec3b(128, 128, 128);        // 空地
        else if (cost == 254) pixel = cv::Vec3b(0, 0, 0);       // 障碍
        else if (cost == 253) pixel = cv::Vec3b(255, 255, 0);   // 禁行
        else pixel = cv::Vec3b(255 - cost, 0, cost);            // 代价渐变
      }
    }

    // ------- 绘制路径点 -------
    for (int i = 0; i < global_plan_.size(); i++)
    {
      geometry_msgs::PoseStamped pose_odom;
      global_plan_[i].header.stamp = ros::Time(0);
      tf_listener_->transformPose("odom", global_plan_[i], pose_odom);   // 转到 odom

      double origin_x = costmap->getOriginX();
      double origin_y = costmap->getOriginY();
      int x = (pose_odom.pose.position.x - origin_x) / costmap->getResolution();
      int y = (pose_odom.pose.position.y - origin_y) / costmap->getResolution();

      cv::circle(map_image, cv::Point(x, y), 0, cv::Scalar(255, 0, 255));  // 点

      // 前方10个点检查障碍
      if (i >= target_index_ && i < target_index_ + 10)
      {
        cv::circle(map_image, cv::Point(x, y), 0, cv::Scalar(0, 255, 255)); // 前瞻点标色
        int map_index = y * size_x + x;
        unsigned char cost = map_data[map_index];
        if (cost >= 253) return false;  // 障碍/禁行 → 返回失败
      }
    }

    // ------- 机器人中心 -------
    map_image.at<cv::Vec3b>(size_y / 2, size_x / 2) = cv::Vec3b(0, 255, 0); // 机器人位置

    // 翻转图像用于显示
    cv::Mat flipped(size_x, size_y, CV_8UC3);
    for (unsigned int y = 0; y < size_y; y++)
      for (unsigned int x = 0; x < size_x; x++)
        flipped.at<cv::Vec3b>(size_x - 1 - x, size_y - 1 - y) =
            map_image.at<cv::Vec3b>(y, x);

    map_image = flipped;

    cv::namedWindow("Map");
    cv::resize(map_image, map_image, cv::Size(size_y * 5, size_x * 5), 0, 0, cv::INTER_NEAREST);
    cv::imshow("Map", map_image);

    // ------- 终点姿态调整 -------
    int final_index = global_plan_.size() - 1;                     // 最终点
    geometry_msgs::PoseStamped pose_final;

    global_plan_[final_index].header.stamp = ros::Time(0);
    tf_listener_->transformPose("base_link", global_plan_[final_index], pose_final); // 转 base_link

    if (!pose_adjusting_)                      // 是否接近目标点
    {
      double dx = pose_final.pose.position.x;
      double dy = pose_final.pose.position.y;
      if (sqrt(dx * dx + dy * dy) < 0.05)      // 距离阈值
        pose_adjusting_ = true;
    }

    if (pose_adjusting_)                       // 最终姿态对齐
    {
      double yaw = tf::getYaw(pose_final.pose.orientation);
      cmd_vel.linear.x = pose_final.pose.position.x * 1.5;  // 靠近
      cmd_vel.angular.z = yaw * 0.5;                        // 调角度

      if (fabs(yaw) < 0.1)                   // 姿态完成
      {
        goal_reached_ = true;                // 完成
        cmd_vel.linear.x = 0;
        cmd_vel.angular.z = 0;
      }
      return true;
    }

    // ------- 前瞻点 -------
    geometry_msgs::PoseStamped target_pose;

    for (int i = target_index_; i < global_plan_.size(); i++)
    {
      geometry_msgs::PoseStamped pose_base;
      global_plan_[i].header.stamp = ros::Time(0);
      tf_listener_->transformPose("base_link", global_plan_[i], pose_base); // 转 base_link

      double dist = hypot(pose_base.pose.position.x, pose_base.pose.position.y);
      if (dist > 0.2)                 // 前瞻距离
      {
        target_pose = pose_base;
        target_index_ = i;            // 更新索引
        break;
      }

      if (i == global_plan_.size() - 1)  // 最后一个点
        target_pose = pose_base;
    }

    cmd_vel.linear.x = target_pose.pose.position.x * 1.5;   // 跟踪
    cmd_vel.angular.z = target_pose.pose.position.y * 5.0;

    // ------- 局部坐标系可视化 -------
    cv::Mat plan_image(600, 600, CV_8UC3, cv::Scalar(0, 0, 0));

    for (int i = 0; i < global_plan_.size(); i++)
    {
      geometry_msgs::PoseStamped pose_base;
      global_plan_[i].header.stamp = ros::Time(0);
      tf_listener_->transformPose("base_link", global_plan_[i], pose_base);

      int px = 300 - pose_base.pose.position.y * 100; // 图像 x
      int py = 300 - pose_base.pose.position.x * 100; // 图像 y
      cv::circle(plan_image, cv::Point(px, py), 1, cv::Scalar(255, 0, 255));
    }

    cv::circle(plan_image, cv::Point(300, 300), 15, cv::Scalar(0, 255, 0));  // 机器人
    cv::line(plan_image, cv::Point(65, 300), cv::Point(510, 300), cv::Scalar(0, 255, 0), 1);
    cv::line(plan_image, cv::Point(300, 45), cv::Point(300, 555), cv::Scalar(0, 255, 0), 1);

    cv::waitKey(1);   // 刷新窗口
    return true;
  }

  bool AgvLocalPlanner::isGoalReached()
  {
    return goal_reached_;  // 返回是否到达终点
  }

} // namespace
