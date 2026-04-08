#pragma once

#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/Imu.h>
#include <std_msgs/Float32.h>

#include "chassis_comm_pkg/app/chassis_service.h"

namespace chassis_comm_pkg {

// ROS 适配层节点，负责参数读取、话题收发和状态发布。
class ChassisNode {
 public:
  ChassisNode();
  void Spin();

 private:
  static ChassisConfig LoadConfig(ros::NodeHandle* private_nh);

  void CmdVelCallback(const geometry_msgs::Twist& twist);
  void PublishState(const ChassisState& state, const ros::Time& stamp);

  ros::NodeHandle nh_;
  ros::NodeHandle private_nh_;
  ChassisConfig config_;
  ChassisService service_;
  ros::Subscriber cmd_vel_sub_;
  ros::Publisher odom_publisher_;
  ros::Publisher imu_publisher_;
  ros::Publisher voltage_publisher_;
  ros::Time last_state_stamp_;
  int voltage_publish_counter_;
};

}  // namespace chassis_comm_pkg
