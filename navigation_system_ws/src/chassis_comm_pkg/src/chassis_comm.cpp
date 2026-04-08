#include "chassis_comm.h"

#include <cstring>

#include <tf/transform_datatypes.h>

namespace chassis_comm_pkg {
namespace {

// 机器人运动时使用的里程计位姿协方差矩阵
// 协方差顺序: [x, y, z, roll, pitch, yaw]
const double kOdomPoseCovariance[36] = {1e-3, 0, 0, 0, 0, 0,
                                        0, 1e-3, 0, 0, 0, 0,
                                        0, 0, 1e6, 0, 0, 0,
                                        0, 0, 0, 1e6, 0, 0,
                                        0, 0, 0, 0, 1e6, 0,
                                        0, 0, 0, 0, 0, 1e3};

// 机器人静止时使用的位姿协方差矩阵（更高置信度）
const double kOdomPoseCovarianceStill[36] = {1e-9, 0, 1e-9, 0, 0, 0,
                                             0, 1e-3, 1e-9, 0, 0, 0,
                                             0, 0, 1e6, 0, 0, 0,
                                             0, 0, 0, 1e6, 0, 0,
                                             0, 0, 0, 0, 1e6, 0,
                                             0, 0, 0, 0, 0, 1e-9};

// 机器人运动时使用的速度协方差矩阵
const double kOdomTwistCovariance[36] = {1e-3, 0, 0, 0, 0, 0,
                                         0, 1e-3, 0, 0, 0, 0,
                                         0, 0, 1e6, 0, 0, 0,
                                         0, 0, 0, 1e6, 0, 0,
                                         0, 0, 0, 0, 1e6, 0,
                                         0, 0, 0, 0, 0, 1e3};

// 机器人静止时使用的速度协方差矩阵（更高置信度）
const double kOdomTwistCovarianceStill[36] = {1e-9, 0, 0, 0, 0, 0,
                                              0, 1e-3, 1e-9, 0, 0, 0,
                                              0, 0, 1e6, 0, 0, 0,
                                              0, 0, 0, 1e6, 0, 0,
                                              0, 0, 0, 0, 1e6, 0,
                                              0, 0, 0, 0, 0, 1e-9};

}  // namespace

// 从 ROS 私有参数服务器读取底盘节点配置。
ChassisConfig ChassisNode::LoadConfig(ros::NodeHandle* private_nh) {
  ChassisConfig config;
  private_nh->param<std::string>(
      "usart_port_name", config.usart_port_name, config.usart_port_name);
  private_nh->param<int>(
      "serial_baud_rate", config.serial_baud_rate, config.serial_baud_rate);
  private_nh->param<std::string>(
      "odom_frame_id", config.odom_frame_id, config.odom_frame_id);
  private_nh->param<std::string>(
      "robot_frame_id", config.robot_frame_id, config.robot_frame_id);
  private_nh->param<std::string>(
      "gyro_frame_id", config.gyro_frame_id, config.gyro_frame_id);
  private_nh->param<double>(
      "odom_x_scale", config.odom_x_scale, config.odom_x_scale);
  private_nh->param<double>(
      "odom_y_scale", config.odom_y_scale, config.odom_y_scale);
  private_nh->param<double>("odom_z_scale_positive",
                            config.odom_z_scale_positive,
                            config.odom_z_scale_positive);
  private_nh->param<double>("odom_z_scale_negative",
                            config.odom_z_scale_negative,
                            config.odom_z_scale_negative);
  return config;
}

// 初始化 ROS 适配层，包括参数、话题以及底盘服务启动。
ChassisNode::ChassisNode()
    : nh_(),
      private_nh_("~"),
      config_(LoadConfig(&private_nh_)),
      service_(config_),
      cmd_vel_sub_(),
      odom_publisher_(),
      imu_publisher_(),
      voltage_publisher_(),
      last_state_stamp_(),
      voltage_publish_counter_(0) {
  voltage_publisher_ = nh_.advertise<std_msgs::Float32>("PowerVoltage", 10);
  odom_publisher_ = nh_.advertise<nav_msgs::Odometry>("odom", 50);
  imu_publisher_ = nh_.advertise<sensor_msgs::Imu>("chassis/imu", 20);
  cmd_vel_sub_ =
      nh_.subscribe("cmd_vel", 100, &ChassisNode::CmdVelCallback, this);

  if (service_.Start()) {
    ROS_INFO_STREAM("chassis_comm serial port opened");
  } else {
    ROS_ERROR_STREAM(
        "chassis_comm can not open serial port,Please check the serial port "
        "cable!");
  }
}

// 接收上层 cmd_vel，并转成内部命令结构交给服务层处理。
void ChassisNode::CmdVelCallback(const geometry_msgs::Twist& twist) {
  Command command;
  command.linear_x = twist.linear.x;
  command.linear_y = twist.linear.y;
  command.angular_z = twist.angular.z;
  service_.SetCommand(command);
}

// 将内部底盘状态转换为 ROS 的 odom、imu、电压等话题消息。
void ChassisNode::PublishState(const ChassisState& state,
                               const ros::Time& stamp) {
  geometry_msgs::Quaternion odom_quat =
      tf::createQuaternionMsgFromYaw(state.pose_yaw);

  nav_msgs::Odometry odom;
  odom.header.stamp = stamp;
  odom.header.frame_id = config_.odom_frame_id;
  odom.child_frame_id = config_.robot_frame_id;
  odom.pose.pose.position.x = state.pose_x;
  odom.pose.pose.position.y = state.pose_y;
  odom.pose.pose.position.z = state.pose_yaw;
  odom.pose.pose.orientation = odom_quat;
  odom.twist.twist.linear.x = state.linear_x;
  odom.twist.twist.linear.y = state.linear_y;
  odom.twist.twist.angular.z = state.angular_z;

  if (state.linear_x == 0.0 && state.linear_y == 0.0 &&
      state.angular_z == 0.0) {
    std::memcpy(&odom.pose.covariance,
                kOdomPoseCovarianceStill,
                sizeof(kOdomPoseCovarianceStill));
    std::memcpy(&odom.twist.covariance,
                kOdomTwistCovarianceStill,
                sizeof(kOdomTwistCovarianceStill));
  } else {
    std::memcpy(
        &odom.pose.covariance, kOdomPoseCovariance, sizeof(kOdomPoseCovariance));
    std::memcpy(&odom.twist.covariance,
                kOdomTwistCovariance,
                sizeof(kOdomTwistCovariance));
  }
  odom_publisher_.publish(odom);

  sensor_msgs::Imu imu_msg;
  imu_msg.header.stamp = stamp;
  imu_msg.header.frame_id = config_.gyro_frame_id;
  imu_msg.orientation.w = state.orientation_w;
  imu_msg.orientation.x = state.orientation_x;
  imu_msg.orientation.y = state.orientation_y;
  imu_msg.orientation.z = state.orientation_z;
  imu_msg.orientation_covariance[0] = 1e6;
  imu_msg.orientation_covariance[4] = 1e6;
  imu_msg.orientation_covariance[8] = 1e-6;
  imu_msg.angular_velocity.x = state.gyro_x;
  imu_msg.angular_velocity.y = state.gyro_y;
  imu_msg.angular_velocity.z = state.gyro_z;
  imu_msg.angular_velocity_covariance[0] = 1e6;
  imu_msg.angular_velocity_covariance[4] = 1e6;
  imu_msg.angular_velocity_covariance[8] = 1e-6;
  imu_msg.linear_acceleration.x = state.accel_x;
  imu_msg.linear_acceleration.y = state.accel_y;
  imu_msg.linear_acceleration.z = state.accel_z;
  imu_publisher_.publish(imu_msg);

  if (++voltage_publish_counter_ > 10) {
    voltage_publish_counter_ = 0;
    std_msgs::Float32 voltage_msg;
    voltage_msg.data = state.voltage;
    voltage_publisher_.publish(voltage_msg);
  }
}

// 节点主循环：周期读取底盘状态并发布 ROS 话题。
void ChassisNode::Spin() {
  while (ros::ok()) {
    ros::Time now = ros::Time::now();
    double dt =
        last_state_stamp_.isZero() ? 0.0 : (now - last_state_stamp_).toSec();
    if (service_.SpinOnce(dt)) {
      PublishState(service_.state(), now);
      last_state_stamp_ = now;
    }
    ros::spinOnce();
  }
}

}  // namespace chassis_comm_pkg

// ROS 节点入口。
int main(int argc, char** argv) {
  ros::init(argc, argv, "chassis_comm");
  chassis_comm_pkg::ChassisNode node;
  node.Spin();
  return 0;
}
