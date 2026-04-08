#pragma once

#include <string>

namespace chassis_comm_pkg {

// 上层下发给底盘的速度控制命令。
struct Command {
  double linear_x = 0.0;
  double linear_y = 0.0;
  double angular_z = 0.0;
};

// 协议层解码后得到的一帧底盘传感器数据。
struct SensorFrame {
  bool stop_flag = false;
  double linear_x = 0.0;
  double linear_y = 0.0;
  double angular_z = 0.0;
  double accel_x = 0.0;
  double accel_y = 0.0;
  double accel_z = 0.0;
  double gyro_x = 0.0;
  double gyro_y = 0.0;
  double gyro_z = 0.0;
  double voltage = 0.0;
};

// 底盘节点运行所需的配置项。
struct ChassisConfig {
  std::string usart_port_name;
  int serial_baud_rate = 115200;
  std::string odom_frame_id;
  std::string robot_frame_id;
  std::string gyro_frame_id;
  double odom_x_scale = 1.0;
  double odom_y_scale = 1.0;
  double odom_z_scale_positive = 1.0;
  double odom_z_scale_negative = 1.0;

  ChassisConfig()
      : usart_port_name("/dev/chassis_serial"),
        odom_frame_id("odom"),
        robot_frame_id("body"),
        gyro_frame_id("gyro_link") {}
};

// 对外统一暴露的底盘状态快照。
struct ChassisState {
  double pose_x = 0.0;         // 机器人在里程计坐标系下的 x 位置
  double pose_y = 0.0;         // 机器人在里程计坐标系下的 y 位置
  double pose_yaw = 0.0;       // 机器人当前航向角
  double linear_x = 0.0;       // 机器人 x 方向线速度
  double linear_y = 0.0;       // 机器人 y 方向线速度
  double angular_z = 0.0;      // 机器人绕 z 轴角速度
  double accel_x = 0.0;        // IMU 测得的 x 方向线加速度
  double accel_y = 0.0;        // IMU 测得的 y 方向线加速度
  double accel_z = 0.0;        // IMU 测得的 z 方向线加速度
  double gyro_x = 0.0;         // IMU 测得的 x 方向角速度
  double gyro_y = 0.0;         // IMU 测得的 y 方向角速度
  double gyro_z = 0.0;         // IMU 测得的 z 方向角速度
  double orientation_w = 1.0;  // 姿态四元数 w 分量
  double orientation_x = 0.0;  // 姿态四元数 x 分量
  double orientation_y = 0.0;  // 姿态四元数 y 分量
  double orientation_z = 0.0;  // 姿态四元数 z 分量
  double voltage = 0.0;        // 当前底盘电池电压
};

}  // namespace chassis_comm_pkg
