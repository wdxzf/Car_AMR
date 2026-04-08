#include "chassis_comm_pkg/core/chassis_core.h"

#include <cmath>

namespace chassis_comm_pkg {

// 核心状态层：只负责底盘运动状态更新，不直接依赖 ROS 通信接口。
ChassisCore::ChassisCore(const ChassisConfig& config)
    : config_(config), quaternion_solution_(), state_() {}

// 将一帧解码后的底盘传感器数据更新到内部状态，包括速度修正、位姿积分和姿态解算。
void ChassisCore::IngestSensorFrame(const SensorFrame& frame, double dt) {
  state_.linear_x = frame.linear_x * config_.odom_x_scale;
  state_.linear_y = frame.linear_y * config_.odom_y_scale;

  //左右转的缩放比例不同
  if (frame.angular_z >= 0.0) {
    state_.angular_z = frame.angular_z * config_.odom_z_scale_positive;
  } else {
    state_.angular_z = frame.angular_z * config_.odom_z_scale_negative;
  }

  //里程计积分
  if (dt > 0.0) {
    state_.pose_x += (state_.linear_x * std::cos(state_.pose_yaw) -
                      state_.linear_y * std::sin(state_.pose_yaw)) *
                     dt;
    state_.pose_y += (state_.linear_x * std::sin(state_.pose_yaw) +
                      state_.linear_y * std::cos(state_.pose_yaw)) *
                     dt;
    state_.pose_yaw += state_.angular_z * dt;
  }

  state_.accel_x = frame.accel_x;
  state_.accel_y = frame.accel_y;
  state_.accel_z = frame.accel_z;
  state_.gyro_x = frame.gyro_x;
  state_.gyro_y = frame.gyro_y;
  state_.gyro_z = frame.gyro_z;
  state_.voltage = frame.voltage;

  algorithm::geometry::QuaternionState orientation =
      quaternion_solution_.Update(static_cast<float>(state_.gyro_x),
                                  static_cast<float>(state_.gyro_y),
                                  static_cast<float>(state_.gyro_z),
                                  static_cast<float>(state_.accel_x),
                                  static_cast<float>(state_.accel_y),
                                  static_cast<float>(state_.accel_z));
  state_.orientation_w = orientation.w;
  state_.orientation_x = orientation.x;
  state_.orientation_y = orientation.y;
  state_.orientation_z = orientation.z;
}

// 返回当前底盘状态快照，供上层 ROS 适配层转换并发布话题。
const ChassisState& ChassisCore::state() const { return state_; }

}  // namespace chassis_comm_pkg
