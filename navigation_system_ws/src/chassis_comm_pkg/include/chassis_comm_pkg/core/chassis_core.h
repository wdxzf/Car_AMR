#pragma once

#include "Algorithm/geometry/quaternion_solution.h"
#include "chassis_comm_pkg/core/types.h"

namespace chassis_comm_pkg {

// 底盘核心状态层，只负责根据传感器数据维护底盘运动状态。
class ChassisCore {
 public:
  explicit ChassisCore(const ChassisConfig& config);

  void IngestSensorFrame(const SensorFrame& frame, double dt);
  const ChassisState& state() const;

 private:
  ChassisConfig config_;
  algorithm::geometry::QuaternionSolution quaternion_solution_;
  ChassisState state_;
};

}  // namespace chassis_comm_pkg
