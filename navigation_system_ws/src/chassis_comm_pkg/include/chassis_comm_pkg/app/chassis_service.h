#pragma once

#include "chassis_comm_pkg/core/chassis_core.h"
#include "chassis_comm_pkg/io/serial_transport.h"
#include "chassis_comm_pkg/protocol/chassis_protocol.h"

namespace chassis_comm_pkg {

// 服务编排层，负责协调串口收发、协议解析和核心状态更新。
class ChassisService {
 public:
  explicit ChassisService(const ChassisConfig& config);
  ~ChassisService();

  bool Start();
  void Stop();
  void SetCommand(const Command& command);
  bool SpinOnce(double dt);
  const ChassisState& state() const;
  bool IsOpen() const;

 private:
  ChassisConfig config_;
  SerialTransport serial_transport_;
  ChassisProtocol protocol_;
  ChassisCore core_;
};

}  // namespace chassis_comm_pkg
