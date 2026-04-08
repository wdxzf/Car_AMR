#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "chassis_comm_pkg/core/types.h"

namespace chassis_comm_pkg {

// 底盘串口协议层，负责控制帧编码和传感器帧解码。
class ChassisProtocol {
 public:
  static const std::size_t kReceiveDataSize = 24;
  static const std::size_t kSendDataSize = 11;

  ChassisProtocol();

  bool TryDecodeByte(uint8_t byte, SensorFrame* frame);
  static std::array<uint8_t, kSendDataSize> EncodeCommand(
      const Command& command);

 private:
  static uint8_t CheckSum(const uint8_t* data, std::size_t count);
  static short ImuTrans(uint8_t data_high, uint8_t data_low);
  static double OdomTrans(uint8_t data_high, uint8_t data_low);

  std::array<uint8_t, kReceiveDataSize> receive_buffer_;
  std::size_t count_;
};

}  // namespace chassis_comm_pkg
