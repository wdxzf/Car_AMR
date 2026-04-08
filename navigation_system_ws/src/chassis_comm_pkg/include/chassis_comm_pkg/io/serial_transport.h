#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

#include <serial/serial.h>

namespace chassis_comm_pkg {

// 串口传输层，只负责底层串口资源和字节收发。
class SerialTransport {
 public:
  SerialTransport();

  bool Open(const std::string& port_name, int baud_rate);
  bool IsOpen() const;
  bool ReadByte(uint8_t* byte);
  bool Write(const uint8_t* data, std::size_t size);
  void FlushInput();
  void Close();

 private:
  serial::Serial serial_;
};

}  // namespace chassis_comm_pkg
