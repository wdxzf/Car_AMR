#include "chassis_comm_pkg/io/serial_transport.h"

namespace chassis_comm_pkg {

// 串口层：只封装串口收发，不参与协议解析和底盘状态计算。
SerialTransport::SerialTransport() : serial_() {}

// 打开串口并设置波特率、超时时间等底层参数。
bool SerialTransport::Open(const std::string& port_name, int baud_rate) {
  try {
    serial_.setPort(port_name);
    serial_.setBaudrate(baud_rate);
    serial::Timeout timeout = serial::Timeout::simpleTimeout(2000);
    serial_.setTimeout(timeout);
    serial_.open();
  } catch (const serial::IOException&) {
    return false;
  }
  return serial_.isOpen();
}

bool SerialTransport::IsOpen() const { return serial_.isOpen(); }

// 按字节读取串口数据，供协议层逐字节拼帧。
bool SerialTransport::ReadByte(uint8_t* byte) {
  if (byte == NULL || !serial_.isOpen()) {
    return false;
  }

  try {
    return serial_.read(byte, 1) == 1;
  } catch (const serial::IOException&) {
    return false;
  }
}

// 将已经编码好的底盘协议数据写入串口。
bool SerialTransport::Write(const uint8_t* data, std::size_t size) {
  if (data == NULL || size == 0 || !serial_.isOpen()) {
    return false;
  }

  try {
    serial_.write(data, size);
  } catch (const serial::IOException&) {
    return false;
  }
  return true;
}

// 清空输入缓存，避免残留历史字节影响新一轮拼帧。
void SerialTransport::FlushInput() {
  if (serial_.isOpen()) {
    serial_.flushInput();
  }
}

// 关闭串口资源。
void SerialTransport::Close() {
  if (serial_.isOpen()) {
    serial_.close();
  }
}

}  // namespace chassis_comm_pkg
