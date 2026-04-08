#include "chassis_comm_pkg/app/chassis_service.h"

namespace chassis_comm_pkg {

// 服务编排层：负责把串口、协议解析和底盘核心状态更新串起来。
ChassisService::ChassisService(const ChassisConfig& config)
    : config_(config), serial_transport_(), protocol_(), core_(config_) {}

// 析构时确保底盘被安全停止并释放串口资源。
ChassisService::~ChassisService() { Stop(); }

// 打开串口并清空输入缓存，避免启动时读到残留字节。
bool ChassisService::Start() {
  bool opened =
      serial_transport_.Open(config_.usart_port_name, config_.serial_baud_rate);
  if (opened) {
    serial_transport_.FlushInput();
  }
  return opened;
}

// 停止时先下发零速度命令，再关闭串口。
void ChassisService::Stop() {
  if (!serial_transport_.IsOpen()) {
    return;
  }

  Command stop_command;
  SetCommand(stop_command);
  serial_transport_.Close();
}

// 将上层控制命令编码为底盘协议帧并写入串口。
void ChassisService::SetCommand(const Command& command) {
  std::array<uint8_t, ChassisProtocol::kSendDataSize> frame =
      ChassisProtocol::EncodeCommand(command);
  serial_transport_.Write(frame.data(), frame.size());
}

// 单步处理：读取 1 字节串口数据，拼出完整数据帧后交给核心状态模块更新。
bool ChassisService::SpinOnce(double dt) {
  uint8_t byte = 0;
  if (!serial_transport_.ReadByte(&byte)) {
    return false;
  }

  SensorFrame frame;
  if (!protocol_.TryDecodeByte(byte, &frame)) {
    return false;
  }

  core_.IngestSensorFrame(frame, dt);
  return true;
}

// 对外暴露当前底盘状态快照，供 ROS 适配层发布话题。
const ChassisState& ChassisService::state() const { return core_.state(); }

// 返回当前串口连接状态，供上层判断底盘是否正常接入。
bool ChassisService::IsOpen() const { return serial_transport_.IsOpen(); }

}  // namespace chassis_comm_pkg
