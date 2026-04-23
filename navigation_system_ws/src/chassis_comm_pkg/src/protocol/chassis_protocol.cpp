#include "chassis_comm_pkg/protocol/chassis_protocol.h"

#include <cstring>

namespace chassis_comm_pkg {
namespace {

// 底盘串口协议的帧头、帧尾和量纲转换参数。
const uint8_t kFrameHeader = 0x7B;
const uint8_t kFrameTail = 0x7D;

//mpu6050
const float kGyroscopeRatio = 0.00026644f;
const float kAccelRatio = 1671.84f;

}  // namespace

// 协议层：负责底盘串口字节流的拼帧、校验、编码和字段解码。
ChassisProtocol::ChassisProtocol() : receive_buffer_(), count_(0) {
  receive_buffer_.fill(0);
}

// 每次接收 1 个字节，只有在累计成完整合法数据帧后才输出一帧传感器数据。
bool ChassisProtocol::TryDecodeByte(uint8_t byte, SensorFrame* frame) {
  // 输出指针为空时无法回填解析结果，直接返回失败。
  if (frame == NULL) {
    return false;
  }

  // 只有遇到帧头后才开始收帧；在帧同步前直接丢弃无效字节。
  if (count_ == 0 && byte != kFrameHeader) {
    return false;
  }

  // 如果在收帧过程中又遇到了新的帧头，说明前一帧已经失步，
  // 直接把当前字节视作新一帧的起点重新同步。
  if (count_ > 0 && byte == kFrameHeader) {
    count_ = 0;
  }

  // 防御性保护：异常字节流不应造成缓冲区越界。
  if (count_ >= kReceiveDataSize) {
    count_ = 0;
  }

  // 把当前字节放入接收缓冲区，后续再按帧格式做判断。
  receive_buffer_[count_] = byte;
  ++count_;

  // 缓冲区还没攒够一整帧时，继续等待后续字节。
  if (count_ != kReceiveDataSize) {
    return false;
  }

  // 已经收满一帧，先复位计数器，准备下一轮接收。
  count_ = 0;

  // 检查帧头和帧尾是否正确，不正确说明这一帧格式非法。
  if (receive_buffer_[0] != kFrameHeader ||
      receive_buffer_[kReceiveDataSize - 1] != kFrameTail) {
    return false;
  }

  // 校验和不一致说明这一帧数据在传输过程中可能损坏。
  if (CheckSum(receive_buffer_.data(), kReceiveDataSize - 2) !=
      receive_buffer_[kReceiveDataSize - 2]) {
    return false;
  }

  // 帧格式和校验都正确后，开始按协议字段顺序解码。
  frame->stop_flag = receive_buffer_[1] != 0;
  frame->linear_x = OdomTrans(receive_buffer_[2], receive_buffer_[3]);
  frame->linear_y = OdomTrans(receive_buffer_[4], receive_buffer_[5]);
  frame->angular_z = OdomTrans(receive_buffer_[6], receive_buffer_[7]);

  // 线加速度原始值需要先拼成 16 位有符号数，再按协议比例换算。
  frame->accel_x =
      ImuTrans(receive_buffer_[8], receive_buffer_[9]) / kAccelRatio;
  frame->accel_y =
      ImuTrans(receive_buffer_[10], receive_buffer_[11]) / kAccelRatio;
  frame->accel_z =
      ImuTrans(receive_buffer_[12], receive_buffer_[13]) / kAccelRatio;

  // 角速度同样需要先解码原始值，再乘上陀螺仪量纲转换系数。
  frame->gyro_x =
      ImuTrans(receive_buffer_[14], receive_buffer_[15]) * kGyroscopeRatio;
  frame->gyro_y =
      ImuTrans(receive_buffer_[16], receive_buffer_[17]) * kGyroscopeRatio;
  frame->gyro_z =
      ImuTrans(receive_buffer_[18], receive_buffer_[19]) * kGyroscopeRatio;

  // 电压使用两个字节表示，拼成原始值后再转成以伏特为单位的浮点数。
  short voltage_raw = 0;
  voltage_raw |= receive_buffer_[20] << 8;
  voltage_raw |= receive_buffer_[21];
  frame->voltage = voltage_raw / 1000 + (voltage_raw % 1000) * 0.001;
  return true;
}

// 将上层速度命令编码成底盘控制协议帧。
std::array<uint8_t, ChassisProtocol::kSendDataSize>
ChassisProtocol::EncodeCommand(const Command& command) {
  // 先清空发送缓冲区，再按协议逐字段填充。
  std::array<uint8_t, kSendDataSize> data;
  data.fill(0);
  data[0] = kFrameHeader;

  // 线速度 x 按协议放大 1000 倍后转成 16 位整数，再拆成高低字节发送。
  short transition = 0;
  transition = static_cast<short>(command.linear_x * 1000.0);
  data[4] = transition;
  data[3] = transition >> 8;

  // 线速度 y 使用同样的缩放和拆字节方式编码。
  transition = static_cast<short>(command.linear_y * 1000.0);
  data[6] = transition;
  data[5] = transition >> 8;

  // 角速度 z 也按协议放大 1000 倍后写入控制帧。
  transition = static_cast<short>(command.angular_z * 1000.0);
  data[8] = transition;
  data[7] = transition >> 8;

  // 最后补上校验位和帧尾，形成一帧完整的底盘控制命令。
  data[9] = CheckSum(data.data(), 9);
  data[10] = kFrameTail;
  return data;
}

// 按协议使用异或方式计算校验位。
uint8_t ChassisProtocol::CheckSum(const uint8_t* data, std::size_t count) {
  uint8_t check_sum = 0;
  for (std::size_t i = 0; i < count; ++i) {
    check_sum ^= data[i];
  }
  return check_sum;
}

// 将 IMU 两个字节拼成一个有符号整数原始量。
short ChassisProtocol::ImuTrans(uint8_t data_high, uint8_t data_low) {
  short transition_16 = 0;
  transition_16 |= data_high << 8;
  transition_16 |= data_low;
  return transition_16;
}

// 将底盘上传的速度原始值按协议缩放成上层使用的浮点数表示。
double ChassisProtocol::OdomTrans(uint8_t data_high, uint8_t data_low) {
  short transition_16 = 0;
  transition_16 |= data_high << 8;
  transition_16 |= data_low;
  return transition_16 / 1000 + (transition_16 % 1000) * 0.001;
}

}  // namespace chassis_comm_pkg
