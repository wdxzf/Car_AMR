#pragma once

namespace algorithm {
namespace geometry {

// 四元数姿态状态，保存当前姿态解算结果。
struct QuaternionState {
  float w;
  float x;
  float y;
  float z;

  QuaternionState() : w(1.0f), x(0.0f), y(0.0f), z(0.0f) {}
};

// 四元数姿态解算器，根据陀螺仪和加速度计数据持续更新姿态。
class QuaternionSolution {
 public:
  QuaternionSolution();

  QuaternionState Update(float gx, float gy, float gz, float ax, float ay,
                         float az);

 private:
  float two_kp_;
  float two_ki_;
  QuaternionState state_;
  float integral_fb_x_;
  float integral_fb_y_;
  float integral_fb_z_;
};

}  // namespace geometry
}  // namespace algorithm
