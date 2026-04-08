#include "Algorithm/geometry/quaternion_solution.h"

#include "Algorithm/math/fast_math.h"

namespace algorithm {
namespace geometry {
namespace {

// 姿态解算固定采样频率，沿用原始实现参数。
const float kSamplingFreq = 20.0f;

}  // namespace

// 初始化姿态解算内部状态和反馈参数。
QuaternionSolution::QuaternionSolution()
    : two_kp_(1.0f),
      two_ki_(0.0f),
      state_(),
      integral_fb_x_(0.0f),
      integral_fb_y_(0.0f),
      integral_fb_z_(0.0f) {}

// 根据角速度和加速度更新当前姿态四元数。
QuaternionState QuaternionSolution::Update(float gx, float gy, float gz,
                                           float ax, float ay, float az) {
  float recip_norm;
  float halfvx;
  float halfvy;
  float halfvz;
  float halfex;
  float halfey;
  float halfez;
  float qa;
  float qb;
  float qc;

  if (!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) {
    recip_norm = algorithm::math::InvSqrt(ax * ax + ay * ay + az * az);
    ax *= recip_norm;
    ay *= recip_norm;
    az *= recip_norm;

    halfvx = state_.x * state_.z - state_.w * state_.y;
    halfvy = state_.w * state_.x + state_.y * state_.z;
    halfvz = state_.w * state_.w - 0.5f + state_.z * state_.z;

    halfex = (ay * halfvz - az * halfvy);
    halfey = (az * halfvx - ax * halfvz);
    halfez = (ax * halfvy - ay * halfvx);

    if (two_ki_ > 0.0f) {
      integral_fb_x_ += two_ki_ * halfex * (1.0f / kSamplingFreq);
      integral_fb_y_ += two_ki_ * halfey * (1.0f / kSamplingFreq);
      integral_fb_z_ += two_ki_ * halfez * (1.0f / kSamplingFreq);
      gx += integral_fb_x_;
      gy += integral_fb_y_;
      gz += integral_fb_z_;
    } else {
      integral_fb_x_ = 0.0f;
      integral_fb_y_ = 0.0f;
      integral_fb_z_ = 0.0f;
    }

    gx += two_kp_ * halfex;
    gy += two_kp_ * halfey;
    gz += two_kp_ * halfez;
  }

  gx *= (0.5f * (1.0f / kSamplingFreq));
  gy *= (0.5f * (1.0f / kSamplingFreq));
  gz *= (0.5f * (1.0f / kSamplingFreq));
  qa = state_.w;
  qb = state_.x;
  qc = state_.y;
  state_.w += (-qb * gx - qc * gy - state_.z * gz);
  state_.x += (qa * gx + qc * gz - state_.z * gy);
  state_.y += (qa * gy - qb * gz + state_.z * gx);
  state_.z += (qa * gz + qb * gy - qc * gx);

  recip_norm = algorithm::math::InvSqrt(state_.w * state_.w +
                                        state_.x * state_.x +
                                        state_.y * state_.y +
                                        state_.z * state_.z);
  state_.w *= recip_norm;
  state_.x *= recip_norm;
  state_.y *= recip_norm;
  state_.z *= recip_norm;

  return state_;
}

}  // namespace geometry
}  // namespace algorithm
