#include "Algorithm/math/fast_math.h"

namespace algorithm
{
  namespace math
  {

    float InvSqrt(float number){
      volatile long i;
      volatile float x;
      volatile float y;
      volatile const float f = 1.5F;

      x = number * 0.5F;
      y = number;
      i = *((long*)&y);
      i = 0x5f375a86 - (i >> 1);
      y = *((float*)&i);
      y = y * (f - (x * y * y));

      return y;
    }

  }  // namespace math
}  // namespace algorithm
