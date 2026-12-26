// SPDX-License-Identifier: Apache-2.0
#include "rk1_camera/image_ops.hpp"

#include <vector>

namespace rk1_camera
{

namespace
{
inline uint8_t clamp(int v) {return static_cast<uint8_t>(v < 0 ? 0 : v > 255 ? 255 : v);}
}

void half_size_rgb(const uint8_t * data, const FrameFormat & format, uint8_t * out)
{
  const int w = static_cast<int>(format.width / 2), h = static_cast<int>(format.height / 2);
  // Sums of 4 brightness values and of 4 or 1 colour values. Separate loops, so that the compiler can use vector code.
  std::vector<int16_t> luma(static_cast<size_t>(w)), u(static_cast<size_t>(w)), v(static_cast<size_t>(w));
  int16_t * const __restrict l = luma.data();
  int16_t * const __restrict cu = u.data();
  int16_t * const __restrict cv = v.data();
  for (int y = 0; y < h; y++) {
    const uint8_t * a = data + size_t{format.stride} * static_cast<size_t>(2 * y);
    const uint8_t * b = a + format.stride;
    if (format.pixel == PixelFormat::kUyvy) {
      for (int x = 0; x < w; x++) {
        cu[x] = static_cast<int16_t>(2 * (a[4 * x] + b[4 * x]));
        l[x] = static_cast<int16_t>(a[4 * x + 1] + a[4 * x + 3] + b[4 * x + 1] + b[4 * x + 3]);
        cv[x] = static_cast<int16_t>(2 * (a[4 * x + 2] + b[4 * x + 2]));
      }
    } else {
      const uint8_t * c = data + size_t{format.stride} * (format.height + static_cast<size_t>(y));
      for (int x = 0; x < w; x++) {
        cu[x] = static_cast<int16_t>(4 * c[2 * x]);
        l[x] = static_cast<int16_t>(a[2 * x] + a[2 * x + 1] + b[2 * x] + b[2 * x + 1]);
        cv[x] = static_cast<int16_t>(4 * c[2 * x + 1]);
      }
    }
    uint8_t * const __restrict o = out + static_cast<size_t>(y) * 3 * static_cast<size_t>(w);
    for (int x = 0; x < w; x++) {
      // Factors times 2^14, the input is 4 times too large, so the shift is 16.
      const int yy = (l[x] - 64) * 19077 + 32768;
      const int du = cu[x] - 512, dv = cv[x] - 512;
      o[3 * x] = clamp((yy + 26149 * dv) >> 16);
      o[3 * x + 1] = clamp((yy - 6419 * du - 13320 * dv) >> 16);
      o[3 * x + 2] = clamp((yy + 33050 * du) >> 16);
    }
  }
}

}  // namespace rk1_camera
