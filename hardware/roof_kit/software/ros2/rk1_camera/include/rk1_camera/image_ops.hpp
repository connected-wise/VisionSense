// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cstdint>

#include "rk1_camera/frame_source.hpp"

namespace rk1_camera
{

// Half size RGB: every output pixel is the mean of 2 x 2 input pixels. BT.601 with limited range, the same rule as OpenCV uses
// for UYVY and NV12. out has 3 * (width / 2) bytes per line.
void half_size_rgb(const uint8_t * data, const FrameFormat & format, uint8_t * out);

}  // namespace rk1_camera
