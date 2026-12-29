// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <sensor_msgs/msg/camera_info.hpp>

namespace rk1_camera
{

// Intrinsics of the image after 2 x 2 averaging. Pixel centres have whole numbers, so the first output pixel lies at 0.5 of the input.
inline sensor_msgs::msg::CameraInfo half_size(const sensor_msgs::msg::CameraInfo & in)
{
  auto out = in;
  out.width = in.width / 2;
  out.height = in.height / 2;
  if (in.k[0] != 0.0) {
    for (const int i : {0, 1, 3, 4}) {
      out.k[i] = in.k[i] / 2;
    }
    out.k[2] = (in.k[2] + 0.5) / 2 - 0.5;
    out.k[5] = (in.k[5] + 0.5) / 2 - 0.5;
    for (const int i : {0, 1, 3, 4, 5, 7}) {
      out.p[i] = in.p[i] / 2;
    }
    out.p[2] = (in.p[2] + 0.5) / 2 - 0.5;
    out.p[6] = (in.p[6] + 0.5) / 2 - 0.5;
  }
  return out;
}

}  // namespace rk1_camera
