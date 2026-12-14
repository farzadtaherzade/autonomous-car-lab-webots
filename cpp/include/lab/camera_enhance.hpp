#pragma once
#include <cstdint>
#include <vector>

#include "lab/params.hpp"

namespace lab {

// Port of controllers/line_follower/camera_enhance.py. Arithmetic is kept in
// the same order and precision (float LUTs built from float64 histogram/CDF,
// float32 bilinear interpolation, float32 separable Gaussian) so the output
// frame matches Python bit-for-bit on the parity fixtures.
struct EnhanceStats {
  double enhance_ms{0.0};
  double clahe_delta{0.0};  // mean |equalized - luminance|, gray levels
  double sharpness{0.0};    // mean |unsharp - equalized|, gray levels
};

// Enhance a packed BGR uint8 frame in place (width*height*3 bytes).
// Returns zeroed stats when settings.enabled is false (frame untouched).
EnhanceStats enhanceFrame(std::vector<uint8_t>& frame_bgr, int width, int height,
                          const EnhanceParams& settings);

}  // namespace lab
