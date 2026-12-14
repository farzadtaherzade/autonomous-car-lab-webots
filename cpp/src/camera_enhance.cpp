#include "lab/camera_enhance.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <numeric>
#include <vector>

namespace lab {
namespace {

constexpr int kBins = 256;

std::vector<int> tileBounds(int length, int tiles) {
  std::vector<int> bounds;
  bounds.reserve(static_cast<size_t>(tiles) + 1);
  for (int i = 0; i <= tiles; ++i) {
    bounds.push_back(static_cast<int>(std::nearbyint(
        static_cast<double>(i) * length / tiles)));
  }
  return bounds;
}

std::vector<double> tileCenters(const std::vector<int>& bounds) {
  std::vector<double> centers;
  centers.reserve(bounds.size() - 1);
  for (size_t i = 0; i + 1 < bounds.size(); ++i) {
    centers.push_back((bounds[i] + bounds[i + 1] - 1) / 2.0);
  }
  return centers;
}

struct InterpWeights {
  std::vector<int> lo;
  std::vector<int> hi;
  std::vector<float> frac;
};

// Mirrors _interp_weights: searchsorted-right minus 1, clamped to
// [0, n-2] (or 0 when n==1), frac clamped to [0,1].
InterpWeights interpWeights(int count, const std::vector<double>& centers) {
  InterpWeights out;
  out.lo.resize(static_cast<size_t>(count));
  out.hi.resize(static_cast<size_t>(count));
  out.frac.resize(static_cast<size_t>(count));
  const int n = static_cast<int>(centers.size());
  for (int i = 0; i < count; ++i) {
    const double coord = static_cast<double>(i);
    int idx = 0;
    if (n > 1) {
      // first center > coord, minus 1
      int pos = 0;
      while (pos < n && centers[static_cast<size_t>(pos)] <= coord) ++pos;
      idx = pos - 1;
      idx = std::clamp(idx, 0, n - 2);
    }
    const double lo_c = centers[static_cast<size_t>(idx)];
    const double hi_c = centers[static_cast<size_t>(std::min(idx + 1, n - 1))];
    double frac = 0.0;
    if (hi_c > lo_c) frac = (coord - lo_c) / std::max(hi_c - lo_c, 1e-12);
    frac = std::clamp(frac, 0.0, 1.0);
    out.lo[static_cast<size_t>(i)] = idx;
    out.hi[static_cast<size_t>(i)] = std::min(idx + 1, n - 1);
    out.frac[static_cast<size_t>(i)] = static_cast<float>(frac);
  }
  return out;
}

// Reflect-101 index mapping (OpenCV BORDER_REFLECT_101 / np.pad 'reflect').
inline int reflectIndex(int i, int length) {
  if (length <= 1) return 0;
  const int period = 2 * (length - 1);
  int m = i % period;
  if (m < 0) m += period;
  return m < length ? m : period - m;
}

}  // namespace

EnhanceStats enhanceFrame(std::vector<uint8_t>& frame_bgr, int width, int height,
                          const EnhanceParams& settings) {
  EnhanceStats stats;
  if (!settings.enabled) return stats;
  const auto started = std::chrono::steady_clock::now();
  const size_t npix = static_cast<size_t>(width) * height;
  if (npix == 0 || frame_bgr.size() < npix * 3) return stats;

  // Luminance (float32, then rounded to uint8 gray levels like Python).
  std::vector<uint8_t> lum_u8(npix);
  std::vector<float> lum(npix);
  for (size_t i = 0; i < npix; ++i) {
    const float b = frame_bgr[i * 3 + 0];
    const float g = frame_bgr[i * 3 + 1];
    const float r = frame_bgr[i * 3 + 2];
    const float y = 0.299f * b + 0.587f * g + 0.114f * r;
    lum[i] = y;
    lum_u8[i] = static_cast<uint8_t>(std::clamp(std::nearbyint(y), 0.0f, 255.0f));
  }

  const int tiles_x = std::max(1, settings.tiles_x);
  const int tiles_y = std::max(1, settings.tiles_y);
  const std::vector<int> x_bounds = tileBounds(width, tiles_x);
  const std::vector<int> y_bounds = tileBounds(height, tiles_y);

  // Per-tile LUTs (float32), built from float64 histogram/CDF arithmetic.
  std::vector<float> luts(static_cast<size_t>(tiles_y) * tiles_x * kBins, 0.0f);
  std::vector<double> hist(kBins);
  for (int ty = 0; ty < tiles_y; ++ty) {
    for (int tx = 0; tx < tiles_x; ++tx) {
      std::fill(hist.begin(), hist.end(), 0.0);
      const int y0 = y_bounds[static_cast<size_t>(ty)];
      const int y1 = y_bounds[static_cast<size_t>(ty) + 1];
      const int x0 = x_bounds[static_cast<size_t>(tx)];
      const int x1 = x_bounds[static_cast<size_t>(tx) + 1];
      for (int y = y0; y < y1; ++y) {
        const uint8_t* row = lum_u8.data() + static_cast<size_t>(y) * width;
        for (int x = x0; x < x1; ++x) hist[row[x]] += 1.0;
      }
      const double tile_size = static_cast<double>(y1 - y0) * (x1 - x0);
      const double clip = settings.clip_limit * tile_size / kBins;
      double excess = 0.0;
      for (int b = 0; b < kBins; ++b) {
        if (hist[b] > clip) {
          excess += hist[b] - clip;
          hist[b] = clip;
        }
      }
      const double add = excess / kBins;
      double cdf = 0.0;
      for (int b = 0; b < kBins; ++b) cdf += hist[b] + add;
      float* lut = luts.data() +
                   (static_cast<size_t>(ty) * tiles_x + tx) * kBins;
      if (cdf > 0.0) {
        double run = 0.0;
        for (int b = 0; b < kBins; ++b) {
          run += hist[b] + add;
          lut[b] = static_cast<float>(255.0 * (run / cdf));
        }
      }
    }
  }

  const InterpWeights wx =
      interpWeights(width, tileCenters(x_bounds));
  const InterpWeights wy =
      interpWeights(height, tileCenters(y_bounds));

  // Bilinear LUT interpolation, float32 throughout (matches Python order:
  // top = v00*(1-fx) + v01*fx; bot = v10*(1-fx) + v11*fx; then vertical).
  std::vector<float> equalized(npix);
  for (int y = 0; y < height; ++y) {
    const int tly = wy.lo[static_cast<size_t>(y)];
    const int thy = wy.hi[static_cast<size_t>(y)];
    const float fy = wy.frac[static_cast<size_t>(y)];
    const uint8_t* row_in = lum_u8.data() + static_cast<size_t>(y) * width;
    float* out = equalized.data() + static_cast<size_t>(y) * width;
    for (int x = 0; x < width; ++x) {
      const int bin = row_in[x];
      const int tlx = wx.lo[static_cast<size_t>(x)];
      const int thx = wx.hi[static_cast<size_t>(x)];
      const float fx = wx.frac[static_cast<size_t>(x)];
      const float v00 = luts[(static_cast<size_t>(tly) * tiles_x + tlx) * kBins + bin];
      const float v01 = luts[(static_cast<size_t>(tly) * tiles_x + thx) * kBins + bin];
      const float v10 = luts[(static_cast<size_t>(thy) * tiles_x + tlx) * kBins + bin];
      const float v11 = luts[(static_cast<size_t>(thy) * tiles_x + thx) * kBins + bin];
      const float top = v00 * (1.0f - fx) + v01 * fx;
      const float bot = v10 * (1.0f - fx) + v11 * fx;
      out[x] = top * (1.0f - fy) + bot * fy;
    }
  }

  // Colour frame scaled by equalized/luminance (hue preserved).
  std::vector<float> enhanced(npix * 3);
  double delta_sum = 0.0;
  for (size_t i = 0; i < npix; ++i) {
    delta_sum += std::abs(static_cast<double>(equalized[i]) - lum[i]);
    const float scale = equalized[i] / std::max(lum[i], 1e-3f);
    enhanced[i * 3 + 0] = std::clamp(frame_bgr[i * 3 + 0] * scale, 0.0f, 255.0f);
    enhanced[i * 3 + 1] = std::clamp(frame_bgr[i * 3 + 1] * scale, 0.0f, 255.0f);
    enhanced[i * 3 + 2] = std::clamp(frame_bgr[i * 3 + 2] * scale, 0.0f, 255.0f);
  }
  stats.clahe_delta = delta_sum / static_cast<double>(npix);

  std::vector<float> out_f = enhanced;
  const double amount = settings.unsharp_amount;
  const double sigma = settings.unsharp_sigma;
  const int radius = settings.unsharp_radius;
  if (amount > 0.0 && sigma > 0.0 && radius > 0) {
    // Separable Gaussian (OpenCV getGaussianKernel formula), reflect-101.
    const int ksize = 2 * radius + 1;
    std::vector<float> kernel(static_cast<size_t>(ksize));
    double ksum = 0.0;
    for (int i = 0; i < ksize; ++i) {
      const double x = static_cast<double>(i - radius);
      const double v = std::exp(-(x * x) / (2.0 * sigma * sigma));
      kernel[static_cast<size_t>(i)] = static_cast<float>(v);
      ksum += v;
    }
    for (float& v : kernel) v = static_cast<float>(v / ksum);

    std::vector<float> tmp(npix);
    std::vector<float> blurred(npix);
    for (int y = 0; y < height; ++y) {
      const float* row = equalized.data() + static_cast<size_t>(y) * width;
      float* trow = tmp.data() + static_cast<size_t>(y) * width;
      for (int x = 0; x < width; ++x) {
        float acc = 0.0f;
        for (int k = 0; k < ksize; ++k) {
          acc += kernel[static_cast<size_t>(k)] *
                 row[reflectIndex(x + k - radius, width)];
        }
        trow[x] = acc;
      }
    }
    for (int y = 0; y < height; ++y) {
      float* brow = blurred.data() + static_cast<size_t>(y) * width;
      for (int x = 0; x < width; ++x) {
        float acc = 0.0f;
        for (int k = 0; k < ksize; ++k) {
          const int sy = reflectIndex(y + k - radius, height);
          acc += kernel[static_cast<size_t>(k)] *
                 tmp[static_cast<size_t>(sy) * width + x];
        }
        brow[x] = acc;
      }
    }

    double sharp_sum = 0.0;
    for (size_t i = 0; i < npix; ++i) {
      const float sharp = std::clamp(
          equalized[i] + static_cast<float>(amount) * (equalized[i] - blurred[i]),
          0.0f, 255.0f);
      sharp_sum += std::abs(static_cast<double>(sharp) - equalized[i]);
      const float gain = sharp / std::max(equalized[i], 1e-3f);
      out_f[i * 3 + 0] = std::clamp(enhanced[i * 3 + 0] * gain, 0.0f, 255.0f);
      out_f[i * 3 + 1] = std::clamp(enhanced[i * 3 + 1] * gain, 0.0f, 255.0f);
      out_f[i * 3 + 2] = std::clamp(enhanced[i * 3 + 2] * gain, 0.0f, 255.0f);
    }
    stats.sharpness = sharp_sum / static_cast<double>(npix);
  }

  for (size_t i = 0; i < npix * 3; ++i) {
    frame_bgr[i] = static_cast<uint8_t>(
        std::clamp(std::nearbyint(out_f[i]), 0.0f, 255.0f));
  }
  stats.enhance_ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - started)
                          .count();
  return stats;
}

}  // namespace lab
