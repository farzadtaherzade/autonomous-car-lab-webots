#include "lab/yolo.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <numeric>
#include <utility>
#include <vector>

namespace lab {
namespace {

using Clock = std::chrono::steady_clock;

double nowMs(Clock::time_point start) {
  return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

// Ultralytics LetterBox math (predictor path: auto=True, stride=32, centre).
struct LetterInfo {
  double gain{1.0};
  int new_w{0};
  int new_h{0};
  int left{0};
  int right{0};
  int top{0};
  int bottom{0};
  int pad_w{0};  // canvas width  (= new_w + left + right)
  int pad_h{0};
};

LetterInfo letterbox(int w, int h, int imgsz) {
  LetterInfo info;
  const double r = std::min(imgsz / double(h), imgsz / double(w));
  info.gain = r;
  info.new_w = std::max(1, static_cast<int>(std::nearbyint(w * r)));
  info.new_h = std::max(1, static_cast<int>(std::nearbyint(h * r)));
  double dw = imgsz - info.new_w;
  double dh = imgsz - info.new_h;
  dw = std::fmod(dw, 32.0);
  dh = std::fmod(dh, 32.0);
  dw /= 2.0;
  dh /= 2.0;
  info.left = static_cast<int>(std::nearbyint(dw - 0.1));
  info.right = static_cast<int>(std::nearbyint(dw + 0.1));
  info.top = static_cast<int>(std::nearbyint(dh - 0.1));
  info.bottom = static_cast<int>(std::nearbyint(dh + 0.1));
  info.pad_w = info.new_w + info.left + info.right;
  info.pad_h = info.new_h + info.top + info.bottom;
  return info;
}

// ---------------------------------------------------------------------------
// Minimal image helpers (the handful of OpenCV ops this module needs,
// implemented directly so the YOLO path has no OpenCV link dependency):
//   - bilinear resize with OpenCV's INTER_LINEAR mapping
//     src_x = (dst_x + 0.5) * (src_w / dst_w) - 0.5, clamped to the edge
//   - greedy NMS with IoU 0.5 (equivalent to torchvision.nms as used by
//     Ultralytics: process in descending confidence, suppress IoU > 0.5)
// ---------------------------------------------------------------------------

void resizeBilinearFloat(const float* src, int sw, int sh, int dw, int dh,
                         float* dst) {
  const double scale_x = double(sw) / dw;
  const double scale_y = double(sh) / dh;
  for (int y = 0; y < dh; ++y) {
    double fy = (y + 0.5) * scale_y - 0.5;
    fy = std::clamp(fy, 0.0, sh - 1.0);
    const int y0 = static_cast<int>(std::floor(fy));
    const int y1 = std::min(y0 + 1, sh - 1);
    const double wy = fy - y0;
    const float* row0 = src + static_cast<size_t>(y0) * sw;
    const float* row1 = src + static_cast<size_t>(y1) * sw;
    float* out = dst + static_cast<size_t>(y) * dw;
    for (int x = 0; x < dw; ++x) {
      double fx = (x + 0.5) * scale_x - 0.5;
      fx = std::clamp(fx, 0.0, sw - 1.0);
      const int x0 = static_cast<int>(std::floor(fx));
      const int x1 = std::min(x0 + 1, sw - 1);
      const double wx = fx - x0;
      const double top = row0[x0] * (1.0 - wx) + row0[x1] * wx;
      const double bot = row1[x0] * (1.0 - wx) + row1[x1] * wx;
      out[x] = static_cast<float>(top * (1.0 - wy) + bot * wy);
    }
  }
}

void resizeBilinearU8(const uint8_t* src, int sw, int sh, int dw, int dh,
                      uint8_t* dst) {
  const double scale_x = double(sw) / dw;
  const double scale_y = double(sh) / dh;
  for (int y = 0; y < dh; ++y) {
    double fy = (y + 0.5) * scale_y - 0.5;
    fy = std::clamp(fy, 0.0, sh - 1.0);
    const int y0 = static_cast<int>(std::floor(fy));
    const int y1 = std::min(y0 + 1, sh - 1);
    const double wy = fy - y0;
    const uint8_t* row0 = src + static_cast<size_t>(y0) * sw;
    const uint8_t* row1 = src + static_cast<size_t>(y1) * sw;
    uint8_t* out = dst + static_cast<size_t>(y) * dw;
    for (int x = 0; x < dw; ++x) {
      double fx = (x + 0.5) * scale_x - 0.5;
      fx = std::clamp(fx, 0.0, sw - 1.0);
      const int x0 = static_cast<int>(std::floor(fx));
      const int x1 = std::min(x0 + 1, sw - 1);
      const double wx = fx - x0;
      const double top = row0[x0] * (1.0 - wx) + row0[x1] * wx;
      const double bot = row1[x0] * (1.0 - wx) + row1[x1] * wx;
      out[x] = static_cast<uint8_t>(std::nearbyint(top * (1.0 - wy) + bot * wy));
    }
  }
}

double boxIou(double ax1, double ay1, double ax2, double ay2, double bx1,
              double by1, double bx2, double by2) {
  const double ix1 = std::max(ax1, bx1);
  const double iy1 = std::max(ay1, by1);
  const double ix2 = std::min(ax2, bx2);
  const double iy2 = std::min(ay2, by2);
  const double iw = std::max(0.0, ix2 - ix1);
  const double ih = std::max(0.0, iy2 - iy1);
  const double inter = iw * ih;
  const double area_a = std::max(0.0, ax2 - ax1) * std::max(0.0, ay2 - ay1);
  const double area_b = std::max(0.0, bx2 - bx1) * std::max(0.0, by2 - by1);
  const double uni = area_a + area_b - inter;
  return uni > 0.0 ? inter / uni : 0.0;
}

#if defined(LAB_HAS_ONNXRUNTIME)
// ONNX Runtime backend via the C API (OrtGetApiBase). The C++ wrapper header
// uses MSVC-only spellings (_stdcall) that MinGW GCC rejects, and the C API
// function pointers are plain C symbols that link cleanly from MinGW — so
// this backend talks to the C API directly. The OpenCV DNN backend was
// dropped: the official Windows OpenCV import library is MSVC-built and its
// mangled C++ symbols cannot link against MinGW objects.
#include <onnxruntime_c_api.h>

class OrtBackend final : public YoloBackend {
 public:
  ~OrtBackend() override {
    if (session_) api_->ReleaseSession(session_);
    if (env_) api_->ReleaseEnv(env_);
  }

  bool load(const std::string& path) override {
    const OrtApiBase* base = OrtGetApiBase();
    if (!base) return false;
    api_ = base->GetApi(ORT_API_VERSION);
    if (!api_) return false;
    OrtStatusPtr status = api_->CreateEnv(ORT_LOGGING_LEVEL_WARNING, "yolo", &env_);
    if (status) {
      api_->ReleaseStatus(status);
      return false;
    }
    OrtSessionOptions* opts = nullptr;
    status = api_->CreateSessionOptions(&opts);
    if (status) {
      api_->ReleaseStatus(status);
      return false;
    }
    api_->SetIntraOpNumThreads(opts, 1);
#ifdef _WIN32
    std::wstring wide(path.begin(), path.end());
    status = api_->CreateSession(env_, wide.c_str(), opts, &session_);
#else
    status = api_->CreateSession(env_, path.c_str(), opts, &session_);
#endif
    api_->ReleaseSessionOptions(opts);
    if (status) {
      api_->ReleaseStatus(status);
      return false;
    }
    return true;
  }

  bool forward(const float* blob, int pad_w, int pad_h,
               std::vector<float>& output0, std::vector<float>& output1) override {
    const char* input_names[] = {"images"};
    const char* output_names[] = {"output0", "output1"};
    int64_t input_shape[] = {1, 3, pad_h, pad_w};
    OrtMemoryInfo* memory = nullptr;
    OrtStatusPtr status = api_->CreateCpuMemoryInfo(OrtArenaAllocator, OrtMemTypeDefault,
                                                     &memory);
    if (status) {
      api_->ReleaseStatus(status);
      return false;
    }
    OrtValue* input = nullptr;
    // p_data_len is in bytes for FLOAT tensors.
    status = api_->CreateTensorWithDataAsOrtValue(
        memory, const_cast<float*>(blob),
        size_t(3) * static_cast<size_t>(pad_h) * static_cast<size_t>(pad_w) *
            sizeof(float),
        input_shape, 4, ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT, &input);
    if (status) {
      api_->ReleaseStatus(status);
      api_->ReleaseMemoryInfo(memory);
      return false;
    }

    const OrtValue* inputs[] = {input};
    OrtValue* outputs[2] = {nullptr, nullptr};
    status = api_->Run(session_, nullptr, input_names, inputs, 1, output_names, 2, outputs);
    api_->ReleaseValue(input);
    api_->ReleaseMemoryInfo(memory);
    if (status) {
      api_->ReleaseStatus(status);
      return false;
    }
    if (!outputs[0] || !outputs[1]) {
      if (outputs[0]) api_->ReleaseValue(outputs[0]);
      if (outputs[1]) api_->ReleaseValue(outputs[1]);
      return false;
    }

    bool have_det = false;
    bool have_proto = false;
    for (int i = 0; i < 2; ++i) {
      OrtTensorTypeAndShapeInfo* info = nullptr;
      status = api_->GetTensorTypeAndShape(outputs[i], &info);
      if (status) {
        api_->ReleaseStatus(status);
        continue;
      }
      size_t dim_count = 0;
      OrtStatusPtr dc_status = api_->GetDimensionsCount(info, &dim_count);
      std::vector<int64_t> shape(dim_count);
      if (dim_count > 0) api_->GetDimensions(info, shape.data(), dim_count);
      const float* data = nullptr;
      void* raw = nullptr;
      api_->GetTensorMutableData(outputs[i], &raw);
      data = static_cast<const float*>(raw);
      size_t element_count = 0;
      api_->GetTensorShapeElementCount(info, &element_count);
      api_->ReleaseTensorTypeAndShapeInfo(info);
      if (dim_count == 4) {
        mh_ = static_cast<int>(shape[2]);
        mw_ = static_cast<int>(shape[3]);
        output1.assign(data, data + element_count);
        have_proto = element_count > 0;
      } else if (dim_count == 3) {
        rows_ = static_cast<int>(shape[1]);
        cols_ = static_cast<int>(shape[2]);
        output0.assign(data, data + element_count);
        have_det = element_count > 0;
      }
    }
    api_->ReleaseValue(outputs[0]);
    api_->ReleaseValue(outputs[1]);
    return have_det && have_proto;
  }

  int output0_rows() const override { return rows_; }
  int output0_cols() const override { return cols_; }
  int proto_height() const override { return mh_; }
  int proto_width() const override { return mw_; }
  const char* name() const override { return "onnxruntime"; }

 private:
  const OrtApi* api_{nullptr};
  OrtEnv* env_{nullptr};
  OrtSession* session_{nullptr};
  int rows_{0};
  int cols_{0};
  int mh_{0};
  int mw_{0};
};

#endif  // LAB_HAS_ONNXRUNTIME

}  // namespace

#if defined(LAB_HAS_ONNXRUNTIME)
std::shared_ptr<YoloBackend> makeOnnxRuntimeBackend() {
  return std::make_shared<OrtBackend>();
}
#else
std::shared_ptr<YoloBackend> makeOnnxRuntimeBackend() { return nullptr; }
#endif

// No OpenCV DNN backend: see the note above OrtBackend. Kept returning null
// so callers can ask for it uniformly; the ORT backend is the supported path.
std::shared_ptr<YoloBackend> makeOpenCvDnnBackend() { return nullptr; }

Yolo::Yolo(const std::string& model_path, int imgsz, double conf, int line_class,
           std::shared_ptr<YoloBackend> backend)
    : model_path_(model_path),
      imgsz_(imgsz),
      conf_(conf),
      line_class_(line_class),
      backend_(std::move(backend)) {
  if (!backend_) {
    error_ = "no inference backend available";
    return;
  }
  if (!backend_->load(model_path_)) {
    error_ = std::string("cannot load model with ") + backend_->name() + ": " + model_path_;
    return;
  }
  valid_ = true;
}

Yolo::Detection Yolo::detect(const uint8_t* frame_bgr, int width, int height,
                             std::vector<float>& mask_out) {
  Detection result;
  mask_out.assign(static_cast<size_t>(width) * height, 0.0f);
  if (!valid_) return result;

  const auto started = Clock::now();
  const LetterInfo lb = letterbox(width, height, imgsz_);

  // Resize the frame to the letterbox content size (INTER_LINEAR), then build
  // the NCHW float blob filled with the Ultralytics pad value 114/255.
  std::vector<uint8_t> resized(static_cast<size_t>(lb.new_w) * lb.new_h * 3);
  for (int c = 0; c < 3; ++c) {
    std::vector<uint8_t> plane(static_cast<size_t>(width) * height);
    for (size_t i = 0; i < plane.size(); ++i) plane[i] = frame_bgr[i * 3 + c];
    std::vector<uint8_t> small(static_cast<size_t>(lb.new_w) * lb.new_h);
    resizeBilinearU8(plane.data(), width, height, lb.new_w, lb.new_h, small.data());
    for (size_t i = 0; i < small.size(); ++i) resized[i * 3 + c] = small[i];
  }
  std::vector<float> blob(static_cast<size_t>(3) * lb.pad_h * lb.pad_w, 114.0f / 255.0f);
  for (int c = 0; c < 3; ++c) {
    // BGR -> RGB: channel 0 of the blob is R (frame channel 2).
    const int src_c = 2 - c;
    for (int y = 0; y < lb.new_h; ++y) {
      const uint8_t* row = resized.data() + static_cast<size_t>(y) * lb.new_w * 3;
      float* out = blob.data() +
                   (static_cast<size_t>(c) * lb.pad_h + (y + lb.top)) * lb.pad_w + lb.left;
      for (int x = 0; x < lb.new_w; ++x) {
        out[x] = row[x * 3 + src_c] / 255.0f;
      }
    }
  }

  std::vector<float> out0;
  std::vector<float> proto;
  if (!backend_->forward(blob.data(), lb.pad_w, lb.pad_h, out0, proto)) {
    result.infer_ms = nowMs(started);
    return result;
  }
  const int rows = backend_->output0_rows();   // C = 4 + classes + mask_coeffs
  const int anchors = backend_->output0_cols();
  const int mh = backend_->proto_height();
  const int mw = backend_->proto_width();
  if (rows < 37 || anchors <= 0 || mh <= 0 || mw <= 0) {
    result.infer_ms = nowMs(started);
    return result;
  }
  const int classes = 3;  // line + road + obstacle (dataset order)
  const int mask_dims = rows - 4 - classes;
  if (mask_dims <= 0 || static_cast<int>(proto.size()) < mask_dims * mh * mw) {
    result.infer_ms = nowMs(started);
    return result;
  }

  struct Cand {
    float conf;
    double x1, y1, x2, y2;  // letterboxed input space
    int anchor;
  };
  std::vector<Cand> candidates;
  candidates.reserve(256);
  for (int a = 0; a < anchors; ++a) {
    float best_score = 0.0f;
    int best_cls = -1;
    for (int c = 0; c < classes; ++c) {
      const float s = out0[static_cast<size_t>(4 + c) * anchors + a];
      if (s > best_score) {
        best_score = s;
        best_cls = c;
      }
    }
    if (best_score < conf_ || best_cls != line_class_) continue;
    const float cx = out0[static_cast<size_t>(a)];
    const float cy = out0[static_cast<size_t>(anchors + a)];
    const float w = out0[static_cast<size_t>(2 * anchors + a)];
    const float h = out0[static_cast<size_t>(3 * anchors + a)];
    if (!(w > 0.0f && h > 0.0f)) continue;
    Cand cand;
    cand.conf = best_score;
    cand.x1 = cx - w * 0.5f;
    cand.y1 = cy - h * 0.5f;
    cand.x2 = cx + w * 0.5f;
    cand.y2 = cy + h * 0.5f;
    cand.anchor = a;
    candidates.push_back(cand);
  }

  // Greedy NMS, IoU threshold 0.5, descending confidence (torchvision).
  std::vector<int> order(candidates.size());
  std::iota(order.begin(), order.end(), 0);
  std::sort(order.begin(), order.end(),
            [&](int i, int j) { return candidates[i].conf > candidates[j].conf; });
  std::vector<int> keep;
  std::vector<char> suppressed(candidates.size(), 0);
  for (size_t oi = 0; oi < order.size(); ++oi) {
    const int i = order[oi];
    if (suppressed[i]) continue;
    keep.push_back(i);
    for (size_t oj = oi + 1; oj < order.size(); ++oj) {
      const int j = order[oj];
      if (suppressed[j]) continue;
      const Cand& a = candidates[i];
      const Cand& b = candidates[j];
      if (boxIou(a.x1, a.y1, a.x2, a.y2, b.x1, b.y1, b.x2, b.y2) > 0.5) {
        suppressed[j] = 1;
      }
    }
  }

  // Mask assembly mirrors Ultralytics exactly (retina_masks=False path):
  //   process_mask(upsample=True) in the segment predictor: logits are
  //     bilinear-upsampled to the padded input size, binarized
  //     (sigmoid(x) > 0.5 <=> x > 0), then crop_mask keeps the float box
  //     region (x1 <= col < x2, y1 <= row < y2).
  //   yolo_perception.py then resizes each padded component to the frame
  //     size with cv2.INTER_LINEAR and max-accumulates. We reproduce that
  //     (including the padded-canvas resize) so the mask matches Python's.
  double det_conf = 0.0;
  std::vector<float> logits(static_cast<size_t>(mh) * mw);
  std::vector<float> up(static_cast<size_t>(lb.pad_w) * lb.pad_h);
  std::vector<uint8_t> padded_bin(static_cast<size_t>(lb.pad_w) * lb.pad_h);
  std::vector<uint8_t> full(static_cast<size_t>(width) * height);
  for (int idx : keep) {
    const Cand& cand = candidates[idx];
    const int a = cand.anchor;
    // logits = sum_k coeff[k] * proto[k]
    std::fill(logits.begin(), logits.end(), 0.0f);
    for (int k = 0; k < mask_dims; ++k) {
      const float cf = out0[static_cast<size_t>(4 + classes + k) * anchors + a];
      if (cf == 0.0f) continue;
      const float* plane = proto.data() + static_cast<size_t>(k) * mh * mw;
      for (size_t p = 0; p < logits.size(); ++p) logits[p] += cf * plane[p];
    }
    // Upsample to the padded input size, binarize, crop to the float box.
    resizeBilinearFloat(logits.data(), mw, mh, lb.pad_w, lb.pad_h, up.data());
    for (int y = 0; y < lb.pad_h; ++y) {
      const bool row_in = (y >= cand.y1) && (y < cand.y2);
      const float* urow = up.data() + static_cast<size_t>(y) * lb.pad_w;
      uint8_t* brow = padded_bin.data() + static_cast<size_t>(y) * lb.pad_w;
      for (int x = 0; x < lb.pad_w; ++x) {
        brow[x] = (row_in && x >= cand.x1 && x < cand.x2 && urow[x] > 0.0f) ? 255 : 0;
      }
    }
    // Python: component = cv2.resize(padded_bin, (width, height), INTER_LINEAR)
    resizeBilinearU8(padded_bin.data(), lb.pad_w, lb.pad_h, width, height, full.data());
    for (size_t i = 0; i < full.size(); ++i) {
      const float v = full[i] / 255.0f;
      if (v > mask_out[i]) mask_out[i] = v;
    }
    det_conf = std::max(det_conf, static_cast<double>(cand.conf));
  }

  int mask_px = 0;
  for (float v : mask_out) {
    if (v > 0.5f) ++mask_px;
  }
  result.det_conf = det_conf;
  result.mask_px = mask_px;
  result.infer_ms = nowMs(started);
  result.ok = true;
  return result;
}

double Yolo::warm_up(const uint8_t* frame_bgr, int width, int height) {
  std::vector<float> scratch;
  const auto started = Clock::now();
  detect(frame_bgr, width, height, scratch);
  return nowMs(started);
}

}  // namespace lab
