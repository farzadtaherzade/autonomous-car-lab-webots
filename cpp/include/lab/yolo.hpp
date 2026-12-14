#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace lab {

// Raw inference backend: takes an NCHW float32 blob [1,3,pad_h,pad_w] and
// returns the two YOLOv8-seg outputs flattened:
//   output0: detection tensor [1, C, A]  (C = 4 + classes + mask_coeffs)
//   output1: prototype tensor [1, 32, ph, pw]
// Row/column accessors describe output0 (rows = C, cols = A) and the
// prototype plane size.
class YoloBackend {
 public:
  virtual ~YoloBackend() = default;
  virtual bool load(const std::string& path) = 0;
  virtual bool forward(const float* blob, int pad_w, int pad_h,
                       std::vector<float>& output0,
                       std::vector<float>& output1) = 0;
  virtual int output0_rows() const = 0;  // C (detection channels)
  virtual int output0_cols() const = 0;  // A (anchors)
  virtual int proto_height() const = 0;
  virtual int proto_width() const = 0;
  virtual const char* name() const = 0;
};

// OpenCV DNN backend (ONNX). Always built when OpenCV is found.
std::shared_ptr<YoloBackend> makeOpenCvDnnBackend();

// ONNX Runtime backend when the runtime is located by CMake; null otherwise.
std::shared_ptr<YoloBackend> makeOnnxRuntimeBackend();

// Port of controllers/line_follower/yolo_perception.py (YoloLineDetector).
// detectRaw() reproduces the Ultralytics post-processing exactly:
// letterbox -> per-anchor best class -> conf filter -> class==line filter ->
// NMS(IoU 0.5) -> mask = sigmoid(coeff @ proto) -> upsample to padded size ->
// threshold > 0 -> crop to box -> crop padding -> resize to frame size with
// INTER_LINEAR -> max-accumulate over detections.
class Yolo {
 public:
  struct Detection {
    double det_conf{0.0};
    int mask_px{0};
    double infer_ms{0.0};
    bool ok{false};
  };

  Yolo(const std::string& model_path, int imgsz, double conf, int line_class,
       std::shared_ptr<YoloBackend> backend);
  bool valid() const { return valid_; }
  const std::string& error() const { return error_; }
  const std::string& model_path() const { return model_path_; }

  // One throwaway forward pass (mirrors Python warm_up). Returns elapsed ms.
  double warm_up(const uint8_t* frame_bgr, int width, int height);

  // Runs inference and fills mask_out with a width*height float buffer in
  // [0,1] (row-major, one value per pixel). Returns det_conf/mask_px/infer_ms.
  Detection detect(const uint8_t* frame_bgr, int width, int height,
                   std::vector<float>& mask_out);

 private:
  std::string model_path_;
  int imgsz_;
  double conf_;
  int line_class_;
  std::shared_ptr<YoloBackend> backend_;
  bool valid_{false};
  std::string error_;
};

}  // namespace lab
