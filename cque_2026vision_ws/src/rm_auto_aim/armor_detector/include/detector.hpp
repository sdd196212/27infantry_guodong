#pragma once

#include <array>
#include <memory>
#include <string>
#include <vector>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

// ✅ 注意：这两个在全局命名空间 forward declare
class TensorRtInfer; 
class PnPSolver;

namespace rm_auto_aim
{

struct DetectionResult
{
  int label = -1;                 // obj.label
  float prob = 0.8f;              // obj.prob
  int color = -1;                 // obj.color

  cv::Rect rect;                  // bbox
  std::array<float, 8> landmarks{};  // 4 点 * (x,y)

  bool has_pose = false;
  cv::Mat rvec;                   // 3x1 CV_64F
  cv::Mat tvec;                   // 3x1 CV_64F
  double distance = 0.0;          // meters
};


class Detector
{
public:
  Detector(const std::string& engine_path,
           const std::string& device,
           int detect_color,
           const std::array<double, 9>& camera_matrix);

  ~Detector();  // ✅ 新增：析构函数声明（cpp 里定义）

  void updateCameraMatrix(const std::array<double, 9>& camera_matrix);
  std::vector<DetectionResult> detect(const cv::Mat& bgr_frame);
  void visualize(cv::Mat& frame, const std::vector<DetectionResult>& results);
  void updateFps(double fps);
  void setDetctColor(int new_color);
  void setProbThreshold(float threshold);
  void setNmsThreshold(float threshold);
  void setROI(bool enable, int x, int y, int width, int height);
  void setROIDistanceGate(bool enable, double start_distance);

private:
  void updateROIForInference();
  void updateROIDistanceGate(
    const cv::Mat& frame, const std::vector<DetectionResult>& results);

  int detect_color_ = 0;
  double fps_ = 0.0;

  bool fixed_roi_enabled_ = false;
  cv::Rect fixed_roi_;
  bool roi_distance_gate_enabled_ = false;
  double roi_start_distance_ = 4.5;
  bool roi_distance_active_ = false;
  int roi_miss_count_ = 0;

  // ✅ 这里用的是全局 ::TensorRtInfer / ::PnPSolver（因为 rm_auto_aim 里没有同名类了）
  std::unique_ptr<TensorRtInfer> infer_engine_;
  std::unique_ptr<PnPSolver> pnp_solver_;
};

}  // namespace rm_auto_aim
