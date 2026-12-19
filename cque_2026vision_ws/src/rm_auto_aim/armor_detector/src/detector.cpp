#include "detector.hpp"

#include "TensorRtInfer.hpp"
#include "pnp_solver.hpp"

#include <rclcpp/rclcpp.hpp>
#include <cmath>
#include <limits>


namespace rm_auto_aim
{

Detector::~Detector() = default;  
Detector::Detector(
    const std::string& engine_path,
    const std::string& device,
    int detect_color,
    const std::array<double, 9>& camera_matrix)
    : detect_color_(detect_color), fps_(0.0)
{
  try {
    infer_engine_ = std::make_unique<TensorRtInfer>(engine_path);
    pnp_solver_   = std::make_unique<PnPSolver>(camera_matrix);
  } catch (const std::exception& e) {
    RCLCPP_ERROR(rclcpp::get_logger("Detector"), "Detector init failed: %s", e.what());
    throw;
  }
}

void Detector::setDetctColor(int new_color){
  detect_color_ = new_color;
}

void Detector::setProbThreshold(float threshold)
{
  infer_engine_->setProbThreshold(threshold);
}

void Detector::setNmsThreshold(float threshold)
{
  infer_engine_->setNmsThreshold(threshold);
}

void Detector::setROI(bool enable, int x, int y, int width, int height)
{
  fixed_roi_enabled_ = enable;
  fixed_roi_ = cv::Rect(x, y, width, height);
  infer_engine_->setROI(enable, x, y, width, height);
}

void Detector::setROIDistanceGate(bool enable, double start_distance)
{
  roi_distance_gate_enabled_ = enable;
  roi_start_distance_ = start_distance;
  roi_distance_active_ = false;
  roi_miss_count_ = 0;
}

void Detector::updateROIForInference()
{
  const bool roi_active =
    fixed_roi_enabled_ &&
    (!roi_distance_gate_enabled_ ||
    (roi_distance_active_ && roi_miss_count_ < 2));
  infer_engine_->setROI(
    roi_active, fixed_roi_.x, fixed_roi_.y,
    fixed_roi_.width, fixed_roi_.height);
}

void Detector::updateROIDistanceGate(
  const cv::Mat& frame, const std::vector<DetectionResult>& results)
{
  if (!fixed_roi_enabled_ || !roi_distance_gate_enabled_) return;

  const DetectionResult* best_target = nullptr;
  double best_center_distance = std::numeric_limits<double>::max();
  for (const auto& result : results) {
    if (!result.has_pose) continue;

    const double cx = result.rect.x + result.rect.width * 0.5;
    const double cy = result.rect.y + result.rect.height * 0.5;
    const double center_distance =
      std::hypot(cx - frame.cols * 0.5, cy - frame.rows * 0.5);
    if (center_distance < best_center_distance) {
      best_center_distance = center_distance;
      best_target = &result;
    }
  }

  if (best_target != nullptr && best_target->distance > roi_start_distance_) {
    roi_distance_active_ = true;
    roi_miss_count_ = 0;
  } else if (roi_distance_active_) {
    ++roi_miss_count_;
    if (roi_miss_count_ >= 2) {
      roi_distance_active_ = false;
      roi_miss_count_ = 0;
    }
  }
}

void Detector::updateCameraMatrix(const std::array<double, 9>& camera_matrix)
{
  pnp_solver_ = std::make_unique<PnPSolver>(camera_matrix);
  RCLCPP_INFO(
    rclcpp::get_logger("Detector"),
    "PnP camera_matrix updated. fx=%.2f fy=%.2f cx=%.2f cy=%.2f",
    camera_matrix[0], camera_matrix[4], camera_matrix[2], camera_matrix[5]);
}

std::vector<DetectionResult> Detector::detect(const cv::Mat& bgr_frame)
{
  if (bgr_frame.empty()) return {};

  updateROIForInference();
  infer_engine_->infer(bgr_frame, detect_color_);
  const auto& raw_objects = infer_engine_->getObjects();

  std::vector<DetectionResult> results;
  results.reserve(raw_objects.size());

  for (const auto& obj : raw_objects) {
    DetectionResult res;
    res.label = obj.label;
    res.prob  = obj.prob;
    res.color = obj.color;

    res.rect = cv::Rect(
      static_cast<int>(obj.rect.x),
      static_cast<int>(obj.rect.y),
      static_cast<int>(obj.rect.width),
      static_cast<int>(obj.rect.height)
    );

    for (int i = 0; i < 8; ++i) res.landmarks[i] = obj.landmarks[i];

    std::vector<cv::Point2f> image_points = {
      cv::Point2f(res.landmarks[0], res.landmarks[1]), // LU
      cv::Point2f(res.landmarks[2], res.landmarks[3]), // LD
      cv::Point2f(res.landmarks[4], res.landmarks[5]), // RD
      cv::Point2f(res.landmarks[6], res.landmarks[7])  // RU
    };

    bool is_large = (res.label == 1 || res.label == 8);
    cv::Mat rvec, tvec;

    if (pnp_solver_->solvePnP(image_points, is_large, rvec, tvec)) {
  res.has_pose = true;
  res.rvec = rvec.clone();
  res.tvec = tvec.clone();

  const double x = tvec.at<double>(0);
  const double y = tvec.at<double>(1);
  const double z = tvec.at<double>(2);

  res.distance = std::sqrt(x * x + y * y + z * z);

  // camera_optical_frame: X右 Y下 Z前
  const double yaw_opt   = std::atan2(x, z);                          // 右为正
  const double pitch_opt = std::atan2(-y, std::sqrt(x * x + z * z));  // 上为正（因为y向下）

//   RCLCPP_INFO(
//     rclcpp::get_logger("Detector"),
//     "tvec(optical)=[%.3f %.3f %.3f] dist=%.3f yaw_opt=%.1fdeg pitch_opt=%.1fdeg",
//     x, y, z, res.distance,
//     yaw_opt * 180.0 / M_PI,
//     pitch_opt * 180.0 / M_PI
//   );
} else {
  // （可选）PnP失败时的节流warn：Detector不是Node，所以用一个静态Clock
  static rclcpp::Clock steady_clock(RCL_STEADY_TIME);
  RCLCPP_WARN_THROTTLE(
    rclcpp::get_logger("Detector"), steady_clock, 1000,
    "solvePnP failed."
  );
}
    results.push_back(res);
  }

  updateROIDistanceGate(bgr_frame, results);
  return results;
}

void Detector::visualize(cv::Mat& frame, const std::vector<DetectionResult>& results)
{
  for (const auto& res : results) {
    cv::Scalar box_color;
    if (res.color == 0) box_color = cv::Scalar(0, 0, 255);
    else if (res.color == 1) box_color = cv::Scalar(255, 0, 0);
    else box_color = cv::Scalar(0, 255, 0);

    for (int i = 0; i < 4; ++i) {
      cv::line(frame,
        cv::Point((int)res.landmarks[2*i], (int)res.landmarks[2*i+1]),
        cv::Point((int)res.landmarks[2*((i+1)%4)], (int)res.landmarks[2*((i+1)%4)+1]),
        box_color, 2);
    }

    std::string label = "ID:" + std::to_string(res.label) + " Conf:" + cv::format("%.2f", res.prob);
    if (res.has_pose) label += " Dist:" + cv::format("%.2fm", res.distance);

    int baseline = 0;
    auto label_size = cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX, 0.6, 1, &baseline);
    cv::rectangle(frame,
      cv::Point(res.rect.x, res.rect.y - label_size.height - 10),
      cv::Point(res.rect.x + label_size.width, res.rect.y),
      box_color, -1);
    cv::putText(frame, label, cv::Point(res.rect.x, res.rect.y - 5),
      cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(255,255,255), 1);

    for (int i = 0; i < 4; ++i) {
      cv::circle(frame,
        cv::Point((int)res.landmarks[2*i], (int)res.landmarks[2*i+1]),
        3, cv::Scalar(0,255,255), -1);
    }
  }

  if (fps_ > 0) {
    std::string fps_str = "FPS: " + cv::format("%.2f", fps_);
    cv::putText(frame, fps_str, cv::Point(20, 40),
      cv::FONT_HERSHEY_DUPLEX, 1.0, cv::Scalar(0,255,0), 2);
  }
}

void Detector::updateFps(double fps) { fps_ = fps; }
}  // namespace rm_auto_aim
