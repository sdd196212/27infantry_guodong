#include "detector_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/qos.hpp>

#include <sensor_msgs/msg/image.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>  // <-- ADD THIS LINE

#include "auto_aim_interfaces/msg/armor.hpp"
#include "auto_aim_interfaces/msg/armors.hpp"
#include "auto_aim_interfaces/msg/target.hpp"

#include "detector.hpp"
#include "TensorRtInfer.hpp"

using namespace std::chrono_literals;

namespace rm_auto_aim
{

namespace
{

std::string resolveModelPath(const std::string & path)
{
  if (path.empty()) {
    throw std::runtime_error("engine_path is empty");
  }

  const std::filesystem::path model_path(path);
  if (model_path.is_absolute()) {
    return model_path.string();
  }

  const auto package_share = ament_index_cpp::get_package_share_directory("armor_detector");
  return (std::filesystem::path(package_share) / model_path).string();
}

}  // namespace

ArmorDetectorNode::ArmorDetectorNode(const rclcpp::NodeOptions & options)
: Node("armor_detector", options),
  frame_count_(0),
  debug_(false)
{
  // ==================== 参数 ====================
  this->declare_parameter<std::string>(
    "engine_path",
    "Model/tensorrt_model/0526.engine");
  this->declare_parameter<std::string>("device", "GPU");
  this->declare_parameter<int>("detect_color", 0);
  this->declare_parameter<double>("prob_threshold", 0.50);
  this->declare_parameter<double>("nms_threshold", 0.45);
  this->declare_parameter<bool>("debug", false);
  this->declare_parameter<bool>("rotate_image_180", false);
  this->declare_parameter<bool>("use_roi", false);
  this->declare_parameter<int>("roi_x", 0);
  this->declare_parameter<int>("roi_y", 0);
  this->declare_parameter<int>("roi_width", -1);
  this->declare_parameter<int>("roi_height", -1);
  this->declare_parameter<bool>("gate_roi_by_distance", false);
  this->declare_parameter<double>("roi_start_distance", 4.5);

  // 默认仍保留，但你会用 param set 改
  this->declare_parameter<std::vector<double>>(
    "camera_matrix",
    {1333.38, 0.0, 626.21, 0.0, 1333.38, 462.23, 0.0, 0.0, 1.0});

  // 可视化参数
  this->declare_parameter<std::string>("marker_frame", "camera_optical_frame");
  this->declare_parameter<double>("marker_lifetime", 0.2);
  this->declare_parameter<double>("text_height", 0.08);
  this->declare_parameter<double>("text_y_offset", -0.08);
  this->declare_parameter<bool>("draw_prediction", true);

  const std::string configured_engine_path = this->get_parameter("engine_path").as_string();
  const std::string engine_path = resolveModelPath(configured_engine_path);
  const std::string device = this->get_parameter("device").as_string();
  const int detect_color = this->get_parameter("detect_color").as_int();
  const float prob_threshold =
    static_cast<float>(this->get_parameter("prob_threshold").as_double());
  const float nms_threshold =
    static_cast<float>(this->get_parameter("nms_threshold").as_double());
  debug_ = this->get_parameter("debug").as_bool();
  rotate_image_180_ = this->get_parameter("rotate_image_180").as_bool();
  const bool use_roi = this->get_parameter("use_roi").as_bool();
  const int roi_x = this->get_parameter("roi_x").as_int();
  const int roi_y = this->get_parameter("roi_y").as_int();
  const int roi_width = this->get_parameter("roi_width").as_int();
  const int roi_height = this->get_parameter("roi_height").as_int();
  const bool gate_roi_by_distance =
    this->get_parameter("gate_roi_by_distance").as_bool();
  const double roi_start_distance =
    this->get_parameter("roi_start_distance").as_double();

  marker_frame_ = this->get_parameter("marker_frame").as_string();
  marker_lifetime_sec_ = this->get_parameter("marker_lifetime").as_double();
  draw_prediction_ = this->get_parameter("draw_prediction").as_bool();

  target_frame_ = this->declare_parameter<std::string>("target_frame", "odom");


  text_height_ = this->get_parameter("text_height").as_double();
  text_y_offset_ = this->get_parameter("text_y_offset").as_double();

  std::vector<double> camera_matrix_vec = this->get_parameter("camera_matrix").as_double_array();

  RCLCPP_INFO(this->get_logger(), "加载 TensorRT模型: %s", engine_path.c_str());
  RCLCPP_INFO(this->get_logger(), "设备: %s", device.c_str());
  RCLCPP_INFO(this->get_logger(), "检测颜色: %s", (detect_color == 0 ? "红色" : "蓝色"));
  RCLCPP_INFO(this->get_logger(), "RViz Marker frame(param): %s", marker_frame_.c_str());

  // ==================== 相机内参 ====================
  if (camera_matrix_vec.size() == 9) {
    std::copy(camera_matrix_vec.begin(), camera_matrix_vec.end(), camera_matrix_.begin());
  } else {
    RCLCPP_WARN(this->get_logger(), "相机内参数量不正确，使用默认值");
    camera_matrix_ = {1000.0, 0.0, 640.0, 0.0, 1000.0, 512.0, 0.0, 0.0, 1.0};
  }
  base_camera_matrix_ = camera_matrix_;

  RCLCPP_INFO(this->get_logger(), "camera_matrix fx=%.1f fy=%.1f cx=%.1f cy=%.1f",
    camera_matrix_[0], camera_matrix_[4], camera_matrix_[2], camera_matrix_[5]);

  // ==================== 初始化检测器 ====================
  try {
    detector_ = std::make_unique<Detector>(engine_path, device, detect_color, camera_matrix_);
    detector_->setProbThreshold(prob_threshold);
    detector_->setNmsThreshold(nms_threshold);
    detector_->setROI(use_roi, roi_x, roi_y, roi_width, roi_height);
    detector_->setROIDistanceGate(gate_roi_by_distance, roi_start_distance);
    if (use_roi) {
      RCLCPP_INFO(
        this->get_logger(), "ROI enabled: x=%d y=%d width=%d height=%d",
        roi_x, roi_y, roi_width, roi_height);
    } else {
      RCLCPP_INFO(this->get_logger(), "ROI disabled: using full image");
    }
    if (gate_roi_by_distance) {
      RCLCPP_INFO(
        this->get_logger(), "ROI distance gate enabled: start_distance=%.2fm",
        roi_start_distance);
    }
    RCLCPP_INFO(this->get_logger(), "检测器已成功初始化。");
     tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  auto timer_interface = std::make_shared<tf2_ros::CreateTimerROS>(
    this->get_node_base_interface(), this->get_node_timers_interface());
  tf_buffer_->setCreateTimerInterface(timer_interface);
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  RCLCPP_INFO(this->get_logger(), "Marker target frame: %s", target_frame_.c_str());
  
  } catch (const std::exception & e) {
    RCLCPP_FATAL(this->get_logger(), "初始化检测器失败: %s", e.what());
    rclcpp::shutdown();
    return;
  }

  // ✅ 参数动态更新：camera_matrix 改了立即生效
  param_cb_handle_ = this->add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter>& params) {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = true;

      for (const auto& p : params) {
        if (p.get_name() == "camera_matrix") {
          auto v = p.as_double_array();
          if (v.size() != 9) {
            result.successful = false;
            result.reason = "camera_matrix must have 9 elements";
            return result;
          }
          std::array<double, 9> K{};
          std::copy(v.begin(), v.end(), K.begin());
          base_camera_matrix_ = K;
          if (image_width_ > 0 && image_height_ > 0) {
            update_camera_matrix_for_image_orientation(image_width_, image_height_);
          } else {
            camera_matrix_ = K;
            if (detector_) detector_->updateCameraMatrix(camera_matrix_);
          }

          RCLCPP_WARN(this->get_logger(),
            "camera_matrix updated: fx=%.1f fy=%.1f cx=%.1f cy=%.1f",
            camera_matrix_[0], camera_matrix_[4], camera_matrix_[2], camera_matrix_[5]);
        }
        else if(p.get_name() == "detect_color") {
          int new_color = p.as_int();
          detector_->setDetctColor(new_color);
        }
        else if (p.get_name() == "rotate_image_180") {
          rotate_image_180_ = p.as_bool();
          if (image_width_ > 0 && image_height_ > 0) {
            update_camera_matrix_for_image_orientation(image_width_, image_height_);
          }
        }
      }
      return result;
    });

  // ==================== 订阅图像 ====================
  auto image_qos = rclcpp::SensorDataQoS().keep_last(1);
  image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
    "/image_raw",
    image_qos,
    std::bind(&ArmorDetectorNode::image_callback, this, std::placeholders::_1));

  tracker_target_sub_ = this->create_subscription<auto_aim_interfaces::msg::Target>(
    "/tracker/target", rclcpp::SensorDataQoS(),
    std::bind(&ArmorDetectorNode::target_callback, this, std::placeholders::_1));

  // ==================== 发布 MarkerArray ====================
  rclcpp::QoS marker_qos(rclcpp::KeepLast(10));
  marker_qos.reliable();
  marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
    "/detector/armor", marker_qos);

  // ==================== 发布 Armors ====================
  armors_pub_ = this->create_publisher<auto_aim_interfaces::msg::Armors>(
    "/detector/armors", rclcpp::SensorDataQoS());

  // ==================== 发布 Target ====================
  
  target_pub_ = this->create_publisher<auto_aim_interfaces::msg::Target>(
    "/detector/target", rclcpp::SensorDataQoS());

  // ==================== 发布两张图（infer/result） ====================
  infer_image_pub_ = this->create_publisher<sensor_msgs::msg::Image>(
    "/detector/infer_image", rclcpp::SensorDataQoS());
  result_image_pub_ = this->create_publisher<sensor_msgs::msg::Image>(
    "/detector/result_image", rclcpp::SensorDataQoS());

  if (debug_) {
    image_pub_ = this->create_publisher<sensor_msgs::msg::Image>(
      "/detector/debug_image", rclcpp::SensorDataQoS());
  }

  last_log_time_ = this->now();
  RCLCPP_INFO(this->get_logger(), "节点已初始化。等待 '/image_raw' 图像...");
}

void ArmorDetectorNode::target_callback(
  const auto_aim_interfaces::msg::Target::SharedPtr msg)
{
  latest_target_ = msg->tracking ? msg : nullptr;
}

void ArmorDetectorNode::draw_prediction(
  cv::Mat & image, const std_msgs::msg::Header & header)
{
  if (!draw_prediction_ || !latest_target_ || !latest_target_->tracking || image.empty()) {
    return;
  }

  const rclcpp::Time target_time(latest_target_->header.stamp);
  const rclcpp::Time image_time(header.stamp);
  if (target_time > image_time && (target_time - image_time).seconds() > 0.25) {
    return;
  }
  if (image_time > target_time && (image_time - target_time).seconds() > 0.25) {
    return;
  }

  geometry_msgs::msg::PoseStamped predicted_in_target;
  predicted_in_target.header = latest_target_->header;
  predicted_in_target.pose.position = latest_target_->predicted_position;
  predicted_in_target.pose.orientation.w = 1.0;

  geometry_msgs::msg::PoseStamped predicted_in_camera;
  try {
    predicted_in_camera = tf_buffer_->transform(predicted_in_target, header.frame_id);
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 1000, "Prediction transform failed: %s", ex.what());
    return;
  }

  const double x = predicted_in_camera.pose.position.x;
  const double y = predicted_in_camera.pose.position.y;
  const double z = predicted_in_camera.pose.position.z;
  if (z <= 0.05) {
    return;
  }

  const int u = static_cast<int>(camera_matrix_[0] * x / z + camera_matrix_[2]);
  const int v = static_cast<int>(camera_matrix_[4] * y / z + camera_matrix_[5]);
  if (u < 0 || v < 0 || u >= image.cols || v >= image.rows) {
    return;
  }

  const cv::Point predicted_pixel(u, v);
  const cv::Scalar yellow(0, 255, 255);
  const cv::Scalar black(0, 0, 0);
  const int projected_radius =
    std::clamp(static_cast<int>(0.09 * camera_matrix_[0] / z), 12, 80);

  // Keep the predicted hit point visible on both bright and dark backgrounds.
  cv::circle(image, predicted_pixel, 7, black, cv::FILLED, cv::LINE_AA);
  cv::circle(image, predicted_pixel, 4, yellow, cv::FILLED, cv::LINE_AA);
  cv::circle(image, predicted_pixel, projected_radius + 2, black, 4, cv::LINE_AA);
  cv::circle(image, predicted_pixel, projected_radius, yellow, 2, cv::LINE_AA);
  cv::drawMarker(image, predicted_pixel, black, cv::MARKER_CROSS, 34, 5, cv::LINE_AA);
  cv::drawMarker(image, predicted_pixel, yellow, cv::MARKER_CROSS, 34, 2, cv::LINE_AA);
  cv::line(
    image, {image.cols / 2, image.rows / 2}, predicted_pixel, yellow, 1, cv::LINE_AA);

  const std::string text =
    "PRED A" + std::to_string(latest_target_->predicted_armor_index) + " " +
    std::to_string(static_cast<int>(latest_target_->fly_time * 1000.0)) + " ms";
  const cv::Point text_position(
    std::clamp(u - 60, 0, std::max(0, image.cols - 220)),
    std::clamp(v - projected_radius - 12, 22, std::max(22, image.rows - 8)));
  cv::putText(
    image, text, text_position, cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(0, 0, 0), 3,
    cv::LINE_AA);
  cv::putText(
    image, text, text_position, cv::FONT_HERSHEY_SIMPLEX, 0.55, yellow, 1, cv::LINE_AA);
}

void ArmorDetectorNode::image_callback(const sensor_msgs::msg::Image::SharedPtr msg)
{
  cv::Mat rgb_frame, bgr_frame;
  try {
    auto cv_ptr = cv_bridge::toCvCopy(msg, "rgb8");
    rgb_frame = cv_ptr->image;
    cv::cvtColor(rgb_frame, bgr_frame, cv::COLOR_RGB2BGR);
  } catch (const cv_bridge::Exception & e) {
    RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
    return;
  }

  if (bgr_frame.empty()) return;

  if (bgr_frame.cols != image_width_ || bgr_frame.rows != image_height_) {
    update_camera_matrix_for_image_orientation(bgr_frame.cols, bgr_frame.rows);
  }
  if (rotate_image_180_) {
    cv::rotate(bgr_frame, bgr_frame, cv::ROTATE_180);
  }

  const auto results = detector_->detect(bgr_frame);

  const std::string frame_id = marker_frame_;
  const auto lifetime = rclcpp::Duration::from_seconds(marker_lifetime_sec_);

  // ================== 1) 发布 Armors ==================
  auto_aim_interfaces::msg::Armors armors_msg;
  armors_msg.header.stamp = msg->header.stamp;
  armors_msg.header.frame_id = frame_id;

  for (const auto & res : results) {
    if (!res.has_pose) continue;

    auto_aim_interfaces::msg::Armor armor;
    armor.number = std::to_string(res.label);

    const bool is_large = (res.label == 1 || res.label == 8);
    armor.type = is_large ? "large" : "small";

    const double cx = (res.rect.x + res.rect.width / 2.0);
    const double cy = (res.rect.y + res.rect.height / 2.0);
    const double img_cx = camera_matrix_[2];
    const double img_cy = camera_matrix_[5];
    armor.distance_to_image_center = static_cast<float>(
      std::sqrt((cx - img_cx) * (cx - img_cx) + (cy - img_cy) * (cy - img_cy)));

    // 位姿
    armor.pose.position.x = res.tvec.at<double>(0);
    armor.pose.position.y = res.tvec.at<double>(1);
    armor.pose.position.z = res.tvec.at<double>(2);

    // orientation（可以保留）
    cv::Mat rot_mat;
    cv::Rodrigues(res.rvec, rot_mat);
    tf2::Matrix3x3 tf_rot(
      rot_mat.at<double>(0, 0), rot_mat.at<double>(0, 1), rot_mat.at<double>(0, 2),
      rot_mat.at<double>(1, 0), rot_mat.at<double>(1, 1), rot_mat.at<double>(1, 2),
      rot_mat.at<double>(2, 0), rot_mat.at<double>(2, 1), rot_mat.at<double>(2, 2));
    tf2::Quaternion q;
    tf_rot.getRotation(q);

    armor.pose.orientation.w = q.getW();
    armor.pose.orientation.x = q.getX();
    armor.pose.orientation.y = q.getY();
    armor.pose.orientation.z = q.getZ();

    armors_msg.armors.push_back(armor);
  }

  armors_pub_->publish(armors_msg);

  // ================== 2) MarkerArray ==================
  // 🔥 MarkerArray 在 odom 下发布
  visualization_msgs::msg::MarkerArray marker_array;
  
  visualization_msgs::msg::Marker delete_all;
  delete_all.header.stamp = msg->header.stamp;
  delete_all.header.frame_id = target_frame_;  // "odom"
  delete_all.action = visualization_msgs::msg::Marker::DELETEALL;
  marker_array.markers.push_back(delete_all);

  int marker_id = 0;
  for (const auto & armor : armors_msg.armors) {
    // 🔥 变换到 odom
    geometry_msgs::msg::PoseStamped pose_in;
    pose_in.header = armors_msg.header;  // camera_optical_frame
    pose_in.pose = armor.pose;

    geometry_msgs::msg::PoseStamped pose_odom;
    try {
pose_odom = tf_buffer_->transform(pose_in, target_frame_);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
        "Transform failed: %s", ex.what());
      continue;
    }

// 创建 marker（在 odom 下）
visualization_msgs::msg::Marker cube;
cube.header.stamp = msg->header.stamp;
cube.header.frame_id = target_frame_;  // "odom"
cube.ns = "armors";
cube.id = marker_id++;
cube.type = visualization_msgs::msg::Marker::CUBE;
cube.action = visualization_msgs::msg::Marker::ADD;
cube.pose = pose_odom.pose;


double yaw = std::atan2(cube.pose.position.y, cube.pose.position.x) + M_PI;
tf2::Quaternion q;
q.setRPY(0, 0, yaw + M_PI);  // 加 PI 让装甲板面向原点
cube.pose.orientation.x = q.getX();
cube.pose.orientation.y = q.getY();
cube.pose.orientation.z = q.getZ();
cube.pose.orientation.w = q.getW();

const bool is_large = (armor.type == "large");
cube.scale.x = 0.020;                      // 厚度
cube.scale.y = is_large ? 0.230 : 0.135;   // 宽度
cube.scale.z = is_large ? 0.056 : 0.056;   // 高度

    cube.color.a = 0.8;
    cube.color.r = 1.0;
    cube.color.g = 1.0;
    cube.color.b = 1.0;

    cube.lifetime = lifetime;
    marker_array.markers.push_back(cube);

    visualization_msgs::msg::Marker text;
    text.header.stamp = msg->header.stamp;
    text.header.frame_id = target_frame_;  // ✅ 使用 odom
    text.ns = "armor_text";
    text.id = marker_id++;
    text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    text.action = visualization_msgs::msg::Marker::ADD;
    text.pose = pose_odom.pose;  // ✅ 使用变换后的坐标
    text.pose.position.y += text_y_offset_;
    text.pose.orientation.w = 1.0;
    text.scale.z = text_height_;
    text.color.a = 1.0;
    text.color.r = 1.0;
    text.color.g = 1.0;
    text.color.b = 1.0;
    text.text = "id=" + armor.number;
    text.lifetime = lifetime;
    marker_array.markers.push_back(text);
  }

  marker_pub_->publish(marker_array);

  // ================== 3) Target ==================
  if (!armors_msg.armors.empty()) {
    auto closest = std::min_element(
      armors_msg.armors.begin(),
      armors_msg.armors.end(),
      [](const auto & a, const auto & b) {
        return a.distance_to_image_center < b.distance_to_image_center;
      });

    auto_aim_interfaces::msg::Target target_msg;
    target_msg.header = armors_msg.header;
    target_msg.tracking = true;
    target_msg.id = closest->number;
    target_msg.armors_num = static_cast<uint8_t>(armors_msg.armors.size());
    target_msg.position = closest->pose.position;

    target_msg.velocity.x = 0.0;
    target_msg.velocity.y = 0.0;
    target_msg.velocity.z = 0.0;
    target_msg.yaw = 0.0;
    target_msg.v_yaw = 0.0;
    target_msg.radius_1 = 0.0;
    target_msg.radius_2 = 0.0;
    target_msg.dz = 0.0;

    target_pub_->publish(target_msg);
  }

  // ================== 4) result_img ==================
  {
    cv::Mat result_bgr = bgr_frame.clone();
    detector_->visualize(result_bgr, results);
    draw_prediction(result_bgr, msg->header);

    cv::Mat result_rgb;
    cv::cvtColor(result_bgr, result_rgb, cv::COLOR_BGR2RGB);
    auto result_msg = cv_bridge::CvImage(msg->header, "rgb8", result_rgb).toImageMsg();
    result_image_pub_->publish(*result_msg);
  }

  // ================== 5) infer_img ==================
  {
    cv::Mat infer_bgr;
    cv::resize(bgr_frame, infer_bgr, cv::Size(TensorRtInfer::IMAGE_WIDTH, TensorRtInfer::IMAGE_HEIGHT));
    cv::Mat infer_rgb;
    cv::cvtColor(infer_bgr, infer_rgb, cv::COLOR_BGR2RGB);
    auto infer_msg = cv_bridge::CvImage(msg->header, "rgb8", infer_rgb).toImageMsg();
    infer_image_pub_->publish(*infer_msg);
  }

  if (debug_ && image_pub_ != nullptr) {
    cv::Mat dbg = bgr_frame.clone();
    detector_->visualize(dbg, results);
    draw_prediction(dbg, msg->header);
    cv::Mat output_rgb;
    cv::cvtColor(dbg, output_rgb, cv::COLOR_BGR2RGB);
    auto output_msg = cv_bridge::CvImage(msg->header, "rgb8", output_rgb).toImageMsg();
    image_pub_->publish(*output_msg);
  }

  frame_count_++;
  auto now = this->now();
  const double elapsed = (now - last_log_time_).seconds();
  if (elapsed > 1.0) {
    frame_count_ = 0;
    last_log_time_ = now;
  }
}

void ArmorDetectorNode::update_camera_matrix_for_image_orientation(
  int width, int height)
{
  image_width_ = width;
  image_height_ = height;

  std::array<double, 9> updated = base_camera_matrix_;
  if (rotate_image_180_) {
    updated[2] = static_cast<double>(width - 1) - updated[2];
    updated[5] = static_cast<double>(height - 1) - updated[5];
  }
  if (updated == camera_matrix_) return;

  camera_matrix_ = updated;
  if (detector_) detector_->updateCameraMatrix(camera_matrix_);
  RCLCPP_INFO(
    this->get_logger(),
    "Image rotation %s: %dx%d, camera cx=%.2f cy=%.2f",
    rotate_image_180_ ? "enabled" : "disabled",
    width, height, camera_matrix_[2], camera_matrix_[5]);
}

}  // namespace rm_auto_aim

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(rm_auto_aim::ArmorDetectorNode)
