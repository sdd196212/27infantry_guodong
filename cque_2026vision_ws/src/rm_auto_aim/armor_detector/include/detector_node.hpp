#ifndef DETECTOR_NODE_HPP_
#define DETECTOR_NODE_HPP_

#include <memory>
#include <string>
#include <vector>
#include <array>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/create_timer_ros.h>

#include "auto_aim_interfaces/msg/armors.hpp"
#include "auto_aim_interfaces/msg/target.hpp"
#include "detector.hpp"  // 这里已经有了 Detector 类的定义

namespace rm_auto_aim
{

class ArmorDetectorNode : public rclcpp::Node
{
public:
  explicit ArmorDetectorNode(const rclcpp::NodeOptions & options);

private:
  void image_callback(const sensor_msgs::msg::Image::SharedPtr msg);
  void target_callback(const auto_aim_interfaces::msg::Target::SharedPtr msg);
  void draw_prediction(cv::Mat & image, const std_msgs::msg::Header & header);
  void update_camera_matrix_for_image_orientation(int width, int height);

  // Core Components
  std::unique_ptr<Detector> detector_;
  std::array<double, 9> camera_matrix_;
  std::array<double, 9> base_camera_matrix_;
  
  // TF Components
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::string target_frame_;
  
  // Parameter Callback Handle
  rclcpp::Node::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;

  // Subscriptions
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<auto_aim_interfaces::msg::Target>::SharedPtr tracker_target_sub_;
  auto_aim_interfaces::msg::Target::SharedPtr latest_target_;

  // Publishers
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Publisher<auto_aim_interfaces::msg::Armors>::SharedPtr armors_pub_;
  rclcpp::Publisher<auto_aim_interfaces::msg::Target>::SharedPtr target_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr infer_image_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr result_image_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;

  // Visualization Parameters
  std::string marker_frame_;
  double marker_lifetime_sec_;
  double text_height_;
  double text_y_offset_;
  bool draw_prediction_;
  bool rotate_image_180_ = false;
  int image_width_ = 0;
  int image_height_ = 0;

  // Status Tracking
  int frame_count_;
  bool debug_;
  rclcpp::Time last_log_time_;
};

}  // namespace rm_auto_aim

#endif  // DETECTOR_NODE_HPP_
