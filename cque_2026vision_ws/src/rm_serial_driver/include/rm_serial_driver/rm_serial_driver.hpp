// Copyright (c) 2022 ChenJun
// Licensed under the Apache-2.0 License.

#ifndef RM_SERIAL_DRIVER__RM_SERIAL_DRIVER_HPP_
#define RM_SERIAL_DRIVER__RM_SERIAL_DRIVER_HPP_

#include <tf2_ros/transform_broadcaster.h>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/subscription.hpp>
#include <serial_driver/serial_driver.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <visualization_msgs/msg/marker.hpp>

// C++ system
#include <chrono>
#include <cmath>
#include <future>
#include <memory>
#include <mutex>
#include <queue>
#include <string>
#include <thread>
#include <vector>

#include "auto_aim_interfaces/msg/target.hpp"

namespace rm_serial_driver
{
class RMSerialDriver : public rclcpp::Node
{
public:
  explicit RMSerialDriver(const rclcpp::NodeOptions & options);

  ~RMSerialDriver() override;

private:
  void getParams();

  void receiveData();

  void sendData(auto_aim_interfaces::msg::Target::SharedPtr msg);

  void reopenPort();

  void setParam(const rclcpp::Parameter & param);

  void resetTracker();

  // Serial port
  std::unique_ptr<IoContext> owned_ctx_;
  std::string device_name_;
  std::unique_ptr<drivers::serial_driver::SerialPortConfig> device_config_;
  std::unique_ptr<drivers::serial_driver::SerialDriver> serial_driver_;

  // Param client to set detect_colr
  using ResultFuturePtr =
    std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>>;
  bool initial_set_param_ = false;
  uint8_t previous_receive_color_ = 0;
  rclcpp::AsyncParametersClient::SharedPtr detector_param_client_;
  ResultFuturePtr set_param_future_;

  // Service client to reset tracker
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr reset_tracker_client_;

  // Aimimg point receiving from serial port for visualization
  visualization_msgs::msg::Marker aiming_point_;

  // Broadcast tf from odom to gimbal_link
  double timestamp_offset_ = 0;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  rclcpp::Subscription<auto_aim_interfaces::msg::Target>::SharedPtr target_sub_;

  // For debug usage
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr latency_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr bullet_speed_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;

  // Feedback from the control board
  mutable std::mutex feedback_mutex_;
  bool feedback_received_ = false;
  std::chrono::steady_clock::time_point feedback_time_;
  double feedback_bullet_speed_ = 0.0;
  double feedback_gimbal_yaw_ = 0.0;
  double feedback_gimbal_pitch_ = 0.0;

  // Fire-control parameters and command continuity
  bool fire_control_enable_ = true;
  double fallback_bullet_speed_ = 25.0;
  double predict_extra_time_ = 0.0;
  // 角速度反馈阻尼：视觉侧合成的 D 项（默认关闭）
  double gimbal_rate_damping_ = 0.0;   // s
  double damping_max_deg_ = 2.0;       // deg
  double last_fb_yaw_ = 0.0;
  double last_fb_pitch_ = 0.0;
  double fb_yaw_rate_ = 0.0;
  double fb_pitch_rate_ = 0.0;
  bool has_last_fb_ = false;
  std::chrono::steady_clock::time_point last_fb_time_{};
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
    damping_param_cb_;

  // 角速度前馈：视觉把瞄准点的视线角速度随角度一起下发（默认开启）
  bool feedforward_enable_ = true;
  double feedforward_yaw_gain_ = 1.0;      // 前馈增益，1.0 = 直接使用解算值
  double feedforward_pitch_gain_ = 1.0;    // 前馈增益，1.0 = 直接使用解算值
  double feedforward_smoothing_ = 0.5;     // EMA 系数，1.0 = 不平滑
  double feedforward_max_yaw_rate_ = 720.0 * M_PI / 180.0;    // rad/s
  double feedforward_max_pitch_rate_ = 360.0 * M_PI / 180.0;  // rad/s
  double ff_yaw_rate_ = 0.0;
  double ff_pitch_rate_ = 0.0;
  bool has_ff_rate_ = false;
  double near_tolerance_ = 3.0 * M_PI / 180.0;
  double far_tolerance_ = 2.0 * M_PI / 180.0;
  double judge_distance_ = 2.0;
  double max_command_jump_ = 6.0 * M_PI / 180.0;
  double armor_switch_hysteresis_ = 3.0 * M_PI / 180.0;
  double anti_spin_min_speed_ = 2.0;
  double anti_spin_coming_angle_ = 60.0 * M_PI / 180.0;
  double anti_spin_leaving_angle_ = 20.0 * M_PI / 180.0;
  double normal_armor_max_angle_ = 60.0 * M_PI / 180.0;
  double feedback_timeout_ = 0.15;
  int fire_confirm_count_ = 2;
  bool has_previous_command_ = false;
  double previous_command_yaw_ = 0.0;
  double previous_command_pitch_ = 0.0;
  int command_stable_count_ = 0;
  int selected_armor_index_ = 0;
  bool has_selected_armor_index_ = false;
  std::string selected_target_id_;
  std::chrono::steady_clock::time_point tx_last_time_{};
  double tx_fps_ = 0.0;

  std::thread receive_thread_;
};
} // namespace rm_serial_driver

#endif // RM_SERIAL_DRIVER__RM_SERIAL_DRIVER_HPP_
