// Copyright (c) 2022 ChenJun
// Licensed under the Apache-2.0 License.

#include <tf2/LinearMath/Quaternion.h>

#include <rclcpp/logging.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/utilities.hpp>
#include <serial_driver/serial_driver.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

// C++ system
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <iomanip>
#include <limits>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "rm_serial_driver/crc.hpp"
#include "rm_serial_driver/packet.hpp"
#include "rm_serial_driver/serial_stream.hpp"
#include "rm_serial_driver/rm_serial_driver.hpp"

namespace rm_serial_driver
{

namespace
{

constexpr double kGravity = 9.7833;

double shortestAngle(double from, double to)
{
  double delta = std::fmod(to - from + M_PI, 2.0 * M_PI);
  if (delta < 0.0) {
    delta += 2.0 * M_PI;
  }
  return delta - M_PI;
}

struct Point3
{
  double x;
  double y;
  double z;
};

Point3 armorPositionAt(
  const auto_aim_interfaces::msg::Target & target,
  double future_time, int armor_index)
{
  const int armors_num = std::max(1, target.armors_num);
  const double center_x = target.position.x + target.velocity.x * future_time;
  const double center_y = target.position.y + target.velocity.y * future_time;
  const double center_z = target.position.z + target.velocity.z * future_time;
  const double yaw =
    target.yaw + target.v_yaw * future_time +
    armor_index * (2.0 * M_PI / static_cast<double>(armors_num));
  const bool second_pair = armors_num == 4 && armor_index % 2 == 1;
  const double radius = second_pair ? target.radius_2 : target.radius_1;
  const double z = center_z + (second_pair ? target.dz : 0.0);
  return {center_x - radius * std::cos(yaw), center_y - radius * std::sin(yaw),
    z};
}

bool ballisticPitch(
  double speed, double horizontal_distance, double height,
  double & pitch, double & fly_time)
{
  if (speed < 1.0 || horizontal_distance < 1e-3) {
    return false;
  }

  const double a = kGravity * horizontal_distance * horizontal_distance /
    (2.0 * speed * speed);
  const double b = -horizontal_distance;
  const double c = a + height;
  const double delta = b * b - 4.0 * a * c;
  if (delta < 0.0) {
    return false;
  }

  const double root = std::sqrt(delta);
  const double pitch_1 = std::atan((-b + root) / (2.0 * a));
  const double pitch_2 = std::atan((-b - root) / (2.0 * a));
  const double time_1 = horizontal_distance / (speed * std::cos(pitch_1));
  const double time_2 = horizontal_distance / (speed * std::cos(pitch_2));
  if (time_1 < time_2) {
    pitch = pitch_1;
    fly_time = time_1;
  } else {
    pitch = pitch_2;
    fly_time = time_2;
  }
  return std::isfinite(pitch) && std::isfinite(fly_time);
}

struct AimSolution
{
  Point3 point;
  double yaw = 0.0;
  double pitch = 0.0;
  double fly_time = 0.0;
  double prediction_time = 0.0;
  double armor_yaw = 0.0;
  int armor_index = 0;
};

constexpr double kFeedforwardDiffStep = 1e-3;  // s，视线角速度差分步长

// 瞄准点视线角速度：对目标运动模型做前向差分，同时包含平移与自旋
void aimRates(
  const auto_aim_interfaces::msg::Target & target,
  const AimSolution & solution, double step,
  double & yaw_rate, double & pitch_rate)
{
  const Point3 point =
    armorPositionAt(target, solution.prediction_time, solution.armor_index);
  const Point3 next_point =
    armorPositionAt(
    target, solution.prediction_time + step, solution.armor_index);

  const double yaw = std::atan2(point.y, point.x);
  const double next_yaw = std::atan2(next_point.y, next_point.x);
  const double pitch = std::atan2(point.z, std::hypot(point.x, point.y));
  const double next_pitch =
    std::atan2(next_point.z, std::hypot(next_point.x, next_point.y));

  yaw_rate = shortestAngle(yaw, next_yaw) / step;
  pitch_rate = (next_pitch - pitch) / step;
}

bool solveArmorAim(
  const auto_aim_interfaces::msg::Target & target,
  int armor_index, double speed, double command_delay,
  AimSolution & solution)
{
  Point3 point = armorPositionAt(target, command_delay, armor_index);
  double fly_time = std::atan2(point.z, std::hypot(point.x, point.y));
  double solved_time = 0.0;
  if (!ballisticPitch(
      speed, std::hypot(point.x, point.y), point.z, fly_time,
      solved_time))
  {
    return false;
  }

  for (int iteration = 0; iteration < 8; ++iteration) {
    const double next_time = std::min(command_delay + solved_time, 0.4);
    point = armorPositionAt(target, next_time, armor_index);

    double next_pitch = fly_time;
    double next_solved_time = solved_time;
    if (!ballisticPitch(
        speed, std::hypot(point.x, point.y), point.z,
        next_pitch, next_solved_time))
    {
      return false;
    }

    fly_time = next_pitch;
    if (std::abs(next_solved_time - solved_time) < 1e-3) {
      solved_time = next_solved_time;
      break;
    }
    solved_time = next_solved_time;
  }

  const double prediction_time = std::min(command_delay + solved_time, 0.4);
  point = armorPositionAt(target, prediction_time, armor_index);
  if (!ballisticPitch(
      speed, std::hypot(point.x, point.y), point.z, fly_time,
      solved_time))
  {
    return false;
  }

  solution.point = point;
  solution.yaw = std::atan2(point.y, point.x);
  solution.pitch = fly_time;
  solution.fly_time = solved_time;
  solution.prediction_time = prediction_time;
  solution.armor_yaw =
    target.yaw + target.v_yaw * prediction_time +
    armor_index *
    (2.0 * M_PI / static_cast<double>(std::max(1, target.armors_num)));
  solution.armor_index = armor_index;
  return true;
}

bool armorWithinAimWindow(
  const auto_aim_interfaces::msg::Target & target,
  const AimSolution & solution,
  double anti_spin_min_speed, double coming_angle,
  double leaving_angle, double normal_max_angle)
{
  const double center_x =
    target.position.x + target.velocity.x * solution.prediction_time;
  const double center_y =
    target.position.y + target.velocity.y * solution.prediction_time;
  const double center_yaw = std::atan2(center_y, center_x);
  const double delta_angle = shortestAngle(center_yaw, solution.armor_yaw);

  if (std::abs(target.v_yaw) <= anti_spin_min_speed) {
    return std::abs(delta_angle) <= normal_max_angle;
  }

  if (target.v_yaw > 0.0) {
    return delta_angle >= -coming_angle && delta_angle < leaving_angle;
  }
  return delta_angle > -leaving_angle && delta_angle <= coming_angle;
}

} // namespace

RMSerialDriver::RMSerialDriver(const rclcpp::NodeOptions & options)
: Node("rm_serial_driver", options), owned_ctx_{new IoContext(2)},
  serial_driver_{new drivers::serial_driver::SerialDriver(*owned_ctx_)}
{
  RCLCPP_INFO(get_logger(), "Start RMSerialDriver!");

  getParams();

  // 阻尼参数在线可调（ros2 param set 立即生效）
  damping_param_cb_ = this->add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & params) {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = true;
      for (const auto & p : params) {
        if (p.get_name() == "gimbal_rate_damping") {
          gimbal_rate_damping_ = p.as_double();
        } else if (p.get_name() == "damping_max_deg") {
          damping_max_deg_ = p.as_double();
        } else if (p.get_name() == "feedforward_enable") {
          feedforward_enable_ = p.as_bool();
        } else if (p.get_name() == "feedforward_yaw_gain") {
          feedforward_yaw_gain_ = p.as_double();
        } else if (p.get_name() == "feedforward_pitch_gain") {
          feedforward_pitch_gain_ = p.as_double();
        } else if (p.get_name() == "feedforward_smoothing") {
          feedforward_smoothing_ = p.as_double();
        } else if (p.get_name() == "feedforward_max_yaw_rate_deg") {
          feedforward_max_yaw_rate_ = p.as_double() * M_PI / 180.0;
        } else if (p.get_name() == "feedforward_max_pitch_rate_deg") {
          feedforward_max_pitch_rate_ = p.as_double() * M_PI / 180.0;
        }
      }
      return result;
    });

  // TF broadcaster
  timestamp_offset_ = this->declare_parameter("timestamp_offset", 0.0);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  // Create Publisher
  latency_pub_ = this->create_publisher<std_msgs::msg::Float64>("/latency", 10);
  bullet_speed_pub_ =
    this->create_publisher<std_msgs::msg::Float64>("/bullet_speed", 10);
  marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>(
    "/aiming_point", 10);

  // Detect parameter client
  detector_param_client_ =
    std::make_shared<rclcpp::AsyncParametersClient>(this, "armor_detector");

  // Tracker reset service client
  reset_tracker_client_ =
    this->create_client<std_srvs::srv::Trigger>("/tracker/reset");

  try {
    RCLCPP_INFO(
      get_logger(), "Serial stream v2: device=%s, RX=%zu, TX=%zu, CRC=A001/FFFF/FFFF high-first",
      device_name_.c_str(), sizeof(ReceivePacket), sizeof(SendPacket));
    serial_driver_->init_port(device_name_, *device_config_);
    if (!serial_driver_->port()->is_open()) {
      serial_driver_->port()->open();
      receive_thread_ = std::thread(&RMSerialDriver::receiveData, this);
    }
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(
      get_logger(), "Error creating serial port: %s - %s",
      device_name_.c_str(), ex.what());
    throw ex;
  }

  aiming_point_.header.frame_id = "odom";
  aiming_point_.ns = "aiming_point";
  aiming_point_.type = visualization_msgs::msg::Marker::SPHERE;
  aiming_point_.action = visualization_msgs::msg::Marker::ADD;
  aiming_point_.scale.x = aiming_point_.scale.y = aiming_point_.scale.z = 0.12;
  aiming_point_.color.r = 1.0;
  aiming_point_.color.g = 1.0;
  aiming_point_.color.b = 1.0;
  aiming_point_.color.a = 1.0;
  aiming_point_.lifetime = rclcpp::Duration::from_seconds(0.1);

  // Create Subscription
  target_sub_ = this->create_subscription<auto_aim_interfaces::msg::Target>(
    "/tracker/target", rclcpp::SensorDataQoS(),
    std::bind(&RMSerialDriver::sendData, this, std::placeholders::_1));
}

RMSerialDriver::~RMSerialDriver()
{
  if (receive_thread_.joinable()) {
    receive_thread_.join();
  }

  if (serial_driver_->port()->is_open()) {
    serial_driver_->port()->close();
  }

  if (owned_ctx_) {
    owned_ctx_->waitForExit();
  }
}

void RMSerialDriver::receiveData()
{
  FeedbackStreamParser parser;
  std::vector<uint8_t> data(256);

  while (rclcpp::ok()) {
    try {
      // receive() calls read_some: only the returned bytes are new data.
      const size_t received = serial_driver_->port()->receive(data);
      if (received > data.size()) {
        throw std::runtime_error("Serial receive returned an invalid length");
      }
      const uint64_t previous_crc_errors = parser.stats().crc_errors;
      for (size_t index = 0; index < received; ++index) {
        ReceivePacket packet;
        if (!parser.push(data[index], packet)) {
          continue;
        }
        {
          std::lock_guard<std::mutex> lock(feedback_mutex_);
          feedback_received_ = true;
          feedback_time_ = std::chrono::steady_clock::now();
          feedback_bullet_speed_ = packet.bullet_speed;
          feedback_gimbal_yaw_ = packet.gimbal_yaw;
          feedback_gimbal_pitch_ = packet.gimbal_pitch;
        }

        std_msgs::msg::Float64 bullet_speed_msg;
        bullet_speed_msg.data = packet.bullet_speed;
        bullet_speed_pub_->publish(bullet_speed_msg);

        if (!initial_set_param_ || packet.detect_color != previous_receive_color_) {
          setParam(rclcpp::Parameter("detect_color", packet.detect_color));
          previous_receive_color_ = packet.detect_color;
        }
        if (packet.reset_tracker) {
          resetTracker();
        }
      }
      if (parser.stats().crc_errors != previous_crc_errors) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 1000,
          "Serial RX CRC mismatch: count=%llu, candidate=[%s]",
          static_cast<unsigned long long>(parser.stats().crc_errors),
          parser.lastBadFrameHex().c_str());
      }
      if (received) {
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "Serial RX: bytes=%llu valid=%llu CRC=%llu discarded=%llu",
          static_cast<unsigned long long>(parser.stats().received_bytes),
          static_cast<unsigned long long>(parser.stats().valid_frames),
          static_cast<unsigned long long>(parser.stats().crc_errors),
          static_cast<unsigned long long>(parser.stats().discarded_bytes));
      }
    } catch (const std::exception & ex) {
      parser.reset();
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "Error while receiving data: %s", ex.what());
      reopenPort();
    }
  }
}

void RMSerialDriver::sendData(
  const auto_aim_interfaces::msg::Target::SharedPtr msg)
{
  const static std::map<std::string, uint8_t> id_unit8_map{
    {"", 0}, {"outpost", 0}, {"0", 6}, {"1", 1}, {"2", 2},
    {"3", 3}, {"4", 4}, {"5", 5}, {"6", 0}, {"7", 7},
    {"8", 7}, {"guard", 6}, {"base", 7}};

  try {
    const auto id_it = id_unit8_map.find(msg->id);
    if (id_it == id_unit8_map.end()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Unknown target id '%s', skip TX", msg->id.c_str());
      return;
    }

    SendPacket packet;
    packet.tracking = msg->tracking;
    packet.fire = false;
    packet.id = id_it->second;
    packet.armors_num = msg->armors_num;

    bool feedback_fresh = false;
    double bullet_speed = fallback_bullet_speed_;
    double gimbal_yaw = 0.0;
    double gimbal_pitch = 0.0;
    {
      std::lock_guard<std::mutex> lock(feedback_mutex_);
      if (feedback_received_) {
        const double age =
          std::chrono::duration<double>(
          std::chrono::steady_clock::now() -
          feedback_time_)
          .count();
        feedback_fresh = age < feedback_timeout_;
        gimbal_yaw = feedback_gimbal_yaw_;
        gimbal_pitch = feedback_gimbal_pitch_;
        if (feedback_bullet_speed_ >= 10.0 && feedback_bullet_speed_ <= 30.0) {
          bullet_speed = feedback_bullet_speed_;
        }
      }
    }

    if (!std::isfinite(bullet_speed) || bullet_speed < 10.0 ||
      bullet_speed > 30.0)
    {
      bullet_speed = fallback_bullet_speed_;
    }

    if (selected_target_id_ != msg->id) {
      selected_target_id_ = msg->id;
      selected_armor_index_ = 0;
      has_selected_armor_index_ = false;
    }

    const double image_age =
      std::max(0.0, (this->now() - msg->header.stamp).seconds());
    const double command_delay = std::clamp(
      image_age + timestamp_offset_ + predict_extra_time_, 0.0, 0.05);

    double aim_yaw = 0.0;
    double ballistic_pitch = 0.0;
    double fly_time = 0.0;
    bool aim_solved = false;
    AimSolution best_solution;

    if (msg->tracking) {
      const int armors_num = std::max(1, msg->armors_num);
      double best_score = std::numeric_limits<double>::max();
      bool preferred_solution_valid = false;
      AimSolution preferred_solution;

      for (int index = 0; index < armors_num; ++index) {
        AimSolution solution;
        if (!solveArmorAim(
            *msg, index, bullet_speed, command_delay,
            solution))
        {
          continue;
        }
        if (!armorWithinAimWindow(
            *msg, solution, anti_spin_min_speed_, anti_spin_coming_angle_,
            anti_spin_leaving_angle_, normal_armor_max_angle_))
        {
          continue;
        }

        const double score =
          feedback_fresh ? std::abs(shortestAngle(gimbal_yaw, solution.yaw)) :
          std::abs(solution.yaw);
        if (score < best_score) {
          best_score = score;
          best_solution = solution;
        }
        if (has_selected_armor_index_ && index == selected_armor_index_) {
          preferred_solution = solution;
          preferred_solution_valid = true;
        }
      }

      if (best_score < std::numeric_limits<double>::max()) {
        if (preferred_solution_valid) {
          const double preferred_score =
            feedback_fresh ?
            std::abs(shortestAngle(gimbal_yaw, preferred_solution.yaw)) :
            std::abs(preferred_solution.yaw);
          if (preferred_score <= best_score + armor_switch_hysteresis_) {
            best_solution = preferred_solution;
          }
        }

        selected_armor_index_ = best_solution.armor_index;
        has_selected_armor_index_ = true;
        aim_yaw = best_solution.yaw;
        ballistic_pitch = best_solution.pitch;
        fly_time = best_solution.fly_time;
        aim_solved = true;
      }
    }

    // ---- 角速度反馈阻尼：云台自己在动时把设定值往回收（默认 0 = 关闭）----
    if (feedback_fresh && gimbal_rate_damping_ > 0.0) {
      const auto now_tp = std::chrono::steady_clock::now();
      if (has_last_fb_) {
        const double dt = std::clamp(
          std::chrono::duration<double>(now_tp - last_fb_time_).count(),
          1e-4, 0.05);
        const double raw_yaw_rate =
          shortestAngle(last_fb_yaw_, gimbal_yaw) / dt;
        const double raw_pitch_rate = (gimbal_pitch - last_fb_pitch_) / dt;
        constexpr double alpha = 0.3;
        fb_yaw_rate_ = alpha * raw_yaw_rate + (1.0 - alpha) * fb_yaw_rate_;
        fb_pitch_rate_ =
          alpha * raw_pitch_rate + (1.0 - alpha) * fb_pitch_rate_;
      }
      last_fb_yaw_ = gimbal_yaw;
      last_fb_pitch_ = gimbal_pitch;
      last_fb_time_ = now_tp;
      has_last_fb_ = true;

      const double max_corr = damping_max_deg_ * M_PI / 180.0;
      aim_yaw += std::clamp(
        -gimbal_rate_damping_ * fb_yaw_rate_, -max_corr, max_corr);
      ballistic_pitch += std::clamp(
        -gimbal_rate_damping_ * fb_pitch_rate_, -max_corr, max_corr);
    }

    // ---- 角速度前馈：瞄准点视线角速度随角度一起下发（默认开启）----
    double yaw_rate_ff = 0.0;
    double pitch_rate_ff = 0.0;
    if (feedforward_enable_ && aim_solved) {
      double raw_yaw_rate = 0.0;
      double raw_pitch_rate = 0.0;
      aimRates(*msg, best_solution, kFeedforwardDiffStep, raw_yaw_rate,
        raw_pitch_rate);

      if (has_ff_rate_) {
        const double alpha = std::clamp(feedforward_smoothing_, 0.0, 1.0);
        ff_yaw_rate_ = alpha * raw_yaw_rate + (1.0 - alpha) * ff_yaw_rate_;
        ff_pitch_rate_ =
          alpha * raw_pitch_rate + (1.0 - alpha) * ff_pitch_rate_;
      } else {
        ff_yaw_rate_ = raw_yaw_rate;
        ff_pitch_rate_ = raw_pitch_rate;
        has_ff_rate_ = true;
      }

      yaw_rate_ff = std::clamp(
        feedforward_yaw_gain_ * ff_yaw_rate_, -feedforward_max_yaw_rate_,
        feedforward_max_yaw_rate_);
      pitch_rate_ff = std::clamp(
        feedforward_pitch_gain_ * ff_pitch_rate_, -feedforward_max_pitch_rate_,
        feedforward_max_pitch_rate_);
    } else {
      has_ff_rate_ = false;
      ff_yaw_rate_ = 0.0;
      ff_pitch_rate_ = 0.0;
    }

    if (!std::isfinite(yaw_rate_ff)) {
      yaw_rate_ff = 0.0;
    }
    if (!std::isfinite(pitch_rate_ff)) {
      pitch_rate_ff = 0.0;
    }

    if (!has_previous_command_ ||
      (std::abs(shortestAngle(previous_command_yaw_, aim_yaw)) <
      max_command_jump_ &&
      std::abs(ballistic_pitch - previous_command_pitch_) <
      max_command_jump_))
    {
      ++command_stable_count_;
    } else {
      command_stable_count_ = 0;
    }
    previous_command_yaw_ = aim_yaw;
    previous_command_pitch_ = ballistic_pitch;
    has_previous_command_ = true;

    if (aim_solved && fire_control_enable_ && msg->tracking &&
      msg->fire_ready && feedback_fresh)
    {
      const double tolerance =
        std::hypot(msg->position.x, msg->position.y) > judge_distance_ ?
        far_tolerance_ :
        near_tolerance_;
      const double yaw_error = std::abs(shortestAngle(gimbal_yaw, aim_yaw));
      const double pitch_error = std::abs(gimbal_pitch - ballistic_pitch);
      packet.fire = command_stable_count_ >= fire_confirm_count_ &&
        yaw_error < tolerance && pitch_error < tolerance;
    }

    packet.yaw = static_cast<float>(aim_yaw);
    packet.yaw_vel = static_cast<float>(yaw_rate_ff);
    packet.pitch = static_cast<float>(ballistic_pitch);
    packet.pitch_vel = static_cast<float>(pitch_rate_ff);

    // ---- CRC ----
    crc16::Append_CRC16_Check_Sum(
      reinterpret_cast<uint8_t *>(&packet),
      sizeof(packet));

    // ---- serialize ----
    std::vector<uint8_t> data = toVector(packet);

    // ---- send ----
    sendPacketFully(data, [this](const std::vector<uint8_t> & remaining) {
      return serial_driver_->port()->send(remaining);
    });
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Serial TX: complete=%zu bytes, tracking=%d", data.size(),
      static_cast<int>(packet.tracking));

    // =========================
    // ✅ 打印：所有发送数据（含帧头/帧尾）
    // =========================
    if (!data.empty()) {
      const auto tx_now = std::chrono::steady_clock::now();
      if (tx_last_time_.time_since_epoch().count() != 0) {
        const double dt =
          std::chrono::duration<double>(tx_now - tx_last_time_).count();
        if (dt > 1e-6) {
          const double instant_fps = 1.0 / dt;
          tx_fps_ =
            tx_fps_ <= 0.0 ? instant_fps : 0.9 * tx_fps_ + 0.1 * instant_fps;
        }
      }
      tx_last_time_ = tx_now;

      RCLCPP_INFO(
        get_logger(),
        "re=%d id=%u armors=%u | yaw=%.2fdeg yaw_vel=%.1fdeg/s "
        "pitch=%.2fdeg pitch_vel=%.1fdeg/s speed=%.2fm/s "
        "fly=%.0fms fps=%.1fHz",
        packet.tracking, packet.id, packet.armors_num,
        packet.yaw * 180.0 / M_PI, packet.yaw_vel * 180.0 / M_PI,
        packet.pitch * 180.0 / M_PI, packet.pitch_vel * 180.0 / M_PI,
        bullet_speed, fly_time * 1000.0, tx_fps_);
    }

    // HEX dump（完整包）
    {
      std::ostringstream oss;
      oss << "TX bytes(" << data.size() << "): ";
      oss << std::hex << std::uppercase;
      for (size_t i = 0; i < data.size(); ++i) {
        oss << std::setw(2) << std::setfill('0') << static_cast<int>(data[i])
            << ' ';
      }
      RCLCPP_INFO(get_logger(), "%s", oss.str().c_str());
    }

    // ---- latency ----
    std_msgs::msg::Float64 latency;
    latency.data = (this->now() - msg->header.stamp).seconds() * 1000.0;
    RCLCPP_DEBUG_STREAM(
      get_logger(), "Total latency: " + std::to_string(latency.data) + "ms");
    latency_pub_->publish(latency);

  } catch (const std::exception & ex) {
    RCLCPP_ERROR(get_logger(), "Error while sending data: %s", ex.what());
    reopenPort();
  }
}

void RMSerialDriver::getParams()
{
  using FlowControl = drivers::serial_driver::FlowControl;
  using Parity = drivers::serial_driver::Parity;
  using StopBits = drivers::serial_driver::StopBits;

  uint32_t baud_rate{};
  auto fc = FlowControl::NONE;
  auto pt = Parity::NONE;
  auto sb = StopBits::ONE;

  try {
    device_name_ = declare_parameter<std::string>("device_name", "");
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The device name provided was invalid");
    throw ex;
  }

  try {
    baud_rate = declare_parameter<int>("baud_rate", 0);
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The baud_rate provided was invalid");
    throw ex;
  }

  try {
    const auto fc_string = declare_parameter<std::string>("flow_control", "");

    if (fc_string == "none") {
      fc = FlowControl::NONE;
    } else if (fc_string == "hardware") {
      fc = FlowControl::HARDWARE;
    } else if (fc_string == "software") {
      fc = FlowControl::SOFTWARE;
    } else {
      throw std::invalid_argument{"The flow_control parameter must be one of: "
              "none, software, or hardware."};
    }
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The flow_control provided was invalid");
    throw ex;
  }

  try {
    const auto pt_string = declare_parameter<std::string>("parity", "");

    if (pt_string == "none") {
      pt = Parity::NONE;
    } else if (pt_string == "odd") {
      pt = Parity::ODD;
    } else if (pt_string == "even") {
      pt = Parity::EVEN;
    } else {
      throw std::invalid_argument{
              "The parity parameter must be one of: none, odd, or even."};
    }
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The parity provided was invalid");
    throw ex;
  }

  try {
    const auto sb_string = declare_parameter<std::string>("stop_bits", "");

    if (sb_string == "1" || sb_string == "1.0") {
      sb = StopBits::ONE;
    } else if (sb_string == "1.5") {
      sb = StopBits::ONE_POINT_FIVE;
    } else if (sb_string == "2" || sb_string == "2.0") {
      sb = StopBits::TWO;
    } else {
      throw std::invalid_argument{
              "The stop_bits parameter must be one of: 1, 1.5, or 2."};
    }
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The stop_bits provided was invalid");
    throw ex;
  }

  device_config_ = std::make_unique<drivers::serial_driver::SerialPortConfig>(
    baud_rate, fc, pt, sb);

  fire_control_enable_ = declare_parameter<bool>("fire_control_enable", true);
  fallback_bullet_speed_ =
    declare_parameter<double>("fallback_bullet_speed", 25.0);
  predict_extra_time_ = declare_parameter<double>("predict_extra_time", 0.0);
  gimbal_rate_damping_ =
    declare_parameter<double>("gimbal_rate_damping", 0.0);
  damping_max_deg_ = declare_parameter<double>("damping_max_deg", 2.0);
  near_tolerance_ =
    declare_parameter<double>("fire_near_tolerance_deg", 3.0) * M_PI / 180.0;
  far_tolerance_ =
    declare_parameter<double>("fire_far_tolerance_deg", 2.0) * M_PI / 180.0;
  judge_distance_ = declare_parameter<double>("fire_judge_distance", 2.0);
  max_command_jump_ =
    declare_parameter<double>("fire_max_command_jump_deg", 6.0) * M_PI /
    180.0;
  armor_switch_hysteresis_ =
    declare_parameter<double>("armor_switch_hysteresis_deg", 3.0) * M_PI /
    180.0;
  anti_spin_min_speed_ = declare_parameter<double>("anti_spin_min_speed", 2.0);
  anti_spin_coming_angle_ =
    declare_parameter<double>("anti_spin_coming_angle_deg", 60.0) * M_PI /
    180.0;
  anti_spin_leaving_angle_ =
    declare_parameter<double>("anti_spin_leaving_angle_deg", 20.0) * M_PI /
    180.0;
  normal_armor_max_angle_ =
    declare_parameter<double>("normal_armor_max_angle_deg", 60.0) * M_PI /
    180.0;
  feedback_timeout_ = declare_parameter<double>("feedback_timeout", 0.15);
  fire_confirm_count_ = declare_parameter<int>("fire_confirm_count", 2);
  feedforward_enable_ = declare_parameter<bool>("feedforward_enable", true);
  feedforward_yaw_gain_ =
    declare_parameter<double>("feedforward_yaw_gain", 1.0);
  feedforward_pitch_gain_ =
    declare_parameter<double>("feedforward_pitch_gain", 1.0);
  feedforward_smoothing_ =
    declare_parameter<double>("feedforward_smoothing", 0.5);
  feedforward_max_yaw_rate_ =
    declare_parameter<double>("feedforward_max_yaw_rate_deg", 720.0) * M_PI /
    180.0;
  feedforward_max_pitch_rate_ =
    declare_parameter<double>("feedforward_max_pitch_rate_deg", 360.0) * M_PI /
    180.0;
}

void RMSerialDriver::reopenPort()
{
  RCLCPP_WARN(get_logger(), "Attempting to reopen port");
  try {
    if (serial_driver_->port()->is_open()) {
      serial_driver_->port()->close();
    }
    serial_driver_->port()->open();
    RCLCPP_INFO(get_logger(), "Successfully reopened port");
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(get_logger(), "Error while reopening port: %s", ex.what());
    if (rclcpp::ok()) {
      rclcpp::sleep_for(std::chrono::seconds(1));
      reopenPort();
    }
  }
}

void RMSerialDriver::setParam(const rclcpp::Parameter & param)
{
  if (!detector_param_client_->service_is_ready()) {
    RCLCPP_WARN(get_logger(), "Service not ready, skipping parameter set");
    return;
  }

  if (!set_param_future_.valid() ||
    set_param_future_.wait_for(std::chrono::seconds(0)) ==
    std::future_status::ready)
  {
    RCLCPP_INFO(get_logger(), "Setting detect_color to %ld...", param.as_int());
    set_param_future_ = detector_param_client_->set_parameters(
      {param}, [this, param](const ResultFuturePtr & results) {
        for (const auto & result : results.get()) {
          if (!result.successful) {
            RCLCPP_ERROR(
              get_logger(), "Failed to set parameter: %s",
              result.reason.c_str());
            return;
          }
        }
        RCLCPP_INFO(
          get_logger(), "Successfully set detect_color to %ld!",
          param.as_int());
        initial_set_param_ = true;
      });
  }
}

void RMSerialDriver::resetTracker()
{
  if (!reset_tracker_client_->service_is_ready()) {
    RCLCPP_WARN(get_logger(), "Service not ready, skipping tracker reset");
    return;
  }

  auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
  reset_tracker_client_->async_send_request(request);
  RCLCPP_INFO(get_logger(), "Reset tracker!");
}

} // namespace rm_serial_driver

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(rm_serial_driver::RMSerialDriver)
