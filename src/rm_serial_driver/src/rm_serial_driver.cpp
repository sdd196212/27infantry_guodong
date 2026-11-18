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
  const auto_aim_interfaces::msg::Target & target, double future_time)
{
  const double center_x = target.position.x + target.velocity.x * future_time;
  const double center_y = target.position.y + target.velocity.y * future_time;
  const double center_z = target.position.z + target.velocity.z * future_time;
  const double yaw = target.yaw + target.v_yaw * future_time;
  const double radius = target.radius_1;
  return {center_x - radius * std::cos(yaw), center_y - radius * std::sin(yaw), center_z};
}

bool ballisticPitch(
  double speed, double horizontal_distance, double height, double & pitch, double & fly_time)
{
  if (speed < 1.0 || horizontal_distance < 1e-3) {
    return false;
  }

  const double a = kGravity * horizontal_distance * horizontal_distance / (2.0 * speed * speed);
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

}  // namespace

RMSerialDriver::RMSerialDriver(const rclcpp::NodeOptions & options)
: Node("rm_serial_driver", options),
  owned_ctx_{new IoContext(2)},
  serial_driver_{new drivers::serial_driver::SerialDriver(*owned_ctx_)}
{
  RCLCPP_INFO(get_logger(), "Start RMSerialDriver!");

  getParams();

  // TF broadcaster
  timestamp_offset_ = this->declare_parameter("timestamp_offset", 0.0);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  // Create Publisher
  latency_pub_ = this->create_publisher<std_msgs::msg::Float64>("/latency", 10);
  bullet_speed_pub_ = this->create_publisher<std_msgs::msg::Float64>("/bullet_speed", 10);
  marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("/aiming_point", 10);

  // Detect parameter client
  detector_param_client_ = std::make_shared<rclcpp::AsyncParametersClient>(this, "armor_detector");

  // Tracker reset service client
  reset_tracker_client_ = this->create_client<std_srvs::srv::Trigger>("/tracker/reset");

  try {
    serial_driver_->init_port(device_name_, *device_config_);
    if (!serial_driver_->port()->is_open()) {
      serial_driver_->port()->open();
      receive_thread_ = std::thread(&RMSerialDriver::receiveData, this);
    }
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(get_logger(), "Error creating serial port: %s - %s",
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
  std::vector<uint8_t> header(1);
  std::vector<uint8_t> data;
  data.reserve(sizeof(ReceivePacket));

  while (rclcpp::ok()) {
    try {
      serial_driver_->port()->receive(header);

      if (header[0] == 0x5A) {
        data.resize(sizeof(ReceivePacket) - 1);
        serial_driver_->port()->receive(data);

        data.insert(data.begin(), header[0]);
        ReceivePacket packet = fromVector(data);

        bool crc_ok =
          crc16::Verify_CRC16_Check_Sum(reinterpret_cast<const uint8_t *>(&packet), sizeof(packet));
        if (crc_ok) {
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
        } else {
          RCLCPP_ERROR(get_logger(), "CRC error!");
        }
      } else {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 20, "Invalid header: %02X", header[0]);
      }
    } catch (const std::exception & ex) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 20, "Error while receiving data: %s", ex.what());
      reopenPort();
    }
  }
}

void RMSerialDriver::sendData(const auto_aim_interfaces::msg::Target::SharedPtr msg)
{
  const static std::map<std::string, uint8_t> id_unit8_map{
    {"", 0},    {"outpost", 0}, {"0", 6}, {"1", 1}, {"2", 2}, {"3", 3}, {"4", 4},
    {"5", 5},   {"6", 0},       {"7", 7}, {"8", 7}, {"guard", 6}, {"base", 7}};

  try {
    const auto id_it = id_unit8_map.find(msg->id);
    if (id_it == id_unit8_map.end()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "Unknown target id '%s', skip TX", msg->id.c_str());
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
          std::chrono::duration<double>(std::chrono::steady_clock::now() - feedback_time_).count();
        feedback_fresh = age < feedback_timeout_;
        gimbal_yaw = feedback_gimbal_yaw_;
        gimbal_pitch = feedback_gimbal_pitch_;
        if (feedback_bullet_speed_ >= 10.0 && feedback_bullet_speed_ <= 30.0) {
          bullet_speed = feedback_bullet_speed_;
        }
      }
    }

    if (!std::isfinite(bullet_speed) || bullet_speed < 10.0 || bullet_speed > 30.0) {
      bullet_speed = fallback_bullet_speed_;
    }

    Point3 aim_point = armorPositionAt(*msg, 0.0);
    double fly_time = 0.0;
    double ballistic_pitch = std::atan2(aim_point.z, std::hypot(aim_point.x, aim_point.y));
    if (msg->tracking) {
      for (int iteration = 0; iteration < 8; ++iteration) {
        const double distance = std::hypot(aim_point.x, aim_point.y);
        double next_fly_time = fly_time;
        double next_pitch = ballistic_pitch;
        if (!ballisticPitch(bullet_speed, distance, aim_point.z, next_pitch, next_fly_time)) {
          break;
        }
        next_fly_time = std::min(std::max(next_fly_time + predict_extra_time_, 0.0), 0.4);
        aim_point = armorPositionAt(*msg, next_fly_time);
        ballistic_pitch = next_pitch;
        if (std::abs(next_fly_time - fly_time) < 1e-3) {
          fly_time = next_fly_time;
          break;
        }
        fly_time = next_fly_time;
      }
    }

    const double aim_yaw = msg->tracking ? std::atan2(aim_point.y, aim_point.x) : 0.0;
    if (msg->tracking) {
      const double distance = std::hypot(aim_point.x, aim_point.y);
      double solved_pitch = ballistic_pitch;
      double solved_time = 0.0;
      if (ballisticPitch(bullet_speed, distance, aim_point.z, solved_pitch, solved_time)) {
        ballistic_pitch = solved_pitch;
      }
    }

    if (!has_previous_command_ ||
        (std::abs(shortestAngle(previous_command_yaw_, aim_yaw)) < max_command_jump_ &&
         std::abs(ballistic_pitch - previous_command_pitch_) < max_command_jump_)) {
      ++command_stable_count_;
    } else {
      command_stable_count_ = 0;
    }
    previous_command_yaw_ = aim_yaw;
    previous_command_pitch_ = ballistic_pitch;
    has_previous_command_ = true;

    if (fire_control_enable_ && msg->tracking && msg->fire_ready && feedback_fresh) {
      const double tolerance =
        std::hypot(msg->position.x, msg->position.y) > judge_distance_ ? far_tolerance_
                                                                        : near_tolerance_;
      const double yaw_error = std::abs(shortestAngle(gimbal_yaw, aim_yaw));
      const double pitch_error = std::abs(gimbal_pitch - ballistic_pitch);
      packet.fire = command_stable_count_ >= fire_confirm_count_ &&
                    yaw_error < tolerance && pitch_error < tolerance;
    }

    packet.yaw = static_cast<float>(aim_yaw);
    packet.pitch = static_cast<float>(ballistic_pitch);

    // ---- CRC ----
    crc16::Append_CRC16_Check_Sum(reinterpret_cast<uint8_t *>(&packet), sizeof(packet));

    // ---- serialize ----
    std::vector<uint8_t> data = toVector(packet);

    // ---- send ----
    serial_driver_->port()->send(data);

    // =========================
    // ✅ 打印：所有发送数据（含帧头/帧尾）
    // =========================
    if (!data.empty()) {
      RCLCPP_INFO(
        get_logger(),
        "TX head=0x%02X tail=0x%02X len=%zu | tracking=%d fire=%d id=%u armors=%u | "
        "yaw=%.2fdeg pitch=%.2fdeg speed=%.2fm/s fly=%.0fms",
        data.front(), data.back(), data.size(),
        packet.tracking, packet.fire, packet.id, packet.armors_num,
        packet.yaw * 180.0 / M_PI, packet.pitch * 180.0 / M_PI,
        bullet_speed, fly_time * 1000.0);
    }

    // HEX dump（完整包）
    {
      std::ostringstream oss;
      oss << "TX bytes(" << data.size() << "): ";
      oss << std::hex << std::uppercase;
      for (size_t i = 0; i < data.size(); ++i) {
        oss << std::setw(2) << std::setfill('0') << static_cast<int>(data[i]) << ' ';
      }
      RCLCPP_INFO(get_logger(), "%s", oss.str().c_str());
    }

    // ---- latency ----
    std_msgs::msg::Float64 latency;
    latency.data = (this->now() - msg->header.stamp).seconds() * 1000.0;
    RCLCPP_DEBUG_STREAM(get_logger(), "Total latency: " + std::to_string(latency.data) + "ms");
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
      throw std::invalid_argument{
        "The flow_control parameter must be one of: none, software, or hardware."};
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
      throw std::invalid_argument{"The parity parameter must be one of: none, odd, or even."};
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
      throw std::invalid_argument{"The stop_bits parameter must be one of: 1, 1.5, or 2."};
    }
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The stop_bits provided was invalid");
    throw ex;
  }

  device_config_ =
    std::make_unique<drivers::serial_driver::SerialPortConfig>(baud_rate, fc, pt, sb);

  fire_control_enable_ = declare_parameter<bool>("fire_control_enable", true);
  fallback_bullet_speed_ = declare_parameter<double>("fallback_bullet_speed", 25.0);
  predict_extra_time_ = declare_parameter<double>("predict_extra_time", 0.0);
  near_tolerance_ =
    declare_parameter<double>("fire_near_tolerance_deg", 3.0) * M_PI / 180.0;
  far_tolerance_ =
    declare_parameter<double>("fire_far_tolerance_deg", 2.0) * M_PI / 180.0;
  judge_distance_ = declare_parameter<double>("fire_judge_distance", 2.0);
  max_command_jump_ =
    declare_parameter<double>("fire_max_command_jump_deg", 6.0) * M_PI / 180.0;
  feedback_timeout_ = declare_parameter<double>("feedback_timeout", 0.15);
  fire_confirm_count_ = declare_parameter<int>("fire_confirm_count", 2);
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

  if (
    !set_param_future_.valid() ||
    set_param_future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
    RCLCPP_INFO(get_logger(), "Setting detect_color to %ld...", param.as_int());
    set_param_future_ = detector_param_client_->set_parameters(
      {param}, [this, param](const ResultFuturePtr & results) {
        for (const auto & result : results.get()) {
          if (!result.successful) {
            RCLCPP_ERROR(get_logger(), "Failed to set parameter: %s", result.reason.c_str());
            return;
          }
        }
        RCLCPP_INFO(get_logger(), "Successfully set detect_color to %ld!", param.as_int());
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

}  // namespace rm_serial_driver

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(rm_serial_driver::RMSerialDriver)
