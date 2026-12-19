// Copyright 2022 Chen Jun

#include "armor_tracker/tracker.hpp"

#include <angles/angles.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2/convert.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <rclcpp/rclcpp.hpp> // ✅ 确保 RCLCPP_* 宏、get_logger、Clock 都可用

// STD
#include <cfloat>
#include <cmath>
#include <memory>
#include <string>

namespace rm_auto_aim
{

// ✅ tracker.cpp 不是 Node：用全局 logger + clock 供 THROTTLE 使用
static const rclcpp::Logger kLogger = rclcpp::get_logger("armor_tracker");
static rclcpp::Clock::SharedPtr kClock =
  std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);

Tracker::Tracker(
  double max_match_distance, double max_match_yaw_diff,
  double armor_yaw_offset)
: tracker_state(LOST), tracked_id(std::string("")),
  measurement(Eigen::VectorXd::Zero(4)),
  target_state(Eigen::VectorXd::Zero(9)),
  max_match_distance_(max_match_distance),
  max_match_yaw_diff_(max_match_yaw_diff),
  armor_yaw_offset_(armor_yaw_offset) {}

void Tracker::init(const Armors::SharedPtr & armors_msg)
{
  if (armors_msg->armors.empty()) {
    return;
  }

  double min_distance = DBL_MAX;
  tracked_armor = armors_msg->armors[0];
  for (const auto & armor : armors_msg->armors) {
    if (armor.distance_to_image_center < min_distance) {
      min_distance = armor.distance_to_image_center;
      tracked_armor = armor;
    }
  }

  initEKF(tracked_armor);
  RCLCPP_DEBUG(kLogger, "Init EKF!");

  tracked_id = tracked_armor.number;
  tracker_state = DETECTING;

  updateArmorsNum(tracked_armor);
}

void Tracker::update(const Armors::SharedPtr & armors_msg)
{
  Eigen::VectorXd ekf_prediction = ekf.predict();
  RCLCPP_DEBUG(kLogger, "EKF predict");

  bool matched = false;
  target_state = ekf_prediction;

  if (!armors_msg->armors.empty()) {
    Armor same_id_armor;
    int same_id_armors_count = 0;

    auto predicted_position = getArmorPositionFromState(ekf_prediction);

    double min_position_diff = DBL_MAX;
    double yaw_diff = DBL_MAX;

    // （调试）输入装甲板信息（节流）
    for (const auto & armor : armors_msg->armors) {
      // RCLCPP_INFO_THROTTLE(
      //   kLogger, *kClock, 200,
      //   "armor: number='%s' type=%s pos=(%.3f,%.3f,%.3f) dist2center=%.1f
      //   tracked_id='%s'", armor.number.c_str(), armor.type.c_str(),
      //   armor.pose.position.x, armor.pose.position.y, armor.pose.position.z,
      //   armor.distance_to_image_center,
      //   tracked_id.c_str()
      // );

      // 只按 tracked_id 匹配（你原逻辑）
      if (armor.number == tracked_id) {
        same_id_armor = armor;
        same_id_armors_count++;

        auto p = armor.pose.position;
        Eigen::Vector3d position_vec(p.x, p.y, p.z);
        double position_diff = (predicted_position - position_vec).norm();

        if (position_diff < min_position_diff) {
          min_position_diff = position_diff;

          const double armor_yaw = armorOrientationYaw(armor.pose.orientation);
          yaw_diff = std::abs(
            angles::shortest_angular_distance(ekf_prediction(6), armor_yaw));

          tracked_armor = armor;
        }
      }
    }

    info_position_diff = min_position_diff;
    info_yaw_diff = yaw_diff;

    if (min_position_diff < max_match_distance_ &&
      yaw_diff < max_match_yaw_diff_)
    {
      matched = true;

      auto p = tracked_armor.pose.position;

      const double raw_yaw =
        armorOrientationYaw(tracked_armor.pose.orientation);
      double measured_yaw =
        ekf_prediction(6) +
        angles::shortest_angular_distance(ekf_prediction(6), raw_yaw);
      last_yaw_ = measured_yaw;

      measurement = Eigen::Vector4d(p.x, p.y, p.z, measured_yaw);
      target_state = ekf.update(measurement);
      RCLCPP_DEBUG(kLogger, "EKF update");

    } else if (same_id_armors_count == 1 && yaw_diff > max_match_yaw_diff_) {
      handleArmorJump(same_id_armor);

    } else {
      // ✅ 只保留 throttle 的 warn（避免刷屏）
      RCLCPP_WARN_THROTTLE(
        kLogger, *kClock, 200,
        "No match! tracked_id='%s' armors_in=%zu same_id_cnt=%d "
        "min_pos_diff=%.3f(max=%.3f) yaw_diff=%.3f(max=%.3f)",
        tracked_id.c_str(), armors_msg->armors.size(), same_id_armors_count,
        min_position_diff, max_match_distance_, yaw_diff,
        max_match_yaw_diff_);
    }
  }

  // 半径限制
  if (target_state(8) < 0.12) {
    target_state(8) = 0.12;
    ekf.setState(target_state);
  } else if (target_state(8) > 0.4) {
    target_state(8) = 0.4;
    ekf.setState(target_state);
  }

  // 状态机
  if (tracker_state == DETECTING) {
    if (matched) {
      detect_count_++;
      if (detect_count_ > tracking_thres) {
        detect_count_ = 0;
        tracker_state = TRACKING;
      }
    } else {
      detect_count_ = 0;
      tracker_state = LOST;
    }

  } else if (tracker_state == TRACKING) {
    if (!matched) {
      tracker_state = TEMP_LOST;
      lost_count_++;
    }

  } else if (tracker_state == TEMP_LOST) {
    if (!matched) {
      lost_count_++;
      if (lost_count_ > lost_thres) {
        lost_count_ = 0;
        tracker_state = LOST;
      }
    } else {
      tracker_state = TRACKING;
      lost_count_ = 0;
    }
  }
}

void Tracker::initEKF(const Armor & a)
{
  double xa = a.pose.position.x;
  double ya = a.pose.position.y;
  double za = a.pose.position.z;

  const double yaw = armorOrientationYaw(a.pose.orientation);
  last_yaw_ = yaw;

  target_state = Eigen::VectorXd::Zero(9);
  double r = 0.26;

  double xc = xa + r * std::cos(yaw);
  double yc = ya + r * std::sin(yaw);
  dz = 0;
  another_r = r;

  target_state << xc, 0, yc, 0, za, 0, yaw, 0, r;
  ekf.setState(target_state);
}

void Tracker::updateArmorsNum(const Armor & armor)
{
  if (armor.type == "large" &&
    (tracked_id == "3" || tracked_id == "4" || tracked_id == "5"))
  {
    tracked_armors_num = ArmorsNum::BALANCE_2;
  } else if (tracked_id == "outpost") {
    tracked_armors_num = ArmorsNum::OUTPOST_3;
  } else {
    tracked_armors_num = ArmorsNum::NORMAL_4;
  }
}

void Tracker::handleArmorJump(const Armor & current_armor)
{
  auto p = current_armor.pose.position;

  const double raw_yaw = armorOrientationYaw(current_armor.pose.orientation);
  double yaw = target_state(6) +
    angles::shortest_angular_distance(target_state(6), raw_yaw);
  last_yaw_ = yaw;

  target_state(6) = yaw;
  updateArmorsNum(current_armor);

  if (tracked_armors_num == ArmorsNum::NORMAL_4) {
    dz = target_state(4) - p.z;
    target_state(4) = p.z;
    std::swap(target_state(8), another_r);
  }

  RCLCPP_WARN(kLogger, "Armor jump!");

  Eigen::Vector3d current_p(p.x, p.y, p.z);
  Eigen::Vector3d infer_p = getArmorPositionFromState(target_state);

  if ((current_p - infer_p).norm() > max_match_distance_) {
    double r = target_state(8);
    target_state(0) = p.x + r * std::cos(yaw);
    target_state(2) = p.y + r * std::sin(yaw);
    target_state(4) = p.z;
    RCLCPP_ERROR(kLogger, "Reset State!");
  }

  ekf.setState(target_state);
}

double
Tracker::armorOrientationYaw(const geometry_msgs::msg::Quaternion & q) const
{
  tf2::Quaternion tf_q;
  tf2::fromMsg(q, tf_q);
  const tf2::Vector3 normal =
    tf2::Matrix3x3(tf_q) * tf2::Vector3(0.0, 0.0, 1.0);
  return angles::normalize_angle(
    std::atan2(normal.y(), normal.x()) +
    armor_yaw_offset_);
}

Eigen::Vector3d Tracker::getArmorPositionFromState(const Eigen::VectorXd & x)
{
  double xc = x(0), yc = x(2), za = x(4);
  double yaw = x(6), r = x(8);

  double xa = xc - r * std::cos(yaw);
  double ya = yc - r * std::sin(yaw);

  return Eigen::Vector3d(xa, ya, za);
}

} // namespace rm_auto_aim
