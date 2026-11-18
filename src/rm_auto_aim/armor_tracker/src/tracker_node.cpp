// Copyright 2022 Chen Jun
#include "armor_tracker/tracker_node.hpp"

// STD
#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

namespace rm_auto_aim
{

namespace
{

constexpr double kGravity = 9.7833;

Eigen::Vector3d armorPositionAt(
  const Eigen::VectorXd & state, double future_time, int armors_num, int armor_index,
  double radius_1, double radius_2, double dz)
{
  const double center_x = state(0) + state(1) * future_time;
  const double center_y = state(2) + state(3) * future_time;
  const double center_z = state(4) + state(5) * future_time;
  const double yaw =
    state(6) + state(7) * future_time +
    armor_index * (2.0 * M_PI / static_cast<double>(armors_num));

  const bool second_pair = armors_num == 4 && armor_index % 2 == 1;
  const double radius = second_pair ? radius_2 : radius_1;
  const double z = center_z + (second_pair ? dz : 0.0);
  return Eigen::Vector3d(
    center_x - radius * std::cos(yaw), center_y - radius * std::sin(yaw), z);
}

bool ballisticFlightTime(double speed, double distance, double height, double & fly_time)
{
  if (speed < 1e-3 || distance < 1e-3) {
    return false;
  }

  const double a = kGravity * distance * distance / (2.0 * speed * speed);
  const double b = -distance;
  const double c = a + height;
  const double delta = b * b - 4.0 * a * c;
  if (delta < 0.0) {
    return false;
  }

  const double sqrt_delta = std::sqrt(delta);
  const double tan_1 = (-b + sqrt_delta) / (2.0 * a);
  const double tan_2 = (-b - sqrt_delta) / (2.0 * a);
  const double pitch_1 = std::atan(tan_1);
  const double pitch_2 = std::atan(tan_2);
  const double t_1 = distance / (speed * std::cos(pitch_1));
  const double t_2 = distance / (speed * std::cos(pitch_2));
  fly_time = std::min(t_1, t_2);
  return std::isfinite(fly_time);
}

}  // namespace

ArmorTrackerNode::ArmorTrackerNode(const rclcpp::NodeOptions & options)
: Node("armor_tracker", options)
{
  RCLCPP_INFO(this->get_logger(), "Starting TrackerNode!");

  // Maximum allowable armor distance in the XOY plane
  max_armor_distance_ = this->declare_parameter("max_armor_distance", 10.0);

  // Tracker
  double max_match_distance = this->declare_parameter("tracker.max_match_distance", 0.15);
  double max_match_yaw_diff = this->declare_parameter("tracker.max_match_yaw_diff", 1.0);
  tracker_ = std::make_unique<Tracker>(max_match_distance, max_match_yaw_diff);
  tracker_->tracking_thres = this->declare_parameter("tracker.tracking_thres", 5);
  lost_time_thres_ = this->declare_parameter("tracker.lost_time_thres", 0.3);
  predict_enabled_ = this->declare_parameter("predict.enable", true);
  bullet_speed_ = this->declare_parameter("predict.bullet_speed", 25.0);
  predict_extra_time_ = this->declare_parameter("predict.extra_time", 0.0);
  max_predict_time_ = this->declare_parameter("predict.max_predict_time", 0.4);
  trajectory_horizon_ = this->declare_parameter("visualization.trajectory_horizon", 1.0);
  trajectory_step_ = this->declare_parameter("visualization.trajectory_step", 0.02);

  // EKF
  // xa = x_armor, xc = x_robot_center
  // state: xc, v_xc, yc, v_yc, za, v_za, yaw, v_yaw, r
  // measurement: xa, ya, za, yaw
  // f - Process function
  auto f = [this](const Eigen::VectorXd & x) {
    Eigen::VectorXd x_new = x;
    x_new(0) += x(1) * dt_;
    x_new(2) += x(3) * dt_;
    x_new(4) += x(5) * dt_;
    x_new(6) += x(7) * dt_;
    return x_new;
  };
  // J_f - Jacobian of process function
  auto j_f = [this](const Eigen::VectorXd &) {
    Eigen::MatrixXd f(9, 9);
    // clang-format off
    f <<  1,   dt_, 0,   0,   0,   0,   0,   0,   0,
          0,   1,   0,   0,   0,   0,   0,   0,   0,
          0,   0,   1,   dt_, 0,   0,   0,   0,   0, 
          0,   0,   0,   1,   0,   0,   0,   0,   0,
          0,   0,   0,   0,   1,   dt_, 0,   0,   0,
          0,   0,   0,   0,   0,   1,   0,   0,   0,
          0,   0,   0,   0,   0,   0,   1,   dt_, 0,
          0,   0,   0,   0,   0,   0,   0,   1,   0,
          0,   0,   0,   0,   0,   0,   0,   0,   1;
    // clang-format on
    return f;
  };
  // h - Observation function
  auto h = [](const Eigen::VectorXd & x) {
    Eigen::VectorXd z(4);
    double xc = x(0), yc = x(2), yaw = x(6), r = x(8);
    z(0) = xc - r * cos(yaw);  // xa
    z(1) = yc - r * sin(yaw);  // ya
    z(2) = x(4);               // za
    z(3) = x(6);               // yaw
    return z;
  };
  // J_h - Jacobian of observation function
  auto j_h = [](const Eigen::VectorXd & x) {
    Eigen::MatrixXd h(4, 9);
    double yaw = x(6), r = x(8);
    // clang-format off
    //    xc   v_xc yc   v_yc za   v_za yaw         v_yaw r
    h <<  1,   0,   0,   0,   0,   0,   r*sin(yaw), 0,   -cos(yaw),
          0,   0,   1,   0,   0,   0,   -r*cos(yaw),0,   -sin(yaw),
          0,   0,   0,   0,   1,   0,   0,          0,   0,
          0,   0,   0,   0,   0,   0,   1,          0,   0;
    // clang-format on
    return h;
  };
  // update_Q - process noise covariance matrix
  s2qxyz_ = declare_parameter("ekf.sigma2_q_xyz", 20.0);
  s2qyaw_ = declare_parameter("ekf.sigma2_q_yaw", 100.0);
  s2qr_ = declare_parameter("ekf.sigma2_q_r", 800.0);
  auto u_q = [this]() {
    Eigen::MatrixXd q(9, 9);
    double t = dt_, x = s2qxyz_, y = s2qyaw_, r = s2qr_;
    double q_x_x = pow(t, 4) / 4 * x, q_x_vx = pow(t, 3) / 2 * x, q_vx_vx = pow(t, 2) * x;
    double q_y_y = pow(t, 4) / 4 * y, q_y_vy = pow(t, 3) / 2 * x, q_vy_vy = pow(t, 2) * y;
    double q_r = pow(t, 4) / 4 * r;
    // clang-format off
    //    xc      v_xc    yc      v_yc    za      v_za    yaw     v_yaw   r
    q <<  q_x_x,  q_x_vx, 0,      0,      0,      0,      0,      0,      0,
          q_x_vx, q_vx_vx,0,      0,      0,      0,      0,      0,      0,
          0,      0,      q_x_x,  q_x_vx, 0,      0,      0,      0,      0,
          0,      0,      q_x_vx, q_vx_vx,0,      0,      0,      0,      0,
          0,      0,      0,      0,      q_x_x,  q_x_vx, 0,      0,      0,
          0,      0,      0,      0,      q_x_vx, q_vx_vx,0,      0,      0,
          0,      0,      0,      0,      0,      0,      q_y_y,  q_y_vy, 0,
          0,      0,      0,      0,      0,      0,      q_y_vy, q_vy_vy,0,
          0,      0,      0,      0,      0,      0,      0,      0,      q_r;
    // clang-format on
    return q;
  };
  // update_R - measurement noise covariance matrix
  r_xyz_factor = declare_parameter("ekf.r_xyz_factor", 0.05);
  r_yaw = declare_parameter("ekf.r_yaw", 0.02);
  auto u_r = [this](const Eigen::VectorXd & z) {
    Eigen::DiagonalMatrix<double, 4> r;
    double x = r_xyz_factor;
    r.diagonal() << abs(x * z[0]), abs(x * z[1]), abs(x * z[2]), r_yaw;
    return r;
  };
  // P - error estimate covariance matrix
  Eigen::DiagonalMatrix<double, 9> p0;
  p0.setIdentity();
  tracker_->ekf = ExtendedKalmanFilter{f, h, j_f, j_h, u_q, u_r, p0};

  // Reset tracker service
  using std::placeholders::_1;
  using std::placeholders::_2;
  using std::placeholders::_3;
  reset_tracker_srv_ = this->create_service<std_srvs::srv::Trigger>(
    "/tracker/reset", [this](
                        const std_srvs::srv::Trigger::Request::SharedPtr,
                        std_srvs::srv::Trigger::Response::SharedPtr response) {
      tracker_->tracker_state = Tracker::LOST;
      response->success = true;
      RCLCPP_INFO(this->get_logger(), "Tracker reset!");
      return;
    });

  // Subscriber with tf2 message_filter
  // tf2 relevant
  tf2_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  // Create the timer interface before call to waitForTransform,
  // to avoid a tf2_ros::CreateTimerInterfaceException exception
  auto timer_interface = std::make_shared<tf2_ros::CreateTimerROS>(
    this->get_node_base_interface(), this->get_node_timers_interface());
  tf2_buffer_->setCreateTimerInterface(timer_interface);
  tf2_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf2_buffer_);
  // subscriber and filter
  armors_sub_.subscribe(this, "/detector/armors", rmw_qos_profile_sensor_data);
  target_frame_ = this->declare_parameter("target_frame", "odom");
  tf2_filter_ = std::make_shared<tf2_filter>(
    armors_sub_, *tf2_buffer_, target_frame_, 10, this->get_node_logging_interface(),
    this->get_node_clock_interface(), std::chrono::duration<int>(1));
  // Register a callback with tf2_ros::MessageFilter to be called when transforms are available
  tf2_filter_->registerCallback(&ArmorTrackerNode::armorsCallback, this);

  // Measurement publisher (for debug usage)
  info_pub_ = this->create_publisher<auto_aim_interfaces::msg::TrackerInfo>("/tracker/info", 10);

  // Publisher
  target_pub_ = this->create_publisher<auto_aim_interfaces::msg::Target>(
    "/tracker/target", rclcpp::SensorDataQoS());

  bullet_speed_sub_ = this->create_subscription<std_msgs::msg::Float64>(
    "/bullet_speed", 10,
    std::bind(&ArmorTrackerNode::bulletSpeedCallback, this, std::placeholders::_1));

  // Visualization Marker Publisher
  // See http://wiki.ros.org/rviz/DisplayTypes/Marker
  position_marker_.ns = "position";
  position_marker_.type = visualization_msgs::msg::Marker::SPHERE;
  position_marker_.scale.x = position_marker_.scale.y = position_marker_.scale.z = 0.1;
  position_marker_.color.a = 1.0;
  position_marker_.color.g = 1.0;
  linear_v_marker_.type = visualization_msgs::msg::Marker::ARROW;
  linear_v_marker_.ns = "linear_v";
  linear_v_marker_.scale.x = 0.03;
  linear_v_marker_.scale.y = 0.05;
  linear_v_marker_.color.a = 1.0;
  linear_v_marker_.color.r = 1.0;
  linear_v_marker_.color.g = 1.0;
  angular_v_marker_.type = visualization_msgs::msg::Marker::ARROW;
  angular_v_marker_.ns = "angular_v";
  angular_v_marker_.scale.x = 0.03;
  angular_v_marker_.scale.y = 0.05;
  angular_v_marker_.color.a = 1.0;
  angular_v_marker_.color.b = 1.0;
  angular_v_marker_.color.g = 1.0;
  armor_marker_.ns = "armors";
  armor_marker_.type = visualization_msgs::msg::Marker::CUBE;
  armor_marker_.scale.x = 0.02;    // 厚度（沿X轴，前后方向）
  armor_marker_.scale.z = 0.056;   // 高度（沿Z轴，上下方向）
  armor_marker_.color.a = 1.0;
  armor_marker_.color.r = 1.0;     // 红色
  armor_marker_.color.g = 0.0;
  armor_marker_.color.b = 0.0;
  marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/tracker/marker", 10);
}

void ArmorTrackerNode::bulletSpeedCallback(const std_msgs::msg::Float64::SharedPtr msg)
{
  if (std::isfinite(msg->data) && msg->data >= 10.0 && msg->data <= 30.0) {
    bullet_speed_ = msg->data;
  }
}

void ArmorTrackerNode::armorsCallback(const auto_aim_interfaces::msg::Armors::SharedPtr armors_msg)
{
  // Tranform armor position from image frame to world coordinate
  for (auto & armor : armors_msg->armors) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header = armors_msg->header;
    ps.pose = armor.pose;
    try {
      armor.pose = tf2_buffer_->transform(ps, target_frame_).pose;
      
   
      // RCLCPP_INFO(get_logger(), 
      //   "[Tracker] Armor in odom: (%.3f, %.3f, %.3f)", 
      //   armor.pose.position.x, 
      //   armor.pose.position.y, 
      //   armor.pose.position.z);
        
    } catch (const tf2::ExtrapolationException & ex) {
      RCLCPP_ERROR(get_logger(), "Error while transforming %s", ex.what());
      return;
    }
  }

  // Filter abnormal armors
  armors_msg->armors.erase(
    std::remove_if(
      armors_msg->armors.begin(), armors_msg->armors.end(),
      [this](const auto_aim_interfaces::msg::Armor & armor) {
        return abs(armor.pose.position.z) > 1.2 ||
               Eigen::Vector2d(armor.pose.position.x, armor.pose.position.y).norm() >
                 max_armor_distance_;
      }),
    armors_msg->armors.end());

  // Init message
  auto_aim_interfaces::msg::TrackerInfo info_msg;
  auto_aim_interfaces::msg::Target target_msg;
  rclcpp::Time time = armors_msg->header.stamp;
  target_msg.header.stamp = time;
  target_msg.header.frame_id = target_frame_;

  // Update tracker
  if (tracker_->tracker_state == Tracker::LOST) {
    tracker_->init(armors_msg);
    target_msg.tracking = false;
  } else {
    dt_ = (time - last_time_).seconds();
    tracker_->lost_thres = static_cast<int>(lost_time_thres_ / dt_);
    tracker_->update(armors_msg);


    // Publish Info
    info_msg.position_diff = tracker_->info_position_diff;
    info_msg.yaw_diff = tracker_->info_yaw_diff;
    info_msg.position.x = tracker_->measurement(0);
    info_msg.position.y = tracker_->measurement(1);
    info_msg.position.z = tracker_->measurement(2);
    info_msg.yaw = tracker_->measurement(3);
    info_pub_->publish(info_msg);

    if (tracker_->tracker_state == Tracker::DETECTING) {
      target_msg.tracking = false;
    } else if (
      tracker_->tracker_state == Tracker::TRACKING ||
      tracker_->tracker_state == Tracker::TEMP_LOST) {
      target_msg.tracking = true;
      // Fill target message
      const auto & state = tracker_->target_state;
      target_msg.id = tracker_->tracked_id;
      target_msg.armors_num = static_cast<int>(tracker_->tracked_armors_num);
      target_msg.fire_ready = tracker_->tracker_state == Tracker::TRACKING;
      target_msg.position.x = state(0);
      target_msg.velocity.x = state(1);
      target_msg.position.y = state(2);
      target_msg.velocity.y = state(3);
      target_msg.position.z = state(4);
      target_msg.velocity.z = state(5);
      target_msg.yaw = state(6);
      target_msg.v_yaw = state(7);
      target_msg.radius_1 = state(8);
      target_msg.radius_2 = tracker_->another_r;
      target_msg.dz = tracker_->dz;

      const int armors_num = std::max(1, target_msg.armors_num);
      target_msg.predicted_armor_index = 0;
      target_msg.fly_time = 0.0;
      Eigen::Vector3d predicted = armorPositionAt(
        state, 0.0, armors_num, 0, target_msg.radius_1, target_msg.radius_2, target_msg.dz);
      if (predict_enabled_ && bullet_speed_ > 1e-3) {
        for (int iteration = 0; iteration < 8; ++iteration) {
          const double horizontal_distance = std::hypot(predicted.x(), predicted.y());
          double trajectory_time = 0.0;
          if (!ballisticFlightTime(
                bullet_speed_, horizontal_distance, predicted.z(), trajectory_time)) {
            break;
          }

          const double next_time = std::min(
            std::max(trajectory_time + predict_extra_time_, 0.0),
            std::max(max_predict_time_, 0.0));
          predicted = armorPositionAt(
            state, next_time, armors_num, 0, target_msg.radius_1, target_msg.radius_2,
            target_msg.dz);
          if (std::abs(next_time - target_msg.fly_time) < 1e-3) {
            target_msg.fly_time = next_time;
            break;
          }
          target_msg.fly_time = next_time;
        }
      }
      target_msg.predicted_position.x = predicted.x();
      target_msg.predicted_position.y = predicted.y();
      target_msg.predicted_position.z = predicted.z();
    }
  }

  last_time_ = time;

  target_pub_->publish(target_msg);

  publishMarkers(target_msg);
  
}

void ArmorTrackerNode::publishMarkers(const auto_aim_interfaces::msg::Target & target_msg)
{
  visualization_msgs::msg::MarkerArray marker_array;
  visualization_msgs::msg::Marker delete_all;
  delete_all.header = target_msg.header;
  delete_all.action = visualization_msgs::msg::Marker::DELETEALL;
  marker_array.markers.emplace_back(delete_all);

  const auto add_text = [&marker_array, &target_msg](
                          const std::string & ns, int id, const geometry_msgs::msg::Point & position,
                          const std::string & text, float height, const std_msgs::msg::ColorRGBA & color) {
    visualization_msgs::msg::Marker marker;
    marker.header = target_msg.header;
    marker.ns = ns;
    marker.id = id;
    marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.position = position;
    marker.pose.orientation.w = 1.0;
    marker.scale.z = height;
    marker.color = color;
    marker.text = text;
    marker.lifetime = rclcpp::Duration::from_seconds(0.15);
    marker_array.markers.emplace_back(marker);
  };

  if (!target_msg.tracking) {
    marker_pub_->publish(marker_array);
    return;
  }

  const int armors_num = std::max(1, target_msg.armors_num);
  const double yaw = target_msg.yaw;
  const double center_x = target_msg.position.x;
  const double center_y = target_msg.position.y;
  const double center_z = target_msg.position.z;
  const double radius_1 = target_msg.radius_1;
  const double radius_2 = target_msg.radius_2;
  const double dz = target_msg.dz;

  std_msgs::msg::ColorRGBA green;
  green.r = 0.1f;
  green.g = 1.0f;
  green.b = 0.1f;
  green.a = 1.0f;

  std_msgs::msg::ColorRGBA red;
  red.r = 1.0f;
  red.g = 0.1f;
  red.b = 0.1f;
  red.a = 1.0f;

  std_msgs::msg::ColorRGBA cyan;
  cyan.r = 0.1f;
  cyan.g = 0.8f;
  cyan.b = 1.0f;
  cyan.a = 0.75f;

  std_msgs::msg::ColorRGBA yellow;
  yellow.r = 1.0f;
  yellow.g = 1.0f;
  yellow.b = 0.0f;
  yellow.a = 1.0f;

  // Estimated vehicle center.
  position_marker_.header = target_msg.header;
  position_marker_.action = visualization_msgs::msg::Marker::ADD;
  position_marker_.pose.position.x = center_x;
  position_marker_.pose.position.y = center_y;
  position_marker_.pose.position.z = center_z + dz / 2.0;
  position_marker_.pose.orientation.w = 1.0;
  position_marker_.color = green;
  position_marker_.lifetime = rclcpp::Duration::from_seconds(0.15);
  marker_array.markers.emplace_back(position_marker_);

  geometry_msgs::msg::Point center_text_position = position_marker_.pose.position;
  center_text_position.z += 0.18;
  add_text(
    "vehicle_text", 0, center_text_position,
    "ID " + target_msg.id + "  w=" + std::to_string(target_msg.v_yaw).substr(0, 5), 0.10, green);

  // Vehicle yaw direction and velocity.
  visualization_msgs::msg::Marker yaw_arrow;
  yaw_arrow.header = target_msg.header;
  yaw_arrow.ns = "vehicle_yaw";
  yaw_arrow.id = 0;
  yaw_arrow.type = visualization_msgs::msg::Marker::ARROW;
  yaw_arrow.action = visualization_msgs::msg::Marker::ADD;
  yaw_arrow.pose.position = center_text_position;
  yaw_arrow.pose.position.z -= 0.1;
  tf2::Quaternion yaw_orientation;
  yaw_orientation.setRPY(0.0, 0.0, yaw);
  yaw_arrow.pose.orientation = tf2::toMsg(yaw_orientation);
  yaw_arrow.scale.x = 0.45;
  yaw_arrow.scale.y = 0.025;
  yaw_arrow.scale.z = 0.025;
  yaw_arrow.color = green;
  yaw_arrow.lifetime = rclcpp::Duration::from_seconds(0.15);
  marker_array.markers.emplace_back(yaw_arrow);

  linear_v_marker_.header = target_msg.header;
  linear_v_marker_.action = visualization_msgs::msg::Marker::ADD;
  linear_v_marker_.points.clear();
  linear_v_marker_.points.emplace_back(position_marker_.pose.position);
  geometry_msgs::msg::Point velocity_end = position_marker_.pose.position;
  velocity_end.x += target_msg.velocity.x;
  velocity_end.y += target_msg.velocity.y;
  velocity_end.z += target_msg.velocity.z;
  linear_v_marker_.points.emplace_back(velocity_end);
  linear_v_marker_.lifetime = rclcpp::Duration::from_seconds(0.15);
  marker_array.markers.emplace_back(linear_v_marker_);

  // Estimated plates and their future trajectories.
  const double horizon = std::max(trajectory_horizon_, 0.1);
  const double step = std::max(trajectory_step_, 0.01);
  const int samples = static_cast<int>(std::ceil(horizon / step)) + 1;
  for (int index = 0; index < armors_num; ++index) {
    const double armor_yaw = yaw + index * (2.0 * M_PI / armors_num);
    const bool second_pair = armors_num == 4 && index % 2 == 1;
    const double radius = second_pair ? radius_2 : radius_1;
    const double armor_z = center_z + (second_pair ? dz : 0.0);

    armor_marker_.header = target_msg.header;
    armor_marker_.id = index;
    armor_marker_.action = visualization_msgs::msg::Marker::ADD;
    armor_marker_.scale.y = tracker_->tracked_armor.type == "small" ? 0.135 : 0.23;
    armor_marker_.pose.position.x = center_x - radius * std::cos(armor_yaw);
    armor_marker_.pose.position.y = center_y - radius * std::sin(armor_yaw);
    armor_marker_.pose.position.z = armor_z;
    tf2::Quaternion plate_orientation;
    plate_orientation.setRPY(0.0, target_msg.id == "outpost" ? -0.26 : 0.26, armor_yaw);
    armor_marker_.pose.orientation = tf2::toMsg(plate_orientation);
    armor_marker_.color = index == target_msg.predicted_armor_index ? red : green;
    armor_marker_.lifetime = rclcpp::Duration::from_seconds(0.15);
    marker_array.markers.emplace_back(armor_marker_);

    geometry_msgs::msg::Point label_position = armor_marker_.pose.position;
    label_position.z += 0.10;
    add_text(
      "armor_index", index, label_position,
      "A" + std::to_string(index) + "  r=" + std::to_string(radius).substr(0, 5), 0.065,
      index == target_msg.predicted_armor_index ? red : green);

    visualization_msgs::msg::Marker trajectory;
    trajectory.header = target_msg.header;
    trajectory.ns = "armor_prediction";
    trajectory.id = index;
    trajectory.type = visualization_msgs::msg::Marker::LINE_STRIP;
    trajectory.action = visualization_msgs::msg::Marker::ADD;
    trajectory.scale.x = 0.008;
    trajectory.color = cyan;
    trajectory.lifetime = rclcpp::Duration::from_seconds(0.15);
    trajectory.points.reserve(static_cast<size_t>(samples));
    for (int sample = 0; sample < samples; ++sample) {
      const double future_time = sample * step;
      const Eigen::Vector3d position =
        armorPositionAt(
          tracker_->target_state, future_time, armors_num, index, radius_1, radius_2, dz);
      geometry_msgs::msg::Point point;
      point.x = position.x();
      point.y = position.y();
      point.z = position.z();
      trajectory.points.emplace_back(point);
    }
    marker_array.markers.emplace_back(trajectory);
  }

  // Vehicle center trajectory over the same prediction horizon.
  visualization_msgs::msg::Marker center_trajectory;
  center_trajectory.header = target_msg.header;
  center_trajectory.ns = "vehicle_prediction";
  center_trajectory.id = 0;
  center_trajectory.type = visualization_msgs::msg::Marker::LINE_STRIP;
  center_trajectory.action = visualization_msgs::msg::Marker::ADD;
  center_trajectory.scale.x = 0.012;
  center_trajectory.color = green;
  center_trajectory.lifetime = rclcpp::Duration::from_seconds(0.15);
  for (int sample = 0; sample < samples; ++sample) {
    const double future_time = sample * step;
    geometry_msgs::msg::Point point;
    point.x = center_x + target_msg.velocity.x * future_time;
    point.y = center_y + target_msg.velocity.y * future_time;
    point.z = center_z + target_msg.velocity.z * future_time + dz / 2.0;
    center_trajectory.points.emplace_back(point);
  }
  marker_array.markers.emplace_back(center_trajectory);

  // Aim point at bullet arrival time.
  visualization_msgs::msg::Marker predicted_marker;
  predicted_marker.header = target_msg.header;
  predicted_marker.ns = "predicted_aim_point";
  predicted_marker.id = 0;
  predicted_marker.type = visualization_msgs::msg::Marker::SPHERE;
  predicted_marker.action = visualization_msgs::msg::Marker::ADD;
  predicted_marker.pose.position = target_msg.predicted_position;
  predicted_marker.pose.orientation.w = 1.0;
  predicted_marker.scale.x = predicted_marker.scale.y = predicted_marker.scale.z = 0.09;
  predicted_marker.color = yellow;
  predicted_marker.lifetime = rclcpp::Duration::from_seconds(0.15);
  marker_array.markers.emplace_back(predicted_marker);

  geometry_msgs::msg::Point predicted_text_position = target_msg.predicted_position;
  predicted_text_position.z += 0.12;
  add_text(
    "predicted_text", 0, predicted_text_position,
    "PRED " + std::to_string(static_cast<int>(target_msg.fly_time * 1000.0)) + " ms", 0.09,
    yellow);

  marker_pub_->publish(marker_array);
}

}  // namespace rm_auto_aim

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rm_auto_aim::ArmorTrackerNode)
