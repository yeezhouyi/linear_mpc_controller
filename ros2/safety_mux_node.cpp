#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace linear_mpc_controller
{

class SafetyMuxNode : public rclcpp::Node
{
public:
  SafetyMuxNode() : rclcpp::Node("safety_mux_node")
  {
    declare_parameter("cmd_in_topic", "/cmd_vel_nav");
    declare_parameter("cmd_out_topic", "/cmd_vel");
    declare_parameter("odom_topic", "/odometry/filtered");
    declare_parameter("scan_topic", "/scan");
    declare_parameter("rate_hz", 50.0);
    declare_parameter("cmd_timeout_s", 0.25);
    declare_parameter("odom_timeout_s", 0.25);
    declare_parameter("v_max", 0.25);
    declare_parameter("omega_max", 1.2);
    declare_parameter("a_max", 0.6);
    declare_parameter("alpha_max", 2.5);
    declare_parameter("min_obstacle_dist_m", 0.18);
    declare_parameter("front_half_angle_rad", 0.52);
    declare_parameter("require_fresh_odom", true);
    declare_parameter("enable_lidar_stop", true);
    declare_parameter("linear_sign", 1.0);
    declare_parameter("angular_sign", 1.0);

    cmd_in_topic_ = get_parameter("cmd_in_topic").as_string();
    cmd_out_topic_ = get_parameter("cmd_out_topic").as_string();
    odom_topic_ = get_parameter("odom_topic").as_string();
    scan_topic_ = get_parameter("scan_topic").as_string();
    rate_hz_ = std::max(10.0, get_parameter("rate_hz").as_double());
    cmd_timeout_s_ = get_parameter("cmd_timeout_s").as_double();
    odom_timeout_s_ = get_parameter("odom_timeout_s").as_double();
    v_max_ = get_parameter("v_max").as_double();
    omega_max_ = get_parameter("omega_max").as_double();
    a_max_ = get_parameter("a_max").as_double();
    alpha_max_ = get_parameter("alpha_max").as_double();
    min_obstacle_dist_m_ = get_parameter("min_obstacle_dist_m").as_double();
    front_half_angle_rad_ = get_parameter("front_half_angle_rad").as_double();
    require_fresh_odom_ = get_parameter("require_fresh_odom").as_bool();
    enable_lidar_stop_ = get_parameter("enable_lidar_stop").as_bool();
    linear_sign_ = (get_parameter("linear_sign").as_double() < 0.0) ? -1.0 : 1.0;
    angular_sign_ = (get_parameter("angular_sign").as_double() < 0.0) ? -1.0 : 1.0;

    auto sensor_qos = rclcpp::SensorDataQoS();
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(cmd_out_topic_, rclcpp::QoS(10));
    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      cmd_in_topic_, rclcpp::SystemDefaultsQoS(),
      std::bind(&SafetyMuxNode::onCmd, this, std::placeholders::_1));
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, sensor_qos,
      std::bind(&SafetyMuxNode::onOdom, this, std::placeholders::_1));
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic_, sensor_qos,
      std::bind(&SafetyMuxNode::onScan, this, std::placeholders::_1));

    const auto period = std::chrono::duration<double>(1.0 / rate_hz_);
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&SafetyMuxNode::onTick, this));
    last_tick_ = now();

    RCLCPP_INFO(
      get_logger(),
      "safety_mux_node %s -> %s (v_max=%.2f, w_max=%.2f, linear_sign=%.0f, angular_sign=%.0f)",
      cmd_in_topic_.c_str(), cmd_out_topic_.c_str(), v_max_, omega_max_,
      linear_sign_, angular_sign_);
  }

  ~SafetyMuxNode() override
  {
    geometry_msgs::msg::Twist zero;
    if (cmd_pub_) {
      cmd_pub_->publish(zero);
    }
  }

private:
  void onCmd(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    if (!msg) {
      return;
    }
    if (!std::isfinite(msg->linear.x) || !std::isfinite(msg->angular.z)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Rejected non-finite cmd_vel_nav");
      have_cmd_ = false;
      return;
    }
    raw_cmd_v_ = msg->linear.x;
    raw_cmd_w_ = msg->angular.z;
    last_cmd_rx_ = now();
    have_cmd_ = true;
  }

  void onOdom(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    if (!msg) {
      return;
    }
    const auto & p = msg->pose.pose.position;
    const auto & t = msg->twist.twist;
    if (!std::isfinite(p.x) || !std::isfinite(p.y) ||
        !std::isfinite(t.linear.x) || !std::isfinite(t.angular.z))
    {
      return;
    }
    last_odom_rx_ = now();
    have_odom_ = true;
  }

  void onScan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    if (!msg || msg->ranges.empty()) {
      return;
    }
    double min_front = 1e9;
    const size_t n = msg->ranges.size();
    for (size_t i = 0; i < n; ++i) {
      const float r = msg->ranges[i];
      if (!std::isfinite(r) || r <= msg->range_min || r >= msg->range_max) {
        continue;
      }
      double angle = msg->angle_min + static_cast<double>(i) * msg->angle_increment;
      angle = std::atan2(std::sin(angle), std::cos(angle));
      if (std::fabs(angle) <= front_half_angle_rad_) {
        min_front = std::min(min_front, static_cast<double>(r));
      }
    }
    front_blocked_ = (min_front < min_obstacle_dist_m_);
  }

  void onTick()
  {
    const auto t_now = now();
    const double dt = std::clamp((t_now - last_tick_).seconds(), 1e-3, 0.2);
    last_tick_ = t_now;

    bool safe = have_cmd_ && ((t_now - last_cmd_rx_).seconds() <= cmd_timeout_s_);
    if (require_fresh_odom_) {
      const bool odom_ok = have_odom_ && ((t_now - last_odom_rx_).seconds() <= odom_timeout_s_);
      if (!odom_ok) {
        safe = false;
      }
    }

    double v_target = safe ? std::clamp(raw_cmd_v_, -v_max_, v_max_) : 0.0;
    double w_target = safe ? std::clamp(raw_cmd_w_, -omega_max_, omega_max_) : 0.0;

    if (enable_lidar_stop_ && front_blocked_ && v_target > 0.0) {
      v_target = 0.0;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "Front obstacle < %.2f m: blocking forward motion", min_obstacle_dist_m_);
    }

    if (!safe) {
      // Immediate stop on fault/timeout rather than slow deceleration.
      last_v_ = 0.0;
      last_w_ = 0.0;
    } else {
      last_v_ = std::clamp(v_target, last_v_ - a_max_ * dt, last_v_ + a_max_ * dt);
      last_w_ = std::clamp(w_target, last_w_ - alpha_max_ * dt, last_w_ + alpha_max_ * dt);
    }

    geometry_msgs::msg::Twist out;
    out.linear.x = linear_sign_ * last_v_;
    out.angular.z = angular_sign_ * last_w_;
    cmd_pub_->publish(out);
  }

  std::string cmd_in_topic_;
  std::string cmd_out_topic_;
  std::string odom_topic_;
  std::string scan_topic_;
  double rate_hz_ = 50.0;
  double cmd_timeout_s_ = 0.25;
  double odom_timeout_s_ = 0.25;
  double v_max_ = 0.25;
  double omega_max_ = 1.2;
  double a_max_ = 0.6;
  double alpha_max_ = 2.5;
  double min_obstacle_dist_m_ = 0.18;
  double front_half_angle_rad_ = 0.52;
  bool require_fresh_odom_ = true;
  bool enable_lidar_stop_ = true;
  double linear_sign_ = 1.0;
  double angular_sign_ = 1.0;

  bool have_cmd_ = false;
  bool have_odom_ = false;
  bool front_blocked_ = false;
  double raw_cmd_v_ = 0.0;
  double raw_cmd_w_ = 0.0;
  double last_v_ = 0.0;
  double last_w_ = 0.0;
  rclcpp::Time last_cmd_rx_;
  rclcpp::Time last_odom_rx_;
  rclcpp::Time last_tick_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace linear_mpc_controller

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<linear_mpc_controller::SafetyMuxNode>());
  rclcpp::shutdown();
  return 0;
}
