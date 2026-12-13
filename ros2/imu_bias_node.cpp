#include <cmath>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"

namespace linear_mpc_controller
{

class ImuBiasNode : public rclcpp::Node
{
public:
  ImuBiasNode() : rclcpp::Node("imu_bias_node")
  {
    declare_parameter("input_topic", "/imu");
    declare_parameter("output_topic", "/imu/calibrated");
    declare_parameter("calibration_duration_s", 2.0);
    declare_parameter("gyro_z_variance", 2.5e-4);
    declare_parameter("gyro_xy_variance", 1.0e-3);
    declare_parameter("accel_variance", 0.04);
    declare_parameter("gyro_scale_factor", 1.0);

    input_topic_ = get_parameter("input_topic").as_string();
    output_topic_ = get_parameter("output_topic").as_string();
    cal_duration_s_ = get_parameter("calibration_duration_s").as_double();
    gyro_z_var_ = get_parameter("gyro_z_variance").as_double();
    gyro_xy_var_ = get_parameter("gyro_xy_variance").as_double();
    accel_var_ = get_parameter("accel_variance").as_double();
    gyro_scale_factor_ = get_parameter("gyro_scale_factor").as_double();
    if (!std::isfinite(gyro_scale_factor_) || gyro_scale_factor_ <= 0.0) {
      RCLCPP_WARN(
        get_logger(),
        "Invalid gyro_scale_factor=%.6f; resetting to 1.0",
        gyro_scale_factor_);
      gyro_scale_factor_ = 1.0;
    }

    auto sensor_qos = rclcpp::SensorDataQoS();
    pub_ = create_publisher<sensor_msgs::msg::Imu>(output_topic_, sensor_qos);
    sub_ = create_subscription<sensor_msgs::msg::Imu>(
      input_topic_, sensor_qos,
      std::bind(&ImuBiasNode::onImu, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(),
      "imu_bias_node listening on %s -> %s (cal=%.2fs, gyro_scale_factor=%.6f)",
      input_topic_.c_str(), output_topic_.c_str(), cal_duration_s_, gyro_scale_factor_);
  }

private:
  static bool isFiniteImu(const sensor_msgs::msg::Imu & msg)
  {
    return std::isfinite(msg.angular_velocity.x) &&
           std::isfinite(msg.angular_velocity.y) &&
           std::isfinite(msg.angular_velocity.z) &&
           std::isfinite(msg.linear_acceleration.x) &&
           std::isfinite(msg.linear_acceleration.y) &&
           std::isfinite(msg.linear_acceleration.z);
  }

  void onImu(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    if (!msg || !isFiniteImu(*msg)) {
      return;
    }

    const auto now_tp = now();
    if (!cal_started_) {
      cal_started_ = true;
      cal_start_time_ = now_tp;
    }

    if (!calibrated_) {
      const double elapsed = (now_tp - cal_start_time_).seconds();
      if ((elapsed < cal_duration_s_ || sample_count_ < 80) && elapsed < 6.0) {
        bias_sum_x_ += msg->angular_velocity.x;
        bias_sum_y_ += msg->angular_velocity.y;
        bias_sum_z_ += msg->angular_velocity.z;
        ++sample_count_;
        return;
      }
      if (sample_count_ > 0) {
        bias_x_ = bias_sum_x_ / static_cast<double>(sample_count_);
        bias_y_ = bias_sum_y_ / static_cast<double>(sample_count_);
        bias_z_ = bias_sum_z_ / static_cast<double>(sample_count_);
      }
      calibrated_ = true;
      RCLCPP_INFO(
        get_logger(),
        "IMU gyro bias calibrated from %d samples: [%.6f, %.6f, %.6f] rad/s",
        sample_count_, bias_x_, bias_y_, bias_z_);
    }

    sensor_msgs::msg::Imu out = *msg;
    out.angular_velocity.x -= bias_x_;
    out.angular_velocity.y -= bias_y_;
    out.angular_velocity.z = gyro_scale_factor_ * (out.angular_velocity.z - bias_z_);

    // Orientation from un-fused IMU stays marked invalid; gyro & accel covariances valid.
    out.orientation_covariance.fill(0.0);
    out.orientation_covariance[0] = -1.0;

    out.angular_velocity_covariance.fill(0.0);
    out.angular_velocity_covariance[0] = gyro_xy_var_;
    out.angular_velocity_covariance[4] = gyro_xy_var_;
    out.angular_velocity_covariance[8] = gyro_z_var_;

    out.linear_acceleration_covariance.fill(0.0);
    out.linear_acceleration_covariance[0] = accel_var_;
    out.linear_acceleration_covariance[4] = accel_var_;
    out.linear_acceleration_covariance[8] = accel_var_;

    pub_->publish(out);
  }

  std::string input_topic_;
  std::string output_topic_;
  double cal_duration_s_ = 2.0;
  double gyro_z_var_ = 2.5e-4;
  double gyro_xy_var_ = 1.0e-3;
  double accel_var_ = 0.04;
  double gyro_scale_factor_ = 1.0;

  bool cal_started_ = false;
  bool calibrated_ = false;
  rclcpp::Time cal_start_time_;
  int sample_count_ = 0;
  double bias_sum_x_ = 0.0;
  double bias_sum_y_ = 0.0;
  double bias_sum_z_ = 0.0;
  double bias_x_ = 0.0;
  double bias_y_ = 0.0;
  double bias_z_ = 0.0;

  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_;
};

}  // namespace linear_mpc_controller

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<linear_mpc_controller::ImuBiasNode>());
  rclcpp::shutdown();
  return 0;
}
