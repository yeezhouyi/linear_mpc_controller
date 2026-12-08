// B6B + V2.1: Native Nav2 controller_server plugin for the linear MPC core
// with optional Frenet free-interval soft-corridor obstacle avoidance and
// persistent hot-started OSQP.
//
// Coordinate-frame discipline (silent-error trap #1): the reference and the
// A5.1/A5.2 projection gate carry arc state ACROSS cycles, and
// LinearMpcController::setReference() RESETS that gate.  Therefore the ROBOT
// POSE is transformed INTO the path frame each cycle (one tf lookup), and for
// corridor extraction a single 2D rigid transform maps preview anchors from
// path_frame_id_ into local_costmap's global frame.
#ifndef LINEAR_MPC_CONTROLLER__ROS2__NAV2_MPC_CONTROLLER_HPP_
#define LINEAR_MPC_CONTROLLER__ROS2__NAV2_MPC_CONTROLLER_HPP_

#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "tf2_ros/buffer.h"
#include "visualization_msgs/msg/marker_array.hpp"

#include "linear_mpc_controller/control/delay_predictor.hpp"
#include "linear_mpc_controller/control/frenet_corridor.hpp"
#include "linear_mpc_controller/control/terminal_docking.hpp"
#include "linear_mpc_controller/control/yaw_dob.hpp"
#include "linear_mpc_controller/mpc/linear_mpc.hpp"
#include "linear_mpc_controller/safety/qp_fail_monitor.hpp"
#include "linear_mpc_controller/safety/reacquire_command.hpp"

namespace linear_mpc_controller
{

class LinearMpcNav2Controller : public nav2_core::Controller
{
public:
  LinearMpcNav2Controller() = default;
  ~LinearMpcNav2Controller() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
  void cleanup() override;
  void activate() override;
  void deactivate() override;

  void setPlan(const nav_msgs::msg::Path & plan) override;
  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;
  void setSpeedLimit(const double & speed_limit,
                     const bool & percentage) override;

protected:
  double applyAngularResidual(
    double v_cmd, double w_nom, double w_meas, bool allow_active);
  void updatePathToCostmapTransform();
  void publishCorridorMarkers(
    const MpcCycleResult & res, const rclcpp::Time & stamp);

  // shared tf buffer + costmap + node plumbing
  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  rclcpp::Logger logger_{rclcpp::get_logger("nav2_mpc_controller")};
  std::string plugin_name_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  rclcpp_lifecycle::LifecyclePublisher<
    visualization_msgs::msg::MarkerArray>::SharedPtr corridor_pub_;

  // frames
  std::string base_frame_id_;
  std::string odom_frame_id_ = "odom";
  std::string path_frame_id_ = "map";

  // MpcParams consumed by the core (set at configure)
  MpcParams params_;

  // nav2 external speed limit (B6B.1: independent of probation)
  bool speed_limit_active_ = false;
  double speed_limit_ = 0.0;
  bool speed_limit_percentage_ = false;

  // core
  std::unique_ptr<LinearMpcController> controller_;
  bool has_plan_ = false;
  double path_len_ = 0.0;
  double terminal_stop_margin_ = 0.20;

  // B6B.2 counters
  QpFailMonitor qp_fail_monitor_;
  int qp_fail_max_ = 3;
  int ambiguous_run_ = 0;
  int ambiguous_max_ = 5;

  double tf_tolerance_ = 0.2;
  long long cycle_diag_ = 0;
  double last_cmd_v_ = 0.0;
  double last_cmd_w_ = 0.0;

  bool enable_delay_compensation_ = false;
  bool enable_yaw_dob_ = false;
  bool enable_terminal_docking_ = false;
  bool enable_corridor_constraints_ = false;
  double adapter_v_default_ = 0.5;
  double adapter_curve_speed_ = 0.6;
  double adapter_a_dec_ = 0.0;
  double adapter_v_end_ = 0.0;

  double goal_x_ = 0.0;
  double goal_y_ = 0.0;
  double goal_yaw_ = 0.0;

  // Cached per-cycle 2D rigid transform from path_frame_id_ to costmap global frame
  bool path_to_costmap_valid_ = false;
  double p2c_tx_ = 0.0;
  double p2c_ty_ = 0.0;
  double p2c_cos_ = 1.0;
  double p2c_sin_ = 0.0;

  KinematicDelayPredictor delay_predictor_;
  YawDisturbanceObserver yaw_dob_;
  TerminalDockingController terminal_docking_;
  FrenetCorridorExtractor corridor_extractor_;
};

}  // namespace linear_mpc_controller

#endif  // LINEAR_MPC_CONTROLLER__ROS2__NAV2_MPC_CONTROLLER_HPP_
