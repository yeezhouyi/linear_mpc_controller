#include "nav2_mpc_controller.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#if __has_include("nav2_core/controller_exceptions.hpp")
#include "nav2_core/controller_exceptions.hpp"
#else
#include "nav2_core/exceptions.hpp"
#endif
#include "nav2_util/node_utils.hpp"
#include "nav2_util/robot_utils.hpp"
#include "trajectory_adapter.hpp"

namespace linear_mpc_controller
{

namespace
{
#if __has_include("nav2_core/controller_exceptions.hpp")
using InvalidPathException = nav2_core::InvalidPath;
using NoValidControlException = nav2_core::NoValidControl;
using ControllerTFException = nav2_core::ControllerTFError;
#else
using InvalidPathException = nav2_core::PlannerException;
using NoValidControlException = nav2_core::PlannerException;
using ControllerTFException = nav2_core::PlannerException;
#endif
double wrapAngle(double a)
{
  a = std::fmod(a + M_PI, 2.0 * M_PI);
  if (a < 0.0) a += 2.0 * M_PI;
  return a - M_PI;
}
}  // namespace

void LinearMpcNav2Controller::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent;
  plugin_name_ = std::move(name);
  tf_ = std::move(tf);
  auto node = parent.lock();
  logger_ = node->get_logger();
  RCLCPP_INFO(logger_, "Configuring %s", plugin_name_.c_str());

  // costmap handle is used ONLY for the base frame id (scope comment).
  if (costmap_ros != nullptr) {
    base_frame_id_ = costmap_ros->getBaseFrameID();
  }
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".odom_frame_id", rclcpp::ParameterValue("odom"));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".Ts", rclcpp::ParameterValue(0.05));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".N", rclcpp::ParameterValue(25));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".v_max", rclcpp::ParameterValue(0.5));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".v_min", rclcpp::ParameterValue(0.0));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".omega_max", rclcpp::ParameterValue(2.0));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".a_max", rclcpp::ParameterValue(1.0));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".alpha_max", rclcpp::ParameterValue(2.0));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".Q_diag",
    rclcpp::ParameterValue(std::vector<double>{60.0, 10.0, 2.0, 1.0}));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".Q_F_diag",
    rclcpp::ParameterValue(std::vector<double>{120.0, 20.0, 4.0, 2.0}));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".S_diag",
    rclcpp::ParameterValue(std::vector<double>{0.5, 0.5}));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".qp_max_iter", rclcpp::ParameterValue(1500));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".terminal_stop_margin", rclcpp::ParameterValue(0.20));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".qp_fail_max", rclcpp::ParameterValue(3));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".ambiguous_max", rclcpp::ParameterValue(5));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".tf_tolerance", rclcpp::ParameterValue(0.2));

  // V2 adapter & real-car control upgrades
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".adapter_v_default", rclcpp::ParameterValue(0.5));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".adapter_curve_speed", rclcpp::ParameterValue(0.6));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".adapter_a_dec", rclcpp::ParameterValue(0.0));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".adapter_v_end", rclcpp::ParameterValue(0.0));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".enable_delay_compensation", rclcpp::ParameterValue(false));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".control_delay_s", rclcpp::ParameterValue(0.05));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".tau_v_s", rclcpp::ParameterValue(0.08));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".tau_omega_s", rclcpp::ParameterValue(0.08));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".enable_yaw_dob", rclcpp::ParameterValue(false));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".dob_cutoff_hz", rclcpp::ParameterValue(2.0));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".dob_max_disturbance_rad_s", rclcpp::ParameterValue(0.35));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".enable_terminal_docking", rclcpp::ParameterValue(false));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".dock_enter_dist_m", rclcpp::ParameterValue(0.10));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".dock_pos_tol_m", rclcpp::ParameterValue(0.006));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".dock_yaw_tol_rad", rclcpp::ParameterValue(0.026));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".dock_v_min_crawl", rclcpp::ParameterValue(0.055));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".dock_omega_min_align", rclcpp::ParameterValue(0.18));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".dock_v_max", rclcpp::ParameterValue(0.12));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".dock_omega_max", rclcpp::ParameterValue(0.8));

  odom_frame_id_ = node->get_parameter(plugin_name_ + ".odom_frame_id").as_string();
  params_.Ts = node->get_parameter(plugin_name_ + ".Ts").as_double();
  params_.N = node->get_parameter(plugin_name_ + ".N").as_int();
  params_.v_max = node->get_parameter(plugin_name_ + ".v_max").as_double();
  params_.v_min = node->get_parameter(plugin_name_ + ".v_min").as_double();
  params_.omega_max = node->get_parameter(plugin_name_ + ".omega_max").as_double();
  params_.a_max = node->get_parameter(plugin_name_ + ".a_max").as_double();
  params_.alpha_max = node->get_parameter(plugin_name_ + ".alpha_max").as_double();
  const auto q_diag = node->get_parameter(plugin_name_ + ".Q_diag").as_double_array();
  if (q_diag.size() == 4) {
    params_.Q = Eigen::Vector4d(q_diag[0], q_diag[1], q_diag[2], q_diag[3]).asDiagonal();
  }
  const auto qf_diag = node->get_parameter(plugin_name_ + ".Q_F_diag").as_double_array();
  if (qf_diag.size() == 4) {
    params_.Q_F = Eigen::Vector4d(qf_diag[0], qf_diag[1], qf_diag[2], qf_diag[3]).asDiagonal();
  }
  const auto s_diag = node->get_parameter(plugin_name_ + ".S_diag").as_double_array();
  if (s_diag.size() == 2) {
    params_.S = Eigen::Vector2d(s_diag[0], s_diag[1]).asDiagonal();
  }
  params_.qp_max_iter = node->get_parameter(plugin_name_ + ".qp_max_iter").as_int();
  terminal_stop_margin_ =
    node->get_parameter(plugin_name_ + ".terminal_stop_margin").as_double();
  qp_fail_max_ = node->get_parameter(plugin_name_ + ".qp_fail_max").as_int();
  qp_fail_monitor_.setMaxFails(qp_fail_max_);
  ambiguous_max_ = node->get_parameter(plugin_name_ + ".ambiguous_max").as_int();
  tf_tolerance_ = node->get_parameter(plugin_name_ + ".tf_tolerance").as_double();

  adapter_v_default_ = node->get_parameter(plugin_name_ + ".adapter_v_default").as_double();
  adapter_curve_speed_ = node->get_parameter(plugin_name_ + ".adapter_curve_speed").as_double();
  adapter_a_dec_ = node->get_parameter(plugin_name_ + ".adapter_a_dec").as_double();
  adapter_v_end_ = node->get_parameter(plugin_name_ + ".adapter_v_end").as_double();

  enable_delay_compensation_ =
    node->get_parameter(plugin_name_ + ".enable_delay_compensation").as_bool();
  DelayPredictorParams dp;
  dp.delay_s = node->get_parameter(plugin_name_ + ".control_delay_s").as_double();
  dp.tau_v_s = node->get_parameter(plugin_name_ + ".tau_v_s").as_double();
  dp.tau_omega_s = node->get_parameter(plugin_name_ + ".tau_omega_s").as_double();
  delay_predictor_.setParams(dp);

  enable_yaw_dob_ = node->get_parameter(plugin_name_ + ".enable_yaw_dob").as_bool();
  YawDobParams yd;
  yd.Ts = params_.Ts;
  yd.tau_omega_s = dp.tau_omega_s;
  yd.cutoff_hz = node->get_parameter(plugin_name_ + ".dob_cutoff_hz").as_double();
  yd.max_disturbance_rad_s =
    node->get_parameter(plugin_name_ + ".dob_max_disturbance_rad_s").as_double();
  yaw_dob_.setParams(yd);

  enable_terminal_docking_ =
    node->get_parameter(plugin_name_ + ".enable_terminal_docking").as_bool();
  TerminalDockingParams td;
  td.enter_dist_m = node->get_parameter(plugin_name_ + ".dock_enter_dist_m").as_double();
  td.pos_tol_m = node->get_parameter(plugin_name_ + ".dock_pos_tol_m").as_double();
  td.yaw_tol_rad = node->get_parameter(plugin_name_ + ".dock_yaw_tol_rad").as_double();
  td.v_min_crawl = node->get_parameter(plugin_name_ + ".dock_v_min_crawl").as_double();
  td.omega_min_align = node->get_parameter(plugin_name_ + ".dock_omega_min_align").as_double();
  td.v_max_dock = node->get_parameter(plugin_name_ + ".dock_v_max").as_double();
  td.omega_max_dock = node->get_parameter(plugin_name_ + ".dock_omega_max").as_double();
  terminal_docking_.setParams(td);

  RCLCPP_INFO(
    logger_,
    "%s configured: Ts=%.3f N=%d v_max=%.2f omega_max=%.2f "
    "terminal_stop_margin=%.2f",
    plugin_name_.c_str(), params_.Ts, params_.N, params_.v_max,
    params_.omega_max, terminal_stop_margin_);
}

void LinearMpcNav2Controller::cleanup() { controller_.reset(); }

void LinearMpcNav2Controller::activate()
{
  RCLCPP_INFO(logger_, "%s activated", plugin_name_.c_str());
}

void LinearMpcNav2Controller::deactivate()
{
  RCLCPP_INFO(logger_, "%s deactivated", plugin_name_.c_str());
}

void LinearMpcNav2Controller::setPlan(const nav_msgs::msg::Path & plan)
{
  if (plan.poses.size() < 2) {
    // B6B.2: fail HERE, never accept and fail later in
    // computeVelocityCommands -- the error location must match its cause.
    throw InvalidPathException("B6B: plan has < 2 poses");
  }
  path_frame_id_ = plan.header.frame_id;
  AdapterParams ap;
  ap.v_default = std::min(params_.v_max, adapter_v_default_);
  ap.v_max = params_.v_max;
  ap.curve_speed = adapter_curve_speed_;
  ap.omega_max = params_.omega_max;
  ap.a_dec = adapter_a_dec_;
  ap.v_end = adapter_v_end_;
  std::vector<TrackPoint> traj = adaptPath(plan, ap);
  if (traj.size() < 2) {
    throw InvalidPathException("B6B: adaptPath produced < 2 points");
  }
  controller_ = std::make_unique<LinearMpcController>(params_, traj);
  controller_->setReference(traj);   // resets gate + reacquire (A5.1/A4.2)
  path_len_ = traj.back().s;
  const auto & gp = plan.poses.back().pose;
  goal_x_ = gp.position.x;
  goal_y_ = gp.position.y;
  const double qnorm = std::hypot(
    std::hypot(gp.orientation.x, gp.orientation.y),
    std::hypot(gp.orientation.z, gp.orientation.w));
  goal_yaw_ = (qnorm > 1e-6)
    ? wrapAngle(2.0 * std::atan2(gp.orientation.z, gp.orientation.w))
    : traj.back().yaw;
  has_plan_ = true;
  qp_fail_monitor_.reset();
  delay_predictor_.reset();
  yaw_dob_.reset();
  terminal_docking_.reset();
  ambiguous_run_ = 0;
  last_cmd_v_ = last_cmd_w_ = 0.0;
  RCLCPP_INFO(logger_, "setPlan: %zu points, L=%.3f m in frame %s",
              traj.size(), path_len_, path_frame_id_.c_str());
}

geometry_msgs::msg::TwistStamped LinearMpcNav2Controller::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker *)
{
  if (!has_plan_ || !controller_) {
    throw NoValidControlException("B6B: no plan set");
  }
  // Frame discipline: transform the ROBOT POSE into the PATH frame (one tf
  // lookup per cycle).  NEVER re-adapt/re-setPlan per cycle -- that resets
  // the projection gate every Ts (silent-error trap #1).
  geometry_msgs::msg::PoseStamped pose_path;
  if (pose.header.frame_id != path_frame_id_) {
    try {
      pose_path = tf_->transform(
        pose, path_frame_id_,
        tf2::durationFromSec(tf_tolerance_));
    } catch (const tf2::ExtrapolationException &) {
      try {
        auto pose_latest = pose;
        pose_latest.header.stamp = rclcpp::Time(0, 0, RCL_ROS_TIME);
        pose_path = tf_->transform(
          pose_latest, path_frame_id_,
          tf2::durationFromSec(tf_tolerance_));
      } catch (const tf2::TransformException & e) {
        throw ControllerTFException("B6B: tf transform failed: " +
                                           std::string(e.what()));
      }
    } catch (const tf2::TransformException & e) {
      // B6B.2: untrustworthy pose -> no extrapolation with stale TF
      throw ControllerTFException("B6B: tf transform failed: " +
                                         std::string(e.what()));
    }
  } else {
    pose_path = pose;
  }
  double px = pose_path.pose.position.x;
  double py = pose_path.pose.position.y;
  double yaw = wrapAngle(2.0 * std::atan2(
    pose_path.pose.orientation.z, pose_path.pose.orientation.w));
  double v_in = velocity.linear.x;
  double w_in = velocity.angular.z;

  const double pose_stamp_s =
    static_cast<double>(pose.header.stamp.sec) +
    static_cast<double>(pose.header.stamp.nanosec) * 1e-9;
  double t_now_s = pose_stamp_s;
  if (auto node = node_.lock()) {
    t_now_s = node->now().seconds();
    if (pose_stamp_s > 0.0 && (t_now_s - pose_stamp_s) > 0.5) {
      throw ControllerTFException(
        "B6B: stale robot pose TF (" +
        std::to_string(t_now_s - pose_stamp_s) + "s)");
    }
  }
  if (enable_delay_compensation_) {
    const PredictedState pred = delay_predictor_.predict(t_now_s, px, py, yaw, v_in, w_in);
    px = pred.x;
    py = pred.y;
    yaw = pred.yaw;
    v_in = pred.v;
    w_in = pred.omega;
  }

  const double dist_to_goal = std::hypot(goal_x_ - px, goal_y_ - py);
  const double dock_enter = terminal_docking_.params().enter_dist_m;
  const bool at_arc_end = controller_->acceptedArc() >= (path_len_ - dock_enter);
  const bool near_end_arc = controller_->acceptedArc() >= (path_len_ - 2.0 * dock_enter);
  if (enable_terminal_docking_ &&
      (terminal_docking_.isActive() || at_arc_end || (near_end_arc && dist_to_goal <= dock_enter)))
  {
    const TerminalDockingResult dock_res = terminal_docking_.update(
      px, py, yaw, goal_x_, goal_y_, goal_yaw_, true, at_arc_end);
    double v_dock = dock_res.v_cmd;
    double w_dock = dock_res.omega_cmd;
    const double w_dock_nom = w_dock;
    if (speed_limit_active_) {
      const double lim = speed_limit_percentage_
                           ? params_.v_max * std::abs(speed_limit_) / 100.0
                           : std::abs(speed_limit_);
      v_dock = std::clamp(v_dock, -lim, lim);
    }
    if (enable_yaw_dob_) {
      const bool active = !terminal_docking_.isSettled() &&
        (std::fabs(v_dock) > 1e-3);
      const double d_hat = yaw_dob_.update(last_cmd_w_, velocity.angular.z, active);
      if (active) {
        w_dock = std::clamp(w_dock - d_hat, -params_.omega_max, params_.omega_max);
      }
    }
    // Record nominal (pre-DOB) angular command for delay predictor because DOB
    // already cancels plant disturbance in the loop.
    delay_predictor_.recordCommand(t_now_s, v_dock, w_dock_nom);
    last_cmd_v_ = v_dock;
    last_cmd_w_ = w_dock;
    geometry_msgs::msg::TwistStamped cmd;
    cmd.header.stamp = pose.header.stamp;
    cmd.header.frame_id = base_frame_id_;
    cmd.twist.linear.x = v_dock;
    cmd.twist.angular.z = w_dock;
    return cmd;
  }

  const MpcCycleResult res = controller_->computeCycle(px, py, yaw, v_in, w_in);

  // ---- B6B.2 failure contract ---------------------------------------
  if (res.health == HealthState::EMERGENCY_STOP) {
    if (res.reason.find("PROJECTION_LOST") != std::string::npos) {
      // A4.2 seeking timed out: the ONLY exit of the reacquire protocol on
      // the Nav2 side.  Reset the gate state so a later setPlan starts clean.
      has_plan_ = false;
      controller_.reset();
      throw NoValidControlException("B6B: PROJECTION_LOST");
    }
    if (res.reason.find("PROJECTION_AMBIGUOUS") != std::string::npos ||
        res.projection_stage == 3) {
      ++ambiguous_run_;
      if (ambiguous_run_ > ambiguous_max_) {
        has_plan_ = false;
        controller_.reset();
        throw NoValidControlException("B6B: PROJECTION_AMBIGUOUS");
      }
      geometry_msgs::msg::TwistStamped stop;
      stop.header.stamp = pose.header.stamp;
      stop.twist.linear.x = 0.0;
      stop.twist.angular.z = 0.0;
      return stop;
    }
  }
  // ---- A4.2 seeking / probation handled FIRST (review fix) -----------
  // SEEKING runs NO QP: the core returns early and qp_status keeps its
  // default kFailed.  Counting that toward qp_fail_max would clear the
  // controller after a few seeking cycles instead of letting the reacquire
  // protocol time out on its own (reacquire_timeout_steps).  Probation DOES
  // run the QP but is also self-bounded -- inside it we NEVER throw.
  // Output shaping lives in safety/reacquire_command.hpp; the QP-failure
  // accounting in safety/qp_fail_monitor.hpp skips these cycles, mirroring
  // the early return below (both are unit-tested ROS-free).
  if (res.reacquire_seeking || res.in_probation) {
    geometry_msgs::msg::TwistStamped cmd;
    cmd.header.stamp = pose.header.stamp;
    cmd.header.frame_id = base_frame_id_;
    // A4.2: bounded decel-to-zero / probation -- return zero-or-capped,
    // NEVER throw (bounded by reacquire_timeout_steps / probation_steps).
    ReacquireCommandParams rp;
    rp.v_max = params_.v_max;
    rp.omega_max = params_.omega_max;
    rp.a_max = params_.a_max;
    rp.v_probation = params_.v_probation;
    rp.terminal_stop_margin = terminal_stop_margin_;
    rp.speed_limit_active = speed_limit_active_;
    rp.speed_limit = speed_limit_;
    rp.speed_limit_percentage = speed_limit_percentage_;
    double v_out = 0.0;
    double w_out = 0.0;
    shapeReacquireCommand(res, rp, path_len_, v_out, w_out);
    cmd.twist.linear.x = v_out;
    cmd.twist.angular.z = w_out;
    last_cmd_v_ = v_out;
    last_cmd_w_ = w_out;
    return cmd;
  }

  // ---- B6B.2 QP-failure contract (normal tracking only) --------------
  // QpFailMonitor re-implements the exact policy that used to live here:
  // ++ on kFailed, one-step recovery credit on a later kSolved, abort when
  // the run exceeds qp_fail_max.  record() also ignores SEEKING / PROBATION
  // cycles outright, so the exclusion survives any future call-order change.
  if (qp_fail_monitor_.record(res)) {
    has_plan_ = false;
    controller_.reset();
    throw NoValidControlException("B6B: QP failed beyond qp_fail_max");
  }

  // ---- B6B.1: two independent speed limits, take the min -------------
  // external setSpeedLimit() writes speed_limit_* ONLY; A4.2 probation
  // writes nothing here (it is applied inside the core via v_probation).
  double v_allow = params_.v_max;
  if (speed_limit_active_) {
    const double lim = speed_limit_percentage_
                         ? params_.v_max * std::abs(speed_limit_) / 100.0
                         : std::abs(speed_limit_);
    v_allow = std::min(v_allow, lim);
  }
  double v = std::clamp(res.v_cmd, -v_allow, v_allow);
  double w = std::clamp(
    res.omega_cmd, -params_.omega_max, params_.omega_max);
  const double w_nom = w;

  if (enable_yaw_dob_) {
    const bool dob_active = (std::fabs(v) > 1e-3 || std::fabs(w) > 1e-3);
    const double d_hat = yaw_dob_.update(last_cmd_w_, velocity.angular.z, dob_active);
    if (dob_active) {
      w = std::clamp(w - d_hat, -params_.omega_max, params_.omega_max);
    }
  }

  // ---- terminal stop (real controller feature, docx B6B spec part 3) --
  // When V2 terminal docking is disabled, keep the legacy terminal-stop clamp
  // so existing behavior & tests are preserved.
  if (!enable_terminal_docking_) {
    const double remaining =
      std::max(0.0, path_len_ - res.accepted_arc - terminal_stop_margin_);
    const double v_term =
      std::sqrt(2.0 * std::max(params_.a_max, 1e-6) * remaining);
    v = std::clamp(v, -v_term, v_term);
  }

  delay_predictor_.recordCommand(t_now_s, v, w_nom);

  geometry_msgs::msg::TwistStamped cmd;
  cmd.header.stamp = pose.header.stamp;
  cmd.header.frame_id = base_frame_id_;
  cmd.twist.linear.x = v;
  cmd.twist.angular.z = w;
  last_cmd_v_ = v;
  last_cmd_w_ = w;
  return cmd;
}

void LinearMpcNav2Controller::setSpeedLimit(
  const double & speed_limit, const bool & percentage)
{
  // B6B.1: this method NEVER touches probation state; it only records the
  // external (Speed Filter / BT / manual) limit.  The composite min is
  // applied at output time.
  if (speed_limit < 0.0) {
    speed_limit_active_ = false;
    return;
  }
  speed_limit_active_ = true;
  speed_limit_percentage_ = percentage;
  speed_limit_ = speed_limit;
}

}  // namespace linear_mpc_controller

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  linear_mpc_controller::LinearMpcNav2Controller, nav2_core::Controller)
