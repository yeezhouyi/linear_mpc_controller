#include "nav2_mpc_controller.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#if __has_include("nav2_core/controller_exceptions.hpp")
#include "nav2_core/controller_exceptions.hpp"
#else
#include "nav2_core/exceptions.hpp"
#endif
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav2_util/robot_utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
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
  costmap_ros_ = std::move(costmap_ros);
  auto node = parent.lock();
  logger_ = node->get_logger();
  RCLCPP_INFO(logger_, "Configuring %s", plugin_name_.c_str());

  if (costmap_ros_ != nullptr) {
    base_frame_id_ = costmap_ros_->getBaseFrameID();
  }
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".odom_frame_id", rclcpp::ParameterValue("odom"));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".Ts", rclcpp::ParameterValue(0.05));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".cmd_dt", rclcpp::ParameterValue(0.0));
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
    node, plugin_name_ + ".qp_abs_tol", rclcpp::ParameterValue(1e-6));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".qp_rel_tol", rclcpp::ParameterValue(1e-5));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".terminal_stop_margin", rclcpp::ParameterValue(0.20));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".qp_fail_max", rclcpp::ParameterValue(3));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".ambiguous_max", rclcpp::ParameterValue(5));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".tf_tolerance", rclcpp::ParameterValue(0.2));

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
    node, plugin_name_ + ".dob_max_disturbance_rad_s", rclcpp::ParameterValue(0.45));

  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".enable_terminal_docking", rclcpp::ParameterValue(false));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".dock_enter_dist_m", rclcpp::ParameterValue(0.10));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".dock_pos_tol_m", rclcpp::ParameterValue(0.015));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".dock_yaw_tol_rad", rclcpp::ParameterValue(0.035));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".dock_v_min_crawl", rclcpp::ParameterValue(0.055));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".dock_omega_min_align", rclcpp::ParameterValue(0.32));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".dock_v_max", rclcpp::ParameterValue(0.12));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".dock_omega_max", rclcpp::ParameterValue(0.8));

  // V2.1 Frenet soft-corridor obstacle avoidance parameters
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".enable_corridor_constraints", rclcpp::ParameterValue(false));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".corridor_half_width_m", rclcpp::ParameterValue(0.75));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".corridor_scan_step_m", rclcpp::ParameterValue(0.025));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".corridor_robot_radius_m", rclcpp::ParameterValue(0.11));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".corridor_safety_margin_m", rclcpp::ParameterValue(0.07));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".corridor_comfort_margin_m", rclcpp::ParameterValue(0.06));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".corridor_ramp_slope", rclcpp::ParameterValue(0.45));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".corridor_hysteresis_bonus_m", rclcpp::ParameterValue(0.08));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".corridor_slack_l1", rclcpp::ParameterValue(120.0));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".corridor_slack_l2", rclcpp::ParameterValue(400.0));

  odom_frame_id_ = node->get_parameter(plugin_name_ + ".odom_frame_id").as_string();
  params_.Ts = node->get_parameter(plugin_name_ + ".Ts").as_double();
  params_.cmd_dt = node->get_parameter(plugin_name_ + ".cmd_dt").as_double();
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
  params_.qp_abs_tol = node->get_parameter(plugin_name_ + ".qp_abs_tol").as_double();
  params_.qp_rel_tol = node->get_parameter(plugin_name_ + ".qp_rel_tol").as_double();
  params_.corridor_slack_l1 =
    node->get_parameter(plugin_name_ + ".corridor_slack_l1").as_double();
  params_.corridor_slack_l2 =
    node->get_parameter(plugin_name_ + ".corridor_slack_l2").as_double();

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
  yd.Ts = (params_.cmd_dt > 0.0) ? params_.cmd_dt : params_.Ts;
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

  enable_corridor_constraints_ =
    node->get_parameter(plugin_name_ + ".enable_corridor_constraints").as_bool();
  FrenetCorridorParams cp;
  cp.half_width_m =
    node->get_parameter(plugin_name_ + ".corridor_half_width_m").as_double();
  cp.scan_step_m =
    node->get_parameter(plugin_name_ + ".corridor_scan_step_m").as_double();
  cp.robot_radius_m =
    node->get_parameter(plugin_name_ + ".corridor_robot_radius_m").as_double();
  cp.safety_margin_m =
    node->get_parameter(plugin_name_ + ".corridor_safety_margin_m").as_double();
  cp.comfort_margin_m =
    node->get_parameter(plugin_name_ + ".corridor_comfort_margin_m").as_double();
  cp.ramp_slope =
    node->get_parameter(plugin_name_ + ".corridor_ramp_slope").as_double();
  cp.hysteresis_bonus_m =
    node->get_parameter(plugin_name_ + ".corridor_hysteresis_bonus_m").as_double();
  corridor_extractor_.setParams(cp);

  corridor_pub_ = node->create_publisher<visualization_msgs::msg::MarkerArray>(
    "corridor_markers", rclcpp::QoS(1));

  RCLCPP_INFO(
    logger_,
    "%s configured: Ts=%.3f cmd_dt=%.3f N=%d v_max=%.2f omega_max=%.2f corridor=%d",
    plugin_name_.c_str(), params_.Ts, params_.cmd_dt, params_.N, params_.v_max,
    params_.omega_max, static_cast<int>(enable_corridor_constraints_));
}

void LinearMpcNav2Controller::cleanup()
{
  controller_.reset();
  corridor_pub_.reset();
}

void LinearMpcNav2Controller::activate()
{
  if (corridor_pub_) {
    corridor_pub_->on_activate();
  }
  RCLCPP_INFO(logger_, "%s activated", plugin_name_.c_str());
}

void LinearMpcNav2Controller::deactivate()
{
  if (corridor_pub_) {
    corridor_pub_->on_deactivate();
  }
  RCLCPP_INFO(logger_, "%s deactivated", plugin_name_.c_str());
}

void LinearMpcNav2Controller::setPlan(const nav_msgs::msg::Path & plan)
{
  if (plan.poses.size() < 2) {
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
  controller_->setReference(traj);
  corridor_extractor_.reset();

  if (enable_corridor_constraints_ && costmap_ros_ != nullptr) {
    controller_->setCorridorProvider(
      [this](const std::vector<TrackPoint> & anchors, double current_ey)
        -> std::vector<CorridorStepBound>
      {
        if (!path_to_costmap_valid_ || costmap_ros_ == nullptr) {
          return {};
        }
        nav2_costmap_2d::Costmap2D * cm = costmap_ros_->getCostmap();
        if (cm == nullptr) {
          return {};
        }
        std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(cm->getMutex()));
        auto is_lethal = [this, cm](double px_path, double py_path) -> bool {
          const double wx = p2c_cos_ * px_path - p2c_sin_ * py_path + p2c_tx_;
          const double wy = p2c_sin_ * px_path + p2c_cos_ * py_path + p2c_ty_;
          unsigned int mx = 0, my = 0;
          if (!cm->worldToMap(wx, wy, mx, my)) {
            return false;
          }
          return cm->getCost(mx, my) == nav2_costmap_2d::LETHAL_OBSTACLE;
        };
        return corridor_extractor_.extract(anchors, current_ey, is_lethal);
      });
  }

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

double LinearMpcNav2Controller::applyAngularResidual(
  double v_cmd, double w_nom, double w_meas, bool allow_active)
{
  double w = w_nom;
  if (enable_yaw_dob_) {
    const bool active = allow_active &&
      (std::fabs(v_cmd) > 1e-3 || (!terminal_docking_.isActive() && std::fabs(w_nom) > 1e-3));
    const double d_hat = yaw_dob_.update(last_cmd_w_, w_meas, active);
    if (active) {
      w = std::clamp(w - d_hat, -params_.omega_max, params_.omega_max);
    }
  }
  return w;
}

void LinearMpcNav2Controller::updatePathToCostmapTransform()
{
  path_to_costmap_valid_ = false;
  if (!enable_corridor_constraints_ || costmap_ros_ == nullptr) {
    return;
  }
  const std::string cm_frame = costmap_ros_->getGlobalFrameID();
  if (cm_frame.empty() || cm_frame == path_frame_id_) {
    p2c_tx_ = 0.0;
    p2c_ty_ = 0.0;
    p2c_cos_ = 1.0;
    p2c_sin_ = 0.0;
    path_to_costmap_valid_ = true;
    return;
  }
  if (!tf_) {
    return;
  }
  try {
    const auto tf_msg = tf_->lookupTransform(
      cm_frame, path_frame_id_, tf2::TimePointZero);
    p2c_tx_ = tf_msg.transform.translation.x;
    p2c_ty_ = tf_msg.transform.translation.y;
    const double th = 2.0 * std::atan2(
      tf_msg.transform.rotation.z, tf_msg.transform.rotation.w);
    p2c_cos_ = std::cos(th);
    p2c_sin_ = std::sin(th);
    path_to_costmap_valid_ = true;
  } catch (const tf2::TransformException &) {
    path_to_costmap_valid_ = false;
  }
}

void LinearMpcNav2Controller::publishCorridorMarkers(
  const MpcCycleResult & res, const rclcpp::Time & stamp)
{
  if (!corridor_pub_ || !corridor_pub_->is_activated()) {
    return;
  }
  if ((cycle_diag_ % 2) != 0) {
    return;
  }
  const std::size_t n = res.anchors_used.size();
  if (n < 2 || res.corridor_used.size() != n) {
    return;
  }

  visualization_msgs::msg::MarkerArray arr;
  auto make_strip = [&](int id, const std::string & ns,
                        float r, float g, float b, float a, float width)
  {
    visualization_msgs::msg::Marker m;
    m.header.frame_id = path_frame_id_;
    m.header.stamp = stamp;
    m.ns = ns;
    m.id = id;
    m.type = visualization_msgs::msg::Marker::LINE_STRIP;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.pose.orientation.w = 1.0;
    m.scale.x = width;
    m.color.r = r;
    m.color.g = g;
    m.color.b = b;
    m.color.a = a;
    return m;
  };

  auto left_m  = make_strip(0, "frenet_corridor", 0.10f, 0.85f, 0.30f, 0.90f, 0.020f);
  auto right_m = make_strip(1, "frenet_corridor", 0.10f, 0.85f, 0.30f, 0.90f, 0.020f);
  auto ref_m   = make_strip(2, "frenet_corridor", 0.00f, 0.85f, 0.95f, 0.90f, 0.015f);
  auto pred_m  = make_strip(3, "mpc_prediction",  1.00f, 0.55f, 0.00f, 0.95f, 0.025f);

  for (std::size_t k = 0; k < n; ++k) {
    const TrackPoint & a = res.anchors_used[k];
    const CorridorStepBound & cb = res.corridor_used[k];
    const double nx = -std::sin(a.yaw);
    const double ny =  std::cos(a.yaw);

    geometry_msgs::msg::Point p_l, p_r, p_c, p_p;
    p_l.x = a.x + cb.ey_max * nx;
    p_l.y = a.y + cb.ey_max * ny;
    p_l.z = 0.03;

    p_r.x = a.x + cb.ey_min * nx;
    p_r.y = a.y + cb.ey_min * ny;
    p_r.z = 0.03;

    p_c.x = a.x + cb.ey_ref * nx;
    p_c.y = a.y + cb.ey_ref * ny;
    p_c.z = 0.03;

    left_m.points.push_back(p_l);
    right_m.points.push_back(p_r);
    ref_m.points.push_back(p_c);

    if (k < res.predicted_ey.size()) {
      p_p.x = a.x + res.predicted_ey[k] * nx;
      p_p.y = a.y + res.predicted_ey[k] * ny;
      p_p.z = 0.04;
      pred_m.points.push_back(p_p);
    }
  }

  arr.markers.push_back(std::move(left_m));
  arr.markers.push_back(std::move(right_m));
  arr.markers.push_back(std::move(ref_m));
  if (pred_m.points.size() >= 2) {
    arr.markers.push_back(std::move(pred_m));
  }
  corridor_pub_->publish(arr);
}

geometry_msgs::msg::TwistStamped LinearMpcNav2Controller::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker *)
{
  if (!has_plan_ || !controller_) {
    throw NoValidControlException("B6B: no plan set");
  }
  geometry_msgs::msg::PoseStamped pose_path;
  if (pose.header.frame_id != path_frame_id_) {
    if (tf_tolerance_ <= 0.0) {
      try {
        const auto tf_msg = tf_->lookupTransform(
          path_frame_id_, pose.header.frame_id, tf2::TimePointZero);
        tf2::doTransform(pose, pose_path, tf_msg);
      } catch (const tf2::TransformException & e) {
        throw ControllerTFException("B6B: tf transform failed: " +
                                           std::string(e.what()));
      }
    } else {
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
        throw ControllerTFException("B6B: tf transform failed: " +
                                           std::string(e.what()));
      }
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
    w_dock = applyAngularResidual(
      v_dock, w_dock_nom, velocity.angular.z, !terminal_docking_.isSettled());
    delay_predictor_.recordCommand(t_now_s, v_dock, w_dock_nom);
    geometry_msgs::msg::TwistStamped cmd;
    cmd.header.stamp = pose.header.stamp;
    cmd.header.frame_id = base_frame_id_;
    cmd.twist.linear.x = v_dock;
    cmd.twist.angular.z = w_dock;
    last_cmd_v_ = v_dock;
    last_cmd_w_ = w_dock;
    return cmd;
  }

  updatePathToCostmapTransform();
  const MpcCycleResult res = controller_->computeCycle(
    px, py, yaw, v_in, w_in);
  ++cycle_diag_;
  publishCorridorMarkers(res, pose.header.stamp);

  if (res.health == HealthState::EMERGENCY_STOP) {
    if (res.reason.find("PROJECTION_LOST") != std::string::npos) {
      has_plan_ = false;
      controller_.reset();
      throw NoValidControlException("B6B: PROJECTION_LOST");
    }
    if (res.reason.find("AMBIGUOUS") != std::string::npos ||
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

  if (res.reacquire_seeking || res.in_probation) {
    geometry_msgs::msg::TwistStamped cmd;
    cmd.header.stamp = pose.header.stamp;
    cmd.header.frame_id = base_frame_id_;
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

  if (qp_fail_monitor_.record(res)) {
    has_plan_ = false;
    controller_.reset();
    throw NoValidControlException("B6B: QP failed beyond qp_fail_max");
  }

  double v_allow = params_.v_max;
  if (speed_limit_active_) {
    const double lim = speed_limit_percentage_
                         ? params_.v_max * std::abs(speed_limit_) / 100.0
                         : std::abs(speed_limit_);
    v_allow = std::min(v_allow, lim);
  }
  double v = std::clamp(res.v_cmd, -v_allow, v_allow);
  const double w_nom = std::clamp(
    res.omega_cmd, -params_.omega_max, params_.omega_max);
  const double w = applyAngularResidual(v, w_nom, velocity.angular.z, true);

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
