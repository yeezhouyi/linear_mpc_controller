#ifndef LINEAR_MPC_CONTROLLER__CONTROL__TERMINAL_DOCKING_HPP_
#define LINEAR_MPC_CONTROLLER__CONTROL__TERMINAL_DOCKING_HPP_

namespace linear_mpc_controller
{

struct TerminalDockingParams
{
  double enter_dist_m = 0.10;
  double pos_tol_m = 0.006;
  double yaw_tol_rad = 0.026;
  double k_rho = 1.2;
  double k_alpha = 2.4;
  double k_beta = -0.6;
  double k_yaw_align = 2.2;
  double v_min_crawl = 0.055;
  double v_max_dock = 0.12;
  double omega_min_align = 0.18;
  double omega_max_dock = 0.8;
  int settle_cycles = 5;
  bool reverse_allowed = true;
  double max_reverse_m = 0.03;
};

struct TerminalDockingResult
{
  enum class Phase { kInactive, kApproach, kAlignYaw, kSettled };
  Phase phase = Phase::kInactive;
  double v_cmd = 0.0;
  double omega_cmd = 0.0;
  double rho_m = 0.0;
  double yaw_err_rad = 0.0;
};

/// Two-stage smooth SE(2) terminal pose docking controller:
///   APPROACH  -> polar pose feedback with stiction floor & bounded reverse recovery
///   ALIGN_YAW -> pure rotation final yaw convergence
///   SETTLED   -> zero-hold with 2x hysteresis to prevent limit-cycle hunting
class TerminalDockingController
{
public:
  explicit TerminalDockingController(
    const TerminalDockingParams & params = TerminalDockingParams())
  : params_(params) {}

  void setParams(const TerminalDockingParams & params) { params_ = params; }
  const TerminalDockingParams & params() const { return params_; }

  void reset();
  bool isActive() const { return phase_ != TerminalDockingResult::Phase::kInactive; }
  bool isSettled() const { return phase_ == TerminalDockingResult::Phase::kSettled; }

  TerminalDockingResult update(
    double px, double py, double yaw,
    double goal_x, double goal_y, double goal_yaw,
    bool allow_enter,
    bool force_enter = false);

private:
  TerminalDockingParams params_;
  TerminalDockingResult::Phase phase_ = TerminalDockingResult::Phase::kInactive;
  int settle_count_ = 0;
};

}  // namespace linear_mpc_controller

#endif  // LINEAR_MPC_CONTROLLER__CONTROL__TERMINAL_DOCKING_HPP_
