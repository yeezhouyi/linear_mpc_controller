#include "linear_mpc_controller/control/terminal_docking.hpp"

#include <algorithm>
#include <cmath>

namespace linear_mpc_controller
{

namespace
{
constexpr double kPi = 3.14159265358979323846;

double wrapAngle(double a)
{
  a = std::fmod(a + kPi, 2.0 * kPi);
  if (a < 0.0) {
    a += 2.0 * kPi;
  }
  return a - kPi;
}

double applyStictionFloor(double val, double floor_mag, double dead_eps)
{
  if (std::fabs(val) <= dead_eps) {
    return 0.0;
  }
  if (std::fabs(val) < floor_mag) {
    return (val > 0.0) ? floor_mag : -floor_mag;
  }
  return val;
}
}  // namespace

void TerminalDockingController::reset()
{
  phase_ = TerminalDockingResult::Phase::kInactive;
  settle_count_ = 0;
}

TerminalDockingResult TerminalDockingController::update(
  double px, double py, double yaw,
  double goal_x, double goal_y, double goal_yaw,
  bool allow_enter,
  bool force_enter)
{
  TerminalDockingResult out;
  const double dx = goal_x - px;
  const double dy = goal_y - py;
  const double rho = std::hypot(dx, dy);
  const double e_yaw = wrapAngle(goal_yaw - yaw);
  const double along = dx * std::cos(yaw) + dy * std::sin(yaw);
  out.rho_m = rho;
  out.yaw_err_rad = e_yaw;

  if (phase_ == TerminalDockingResult::Phase::kInactive) {
    if (!allow_enter || (!force_enter && rho > params_.enter_dist_m)) {
      out.phase = TerminalDockingResult::Phase::kInactive;
      return out;
    }
    phase_ = TerminalDockingResult::Phase::kApproach;
    settle_count_ = 0;
  }

  if (phase_ == TerminalDockingResult::Phase::kSettled) {
    // 2x hysteresis: stay locked unless externally disturbed well outside tolerance.
    if (rho <= 2.0 * params_.pos_tol_m && std::fabs(e_yaw) <= 2.0 * params_.yaw_tol_rad) {
      out.phase = TerminalDockingResult::Phase::kSettled;
      out.v_cmd = 0.0;
      out.omega_cmd = 0.0;
      return out;
    }
    phase_ = (rho > 2.0 * params_.pos_tol_m)
      ? TerminalDockingResult::Phase::kApproach
      : TerminalDockingResult::Phase::kAlignYaw;
    settle_count_ = 0;
  }

  if (phase_ == TerminalDockingResult::Phase::kApproach) {
    if (rho <= 1.5 * params_.pos_tol_m || (along <= 0.0 && rho <= 2.0 * params_.pos_tol_m)) {
      phase_ = TerminalDockingResult::Phase::kAlignYaw;
      settle_count_ = 0;
    } else {
      const double bearing = std::atan2(dy, dx);
      double alpha = wrapAngle(bearing - yaw);
      double dir = 1.0;

      // Gentle reverse recovery only when goal is behind the robot within max_reverse_m.
      if (params_.reverse_allowed && along < 0.0 && rho <= params_.max_reverse_m &&
        std::fabs(alpha) > 0.5 * kPi)
      {
        dir = -1.0;
        alpha = wrapAngle(alpha + kPi);
      }

      const double beta = wrapAngle(goal_yaw - yaw - alpha);
      double v_raw = dir * params_.k_rho * rho * std::max(0.0, std::cos(alpha));
      double w_raw = 0.0;
      if (dir > 0.0 && std::fabs(alpha) > 0.85) {
        // Rotate first before driving forward if severely misaligned.
        v_raw = 0.0;
        w_raw = applyStictionFloor(params_.k_alpha * alpha, params_.omega_min_align, 1e-4);
      } else {
        v_raw = applyStictionFloor(v_raw, params_.v_min_crawl, 1e-4);
        // Taper polar bearing weight near zero range to avoid atan2(dy, dx) whip.
        const double bear_blend = std::clamp(
          (rho - params_.pos_tol_m) / std::max(0.035, 3.0 * params_.pos_tol_m), 0.0, 1.0);
        w_raw =
          bear_blend * (params_.k_alpha * alpha + params_.k_beta * beta) +
          (1.0 - bear_blend) * (params_.k_yaw_align * e_yaw);
      }
      out.phase = TerminalDockingResult::Phase::kApproach;
      out.v_cmd = std::clamp(v_raw, -params_.v_max_dock, params_.v_max_dock);
      out.omega_cmd = std::clamp(w_raw, -params_.omega_max_dock, params_.omega_max_dock);
      return out;
    }
  }

  // ALIGN_YAW phase
  if (rho > 3.0 * params_.pos_tol_m) {
    phase_ = TerminalDockingResult::Phase::kApproach;
    settle_count_ = 0;
    return update(px, py, yaw, goal_x, goal_y, goal_yaw, allow_enter);
  }

  if (std::fabs(e_yaw) <= params_.yaw_tol_rad) {
    ++settle_count_;
    out.v_cmd = 0.0;
    out.omega_cmd = 0.0;
    if (settle_count_ >= std::max(1, params_.settle_cycles)) {
      phase_ = TerminalDockingResult::Phase::kSettled;
    }
    out.phase = phase_;
    return out;
  }

  settle_count_ = 0;
  double w_align = params_.k_yaw_align * e_yaw;
  w_align = applyStictionFloor(w_align, params_.omega_min_align, 1e-4);
  out.phase = TerminalDockingResult::Phase::kAlignYaw;
  out.v_cmd = 0.0;
  out.omega_cmd = std::clamp(w_align, -params_.omega_max_dock, params_.omega_max_dock);
  return out;
}

}  // namespace linear_mpc_controller
