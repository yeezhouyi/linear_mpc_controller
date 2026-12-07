#include "linear_mpc_controller/control/delay_predictor.hpp"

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
}  // namespace

void KinematicDelayPredictor::reset()
{
  history_.clear();
}

void KinematicDelayPredictor::recordCommand(double t_s, double v_cmd, double omega_cmd)
{
  if (!std::isfinite(t_s) || !std::isfinite(v_cmd) || !std::isfinite(omega_cmd)) {
    return;
  }
  if (!history_.empty() && t_s < history_.back().t_s) {
    history_.clear();
  }
  history_.push_back(TimedCommand{t_s, v_cmd, omega_cmd});
  const double min_t = t_s - std::max(0.2, params_.max_history_s);
  while (history_.size() > 2 && history_.front().t_s < min_t) {
    history_.pop_front();
  }
}

void KinematicDelayPredictor::commandAt(double t_s, double & v_cmd, double & omega_cmd) const
{
  if (history_.empty()) {
    v_cmd = 0.0;
    omega_cmd = 0.0;
    return;
  }
  // Return latest command issued at or before t_s (ZOH).
  for (auto it = history_.rbegin(); it != history_.rend(); ++it) {
    if (it->t_s <= t_s) {
      v_cmd = it->v_cmd;
      omega_cmd = it->omega_cmd;
      return;
    }
  }
  v_cmd = history_.front().v_cmd;
  omega_cmd = history_.front().omega_cmd;
}

PredictedState KinematicDelayPredictor::predict(
  double t_now_s, double px, double py, double yaw, double v, double omega) const
{
  PredictedState st{px, py, wrapAngle(yaw), v, omega};
  if (params_.delay_s <= 1e-6 || history_.empty()) {
    return st;
  }

  const double dt_nom = std::max(1e-3, params_.dt_step);
  const int steps = std::max(1, static_cast<int>(std::ceil(params_.delay_s / dt_nom)));
  const double dt = params_.delay_s / static_cast<double>(steps);
  const double t_start = t_now_s - params_.delay_s;

  for (int i = 0; i < steps; ++i) {
    const double t_sample = t_start + (static_cast<double>(i) + 0.5) * dt;
    double v_cmd = 0.0;
    double w_cmd = 0.0;
    commandAt(t_sample, v_cmd, w_cmd);

    const double alpha_v = (params_.tau_v_s > 1e-6)
      ? (1.0 - std::exp(-dt / params_.tau_v_s))
      : 1.0;
    const double alpha_w = (params_.tau_omega_s > 1e-6)
      ? (1.0 - std::exp(-dt / params_.tau_omega_s))
      : 1.0;

    const double v_next = st.v + alpha_v * (v_cmd - st.v);
    const double w_next = st.omega + alpha_w * (w_cmd - st.omega);
    const double v_mid = 0.5 * (st.v + v_next);
    const double w_mid = 0.5 * (st.omega + w_next);
    const double yaw_mid = st.yaw + 0.5 * w_mid * dt;

    st.x += v_mid * std::cos(yaw_mid) * dt;
    st.y += v_mid * std::sin(yaw_mid) * dt;
    st.yaw = wrapAngle(st.yaw + w_mid * dt);
    st.v = v_next;
    st.omega = w_next;
  }
  return st;
}

}  // namespace linear_mpc_controller
