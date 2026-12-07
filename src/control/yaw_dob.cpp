#include "linear_mpc_controller/control/yaw_dob.hpp"

#include <algorithm>
#include <cmath>

namespace linear_mpc_controller
{

namespace
{
constexpr double kPi = 3.14159265358979323846;
}  // namespace

void YawDisturbanceObserver::reset()
{
  omega_nom_ = 0.0;
  d_hat_ = 0.0;
}

double YawDisturbanceObserver::update(
  double omega_cmd_delayed, double omega_meas_imu, bool active)
{
  if (!std::isfinite(omega_cmd_delayed) || !std::isfinite(omega_meas_imu)) {
    return d_hat_;
  }
  const double ts = std::max(1e-3, params_.Ts);
  const double alpha_plant = (params_.tau_omega_s > 1e-6)
    ? (1.0 - std::exp(-ts / params_.tau_omega_s))
    : 1.0;

  // Nominal yaw-rate model driven by the delayed command sent to the chassis.
  omega_nom_ += alpha_plant * (omega_cmd_delayed - omega_nom_);

  if (!active) {
    omega_nom_ = omega_meas_imu;
    d_hat_ *= std::clamp(params_.decay_rate, 0.0, 1.0);
    if (std::fabs(d_hat_) < 1e-5) {
      d_hat_ = 0.0;
    }
    return d_hat_;
  }

  // Residual between actual IMU angular rate and nominal plant prediction.
  const double residual = omega_meas_imu - omega_nom_;
  const double wc = 2.0 * kPi * std::max(0.05, params_.cutoff_hz);
  const double alpha_q = (wc * ts) / (1.0 + wc * ts);
  d_hat_ += alpha_q * (residual - d_hat_);
  d_hat_ = std::clamp(
    d_hat_, -params_.max_disturbance_rad_s, params_.max_disturbance_rad_s);
  return d_hat_;
}

}  // namespace linear_mpc_controller
