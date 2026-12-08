#ifndef LINEAR_MPC_CONTROLLER__CONTROL__YAW_DOB_HPP_
#define LINEAR_MPC_CONTROLLER__CONTROL__YAW_DOB_HPP_

namespace linear_mpc_controller
{

struct YawDobParams
{
  double Ts = 0.05;
  double tau_omega_s = 0.08;
  double cutoff_hz = 2.0;
  double max_disturbance_rad_s = 0.35;
  double decay_rate = 0.85;
};

/// Discrete Q-filtered Yaw Disturbance Observer (DOB).
/// Estimates lumped yaw disturbances (effective track-width mismatch, caster
/// stiction, floor friction asymmetry) from commanded vs measured yaw rate.
/// Feedforward compensation: omega_compensated = omega_mpc - d_hat.
class YawDisturbanceObserver
{
public:
  explicit YawDisturbanceObserver(const YawDobParams & params = YawDobParams())
  : params_(params) {}

  void setParams(const YawDobParams & params) { params_ = params; }
  const YawDobParams & params() const { return params_; }

  void reset();
  double update(double omega_cmd_delayed, double omega_meas_imu, bool active);
  double currentDisturbance() const { return d_hat_; }

private:
  YawDobParams params_;
  double omega_nom_ = 0.0;
  double d_hat_ = 0.0;
};

}  // namespace linear_mpc_controller

#endif  // LINEAR_MPC_CONTROLLER__CONTROL__YAW_DOB_HPP_
