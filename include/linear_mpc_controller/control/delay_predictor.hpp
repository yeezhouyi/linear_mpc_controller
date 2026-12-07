#ifndef LINEAR_MPC_CONTROLLER__CONTROL__DELAY_PREDICTOR_HPP_
#define LINEAR_MPC_CONTROLLER__CONTROL__DELAY_PREDICTOR_HPP_

#include <deque>

namespace linear_mpc_controller
{

struct DelayPredictorParams
{
  double delay_s = 0.05;
  double tau_v_s = 0.08;
  double tau_omega_s = 0.08;
  double dt_step = 0.01;
  double max_history_s = 1.0;
};

struct PredictedState
{
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
  double v = 0.0;
  double omega = 0.0;
};

/// Forward-predicts differential-drive state across known command-to-actuation
/// delay using recent ring-buffered commands and first-order actuator lag.
class KinematicDelayPredictor
{
public:
  explicit KinematicDelayPredictor(const DelayPredictorParams & params = DelayPredictorParams())
  : params_(params) {}

  void setParams(const DelayPredictorParams & params) { params_ = params; }
  const DelayPredictorParams & params() const { return params_; }

  void reset();
  void recordCommand(double t_s, double v_cmd, double omega_cmd);

  PredictedState predict(
    double t_now_s, double px, double py, double yaw, double v, double omega) const;

private:
  struct TimedCommand
  {
    double t_s = 0.0;
    double v_cmd = 0.0;
    double omega_cmd = 0.0;
  };

  void commandAt(double t_s, double & v_cmd, double & omega_cmd) const;

  DelayPredictorParams params_;
  std::deque<TimedCommand> history_;
};

}  // namespace linear_mpc_controller

#endif  // LINEAR_MPC_CONTROLLER__CONTROL__DELAY_PREDICTOR_HPP_
