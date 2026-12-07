#include "linear_mpc_controller/control/delay_predictor.hpp"
#include "linear_mpc_controller/control/terminal_docking.hpp"
#include "linear_mpc_controller/control/yaw_dob.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>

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

void testDelayPredictor()
{
  using namespace linear_mpc_controller;
  DelayPredictorParams p;
  p.delay_s = 0.0;
  KinematicDelayPredictor zero_pred(p);
  zero_pred.recordCommand(0.0, 0.2, 0.5);
  const auto z = zero_pred.predict(0.1, 1.0, 2.0, 0.3, 0.15, 0.2);
  assert(std::fabs(z.x - 1.0) < 1e-12);
  assert(std::fabs(z.y - 2.0) < 1e-12);
  assert(std::fabs(z.yaw - 0.3) < 1e-12);

  // Positive delay forward rollout under constant turning command.
  p.delay_s = 0.10;
  p.tau_v_s = 0.0;
  p.tau_omega_s = 0.0;
  p.dt_step = 0.005;
  KinematicDelayPredictor pred(p);
  pred.recordCommand(0.0, 0.20, 0.50);
  const auto res = pred.predict(0.20, 0.0, 0.0, 0.0, 0.20, 0.50);
  // Over dt=0.1s with v=0.2, w=0.5: yaw=0.05 rad, x ~= 0.02 m, y ~= 0.0005 m
  assert(std::fabs(res.yaw - 0.05) < 1e-4);
  assert(std::fabs(res.x - 0.20 * std::sin(0.05) / 0.50) < 1e-4);
  assert(std::fabs(res.y - 0.20 * (1.0 - std::cos(0.05)) / 0.50) < 1e-4);
}

void testYawDob()
{
  using namespace linear_mpc_controller;
  YawDobParams p;
  p.Ts = 0.05;
  p.tau_omega_s = 0.08;
  p.cutoff_hz = 2.0;
  p.max_disturbance_rad_s = 0.35;
  YawDisturbanceObserver dob(p);

  // Constant positive disturbance +0.18 rad/s: d_hat should converge near +0.18 within 0.6 s.
  double d_hat = 0.0;
  double w_true = 0.0;
  const double alpha = 1.0 - std::exp(-p.Ts / p.tau_omega_s);
  for (int k = 0; k < 15; ++k) {
    const double w_cmd = 0.4;
    w_true += alpha * (w_cmd - w_true);
    d_hat = dob.update(w_cmd, w_true + 0.18, true);
  }
  assert(std::fabs(d_hat - 0.18) < 0.03);

  // Symmetry under negative disturbance.
  YawDisturbanceObserver dob_neg(p);
  double d_neg = 0.0;
  double w_true_neg = 0.0;
  for (int k = 0; k < 15; ++k) {
    const double w_cmd = -0.4;
    w_true_neg += alpha * (w_cmd - w_true_neg);
    d_neg = dob_neg.update(w_cmd, w_true_neg - 0.18, true);
  }
  assert(std::fabs(d_neg + d_hat) < 1e-9);

  // Clamping bound check.
  for (int k = 0; k < 40; ++k) {
    d_hat = dob.update(0.0, 2.0, true);
  }
  assert(d_hat <= p.max_disturbance_rad_s + 1e-12);

  // Smooth decay when inactive.
  for (int k = 0; k < 60; ++k) {
    d_hat = dob.update(0.0, 0.0, false);
  }
  assert(std::fabs(d_hat) < 1e-4);
}

void testTerminalDocking()
{
  using namespace linear_mpc_controller;
  TerminalDockingParams p;
  TerminalDockingController dock(p);

  // Test multiple initial offsets inside enter_dist_m = 0.10.
  const double cases[4][3] = {
    {0.08, 0.02, 0.25},
    {0.06, -0.03, -0.35},
    {-0.02, 0.005, 0.10},  // slight overshoot -> reverse recovery
    {0.09, 0.00, 0.40},
  };

  const double dt = 0.05;
  for (int c = 0; c < 4; ++c) {
    dock.reset();
    double x = -cases[c][0];
    double y = -cases[c][1];
    double yaw = -cases[c][2];
    bool settled = false;
    for (int step = 0; step < 120; ++step) {
      const auto res = dock.update(x, y, yaw, 0.0, 0.0, 0.0, true);
      if (res.phase == TerminalDockingResult::Phase::kSettled) {
        settled = true;
        assert(res.v_cmd == 0.0 && res.omega_cmd == 0.0);
        break;
      }
      const double yaw_mid = yaw + 0.5 * res.omega_cmd * dt;
      x += res.v_cmd * std::cos(yaw_mid) * dt;
      y += res.v_cmd * std::sin(yaw_mid) * dt;
      yaw = wrapAngle(yaw + res.omega_cmd * dt);
    }
    assert(settled);
    assert(std::hypot(x, y) <= p.pos_tol_m + 1e-6);
    assert(std::fabs(yaw) <= p.yaw_tol_rad + 1e-6);

    // Hysteresis: small 1.2x perturbation inside 2x tolerance keeps settled state.
    const auto hold = dock.update(
      p.pos_tol_m * 1.1, 0.0, p.yaw_tol_rad * 1.1, 0.0, 0.0, 0.0, true);
    assert(hold.phase == TerminalDockingResult::Phase::kSettled);
    assert(hold.v_cmd == 0.0 && hold.omega_cmd == 0.0);
  }
}

}  // namespace

int main()
{
  testDelayPredictor();
  testYawDob();
  testTerminalDocking();
  std::printf("test_v2_control_modules: ALL PASSED\n");
  return 0;
}
