#include <cassert>
#include <cmath>
#include <iostream>
#include <vector>

#include "linear_mpc_controller/control/frenet_corridor.hpp"
#include "linear_mpc_controller/mpc/linear_mpc.hpp"

using namespace linear_mpc_controller;

namespace
{

std::vector<TrackPoint> makeStraight(double length_m, double v_ref)
{
  std::vector<TrackPoint> traj;
  const int n = static_cast<int>(std::round(length_m / 0.02)) + 1;
  for (int i = 0; i < n; ++i) {
    TrackPoint pt;
    pt.s = i * 0.02;
    pt.x = pt.s;
    pt.y = 0.0;
    pt.yaw = 0.0;
    pt.kappa = 0.0;
    pt.v = v_ref;
    traj.push_back(pt);
  }
  return traj;
}

std::vector<TrackPoint> makeSCurve(double length_m, double amp_m, double v_ref)
{
  std::vector<TrackPoint> traj;
  const int n = 101;
  double s_acc = 0.0;
  for (int i = 0; i < n; ++i) {
    const double x = length_m * static_cast<double>(i) / (n - 1);
    const double w = kPi / length_m;
    const double y = 0.5 * amp_m * (1.0 - std::cos(w * x));
    const double dy = 0.5 * amp_m * w * std::sin(w * x);
    const double ddy = 0.5 * amp_m * w * w * std::cos(w * x);
    if (i > 0) {
      s_acc += std::hypot(x - traj.back().x, y - traj.back().y);
    }
    TrackPoint pt;
    pt.s = s_acc;
    pt.x = x;
    pt.y = y;
    pt.yaw = std::atan(dy);
    pt.kappa = ddy / std::pow(1.0 + dy * dy, 1.5);
    pt.v = v_ref;
    traj.push_back(pt);
  }
  return traj;
}

void testOpenHallway()
{
  FrenetCorridorParams cp;
  FrenetCorridorExtractor ext(cp);
  auto traj = makeStraight(1.6, 0.18);
  MpcParams mp;
  mp.Ts = 0.10;
  mp.N = 25;
  CondensedMpcProblem prob(mp, traj, 0.0);

  auto hallway = [](double /*x*/, double y) {
    return std::fabs(y) > 0.70;
  };
  const auto bounds = ext.extract(prob.anchors(), 0.0, hallway);
  assert(static_cast<int>(bounds.size()) == mp.N);
  assert(ext.preferredSide() == 0);
  for (const auto & b : bounds) {
    assert(b.ey_min < -0.45);
    assert(b.ey_max >  0.45);
    assert(std::fabs(b.ey_ref) < 1e-9);
  }
}

void testOnPathCenteredBoxAndHysteresis()
{
  FrenetCorridorParams cp;
  cp.half_width_m = 0.75;
  cp.robot_radius_m = 0.11;
  cp.safety_margin_m = 0.07;  // r_safe = 0.18
  cp.comfort_margin_m = 0.06;
  cp.hysteresis_bonus_m = 0.08;
  FrenetCorridorExtractor ext(cp);

  auto traj = makeStraight(1.8, 0.18);
  MpcParams mp;
  mp.Ts = 0.10;
  mp.N = 25;
  CondensedMpcProblem prob(mp, traj, 0.35);

  // 20x20 cm box sitting DEAD-CENTER on the path at x in [0.70, 0.90], y in [-0.10, +0.10]
  auto box_on_path = [](double x, double y) {
    if (std::fabs(y) > 0.72) return true;
    if (x >= 0.70 && x <= 0.90 && std::fabs(y) <= 0.10) return true;
    return false;
  };

  // Start slightly left (+0.02 m) -> must commit to LEFT passage (+y)
  const auto b1 = ext.extract(prob.anchors(), 0.02, box_on_path);
  assert(static_cast<int>(b1.size()) == mp.N);
  assert(ext.preferredSide() == 1);

  bool saw_box_shift = false;
  for (int k = 0; k < mp.N; ++k) {
    const double ax = prob.anchors()[static_cast<std::size_t>(k + 1)].x;
    if (ax >= 0.72 && ax <= 0.88) {
      // Must NOT collapse to [0, 0]; must select left free passage >= +0.10 + 0.18 = +0.28 m
      assert(b1[static_cast<std::size_t>(k)].ey_min > 0.25);
      assert(b1[static_cast<std::size_t>(k)].ey_max > 0.45);
      assert(b1[static_cast<std::size_t>(k)].ey_ref > 0.28);
      saw_box_shift = true;
    }
  }
  assert(saw_box_shift);
  // Preview ramp must start shifting ey_ref > 0 well ahead of x = 0.70
  assert(b1.front().ey_ref > 0.02);

  // Next tick: even with -0.02 m sensor jitter, hysteresis must hold LEFT side (+1)!
  const auto b2 = ext.extract(prob.anchors(), -0.02, box_on_path);
  assert(ext.preferredSide() == 1);
  assert(b2.front().ey_ref > 0.0);
}

void testNarrowSqueezeAndReset()
{
  FrenetCorridorParams cp;
  cp.half_width_m = 0.75;
  cp.robot_radius_m = 0.11;
  cp.safety_margin_m = 0.07;  // r_safe = 0.18, min_pass_width = 0.24
  FrenetCorridorExtractor ext(cp);

  auto traj = makeStraight(1.6, 0.18);
  MpcParams mp;
  mp.Ts = 0.10;
  mp.N = 25;
  CondensedMpcProblem prob(mp, traj, 0.25);

  // Squeeze passage on the right: y in [-0.30, -0.12] (width 0.18 m < min_pass_width)
  auto narrow_gap = [](double x, double y) {
    if (x >= 0.50 && x <= 0.90) {
      return !(y >= -0.30 && y <= -0.12);
    }
    return std::fabs(y) > 0.70;
  };

  const auto bounds = ext.extract(prob.anchors(), 0.0, narrow_gap);
  assert(static_cast<int>(bounds.size()) == mp.N);
  assert(ext.preferredSide() == -1);
  for (const auto & b : bounds) {
    assert(std::isfinite(b.ey_min));
    assert(std::isfinite(b.ey_max));
    assert(std::isfinite(b.ey_ref));
    assert(b.ey_min <= b.ey_max + 1e-9);
  }

  ext.reset();
  assert(ext.preferredSide() == 0);
}

void testExactPenaltyAndInfeasibilityImmunity()
{
  auto traj = makeStraight(1.8, 0.18);
  MpcParams mp;
  mp.Ts = 0.10;
  mp.cmd_dt = 0.05;
  mp.N = 25;
  mp.v_min = 0.0;
  mp.v_max = 0.22;
  mp.omega_max = 1.0;
  mp.a_max = 0.55;
  mp.alpha_max = 2.0;
  mp.corridor_slack_l1 = 120.0;
  mp.corridor_slack_l2 = 400.0;

  // 1) Feasible shifted corridor: exact penalty must keep slack == 0
  {
    LinearMpcController ctrl(mp, traj);
    ctrl.setCorridorProvider([&](const std::vector<TrackPoint> &, double) {
      std::vector<CorridorStepBound> c(static_cast<std::size_t>(mp.N));
      for (int k = 0; k < mp.N; ++k) {
        c[static_cast<std::size_t>(k)].ey_min = (k < 6) ? -0.30 : 0.12;
        c[static_cast<std::size_t>(k)].ey_max = 0.50;
        c[static_cast<std::size_t>(k)].ey_ref = (k < 6) ? 0.03 * (k + 1) : 0.18;
      }
      return c;
    });
    const auto res = ctrl.computeCycle(0.0, 0.0, 0.0, 0.15, 0.0);
    assert(res.qp_status == QpSolution::Status::kSolved);
    assert(res.max_corridor_slack < 1e-4);
    assert(res.omega_cmd > 0.05);  // actively steers left into corridor
  }

  // 2) Sudden obstacle intrusion (e_y = 0, step 0 already demands e_y >= +0.25):
  //    hard constraint would be INFEASIBLE, soft slack must stay kSolved!
  {
    LinearMpcController ctrl(mp, traj);
    ctrl.setCorridorProvider([&](const std::vector<TrackPoint> &, double) {
      std::vector<CorridorStepBound> c(static_cast<std::size_t>(mp.N));
      for (auto & b : c) {
        b.ey_min = 0.25;
        b.ey_max = 0.55;
        b.ey_ref = 0.31;
      }
      return c;
    });
    const auto res = ctrl.computeCycle(0.0, 0.0, 0.0, 0.15, 0.0);
    assert(res.qp_status == QpSolution::Status::kSolved ||
           res.qp_status == QpSolution::Status::kApproximate);
    assert(res.max_corridor_slack > 0.20);
    assert(res.omega_cmd > 0.05);
    assert(res.constraint_violation < 1e-4);
  }
}

void testPersistentOsqpHotUpdatesAcrossCurvature()
{
  auto traj = makeSCurve(1.5, 0.30, 0.18);
  MpcParams mp;
  mp.Ts = 0.10;
  mp.cmd_dt = 0.05;
  mp.N = 25;
  mp.v_min = 0.0;
  mp.v_max = 0.22;
  mp.omega_max = 1.0;
  mp.a_max = 0.55;
  mp.alpha_max = 2.0;

  FrenetCorridorExtractor ext;
  LinearMpcController ctrl(mp, traj);
  ctrl.setCorridorProvider([&](const std::vector<TrackPoint> & anchors, double ey) {
    return ext.extract(anchors, ey, [](double, double y) { return std::fabs(y) > 0.90; });
  });

  double x = 0.0, y = 0.0, yaw = 0.0, v = 0.0, w = 0.0;
  double max_us_after_warmup = 0.0;
  const int n_steps = 60;
  for (int step = 0; step < n_steps; ++step) {
    const auto res = ctrl.computeCycle(x, y, yaw, v, w);
    assert(res.qp_status == QpSolution::Status::kSolved ||
           res.qp_status == QpSolution::Status::kApproximate);
    if (step > 0) {
      max_us_after_warmup = std::max(max_us_after_warmup, res.qp_time_us);
    }
    v = res.v_cmd;
    w = res.omega_cmd;
    x += v * std::cos(yaw) * 0.05;
    y += v * std::sin(yaw) * 0.05;
    yaw += w * 0.05;
  }

  // Must setup OSQP workspace EXACTLY ONCE and hot-update all remaining 59 steps!
  std::cout << "[test_frenet_corridor] persistent OSQP setup_count=" << ctrl.solverSetupCount()
            << " hot_update_count=" << ctrl.solverHotUpdateCount()
            << " max_hot_solve_us=" << max_us_after_warmup << "\n";
  assert(ctrl.solverSetupCount() == 1);
  assert(ctrl.solverHotUpdateCount() == static_cast<std::size_t>(n_steps - 1));
}

void testThinLidarFrontWallNoBlindHole()
{
  FrenetCorridorParams cp;
  cp.half_width_m = 0.75;
  cp.robot_radius_m = 0.11;
  cp.safety_margin_m = 0.07;  // r_safe = 0.18, r_lon = 0.145
  cp.comfort_margin_m = 0.06;
  cp.hysteresis_bonus_m = 0.08;
  FrenetCorridorExtractor ext(cp);

  auto traj = makeStraight(1.8, 0.18);
  MpcParams mp;
  mp.Ts = 0.10;
  mp.N = 25;
  CondensedMpcProblem prob(mp, traj, 0.50);

  // Real-LiDAR 1-cell thin front face (5 cm deep at x in [0.80, 0.85], empty behind)
  auto thin_wall = [](double x, double y) {
    if (std::fabs(y) > 0.72) return true;
    return (x >= 0.80 && x <= 0.85 && std::fabs(y) <= 0.10);
  };

  const auto bounds = ext.extract(prob.anchors(), 0.02, thin_wall);
  assert(static_cast<int>(bounds.size()) == mp.N);
  assert(ext.preferredSide() == 1);

  const double r_lon = cp.robot_radius_m + 0.5 * cp.safety_margin_m;
  int checked = 0;
  for (int k = 0; k < mp.N; ++k) {
    const double ax = prob.anchors()[static_cast<std::size_t>(k + 1)].x;
    if (ax >= (0.80 - r_lon + 0.01) && ax <= (0.85 + r_lon - 0.01)) {
      assert(bounds[static_cast<std::size_t>(k)].ey_min > 0.25);
      assert(bounds[static_cast<std::size_t>(k)].ey_ref > 0.25);
      ++checked;
    }
  }
  assert(checked >= 10);
}

void testHomotopyHysteresisSuppressesOneCellLidarJitter()
{
  FrenetCorridorParams cp;
  cp.half_width_m = 0.75;
  cp.robot_radius_m = 0.11;
  cp.safety_margin_m = 0.09;  // r_safe = 0.20
  cp.comfort_margin_m = 0.06;
  // Use default hysteresis_bonus_m (0.22) & side_switch_debounce_ticks (4)
  FrenetCorridorExtractor ext(cp);

  auto traj = makeStraight(1.8, 0.18);
  MpcParams mp;
  mp.Ts = 0.10;
  mp.N = 25;
  CondensedMpcProblem prob(mp, traj, 0.35);

  auto make_box = [](double y_lo, double y_hi) {
    return [y_lo, y_hi](double x, double y) {
      if (std::fabs(y) > 0.72) return true;
      return (x >= 0.70 && x <= 0.76 && y >= y_lo && y <= y_hi);
    };
  };

  auto check_shifted_left = [&](const std::vector<CorridorStepBound> & b) {
    int n_obs = 0;
    for (int k = 0; k < mp.N; ++k) {
      const double ax = prob.anchors()[static_cast<std::size_t>(k + 1)].x;
      if (ax >= 0.65 && ax <= 0.80) {
        assert(b[static_cast<std::size_t>(k)].ey_ref > 0.25);
        ++n_obs;
      }
    }
    assert(n_obs >= 3);
  };

  // Tick 1: slightly biased right -> LEFT (+1) is clearly closer -> commit LEFT
  const auto b1 = ext.extract(prob.anchors(), 0.0, make_box(-0.15, 0.08));
  assert(ext.preferredSide() == 1);
  check_shifted_left(b1);

  // Tick 2 & 3: 1-cell (+5 cm) and 2-cell (+10 cm) LiDAR jitter on left edge -> must stay LEFT (+1)
  const auto b2 = ext.extract(prob.anchors(), 0.0, make_box(-0.15, 0.13));
  assert(ext.preferredSide() == 1);
  check_shifted_left(b2);

  const auto b3 = ext.extract(prob.anchors(), 0.0, make_box(-0.15, 0.18));
  assert(ext.preferredSide() == 1);
  check_shifted_left(b3);

  // Tick 4: extreme 1-tick right-favoring glitch (left still passable 0.42 m >= 0.24 m)
  // -> homotopy lock keeps BOTH preferredSide() and bounds ey_ref on LEFT (no domino flip)!
  const auto b4 = ext.extract(prob.anchors(), 0.0, make_box(-0.15, 0.30));
  assert(ext.preferredSide() == 1);
  check_shifted_left(b4);

  // Tick 5: left passage completely blocked (< min_pass_width) -> must flip to RIGHT (-1) immediately
  auto blocked_left = [](double x, double y) {
    if (std::fabs(y) > 0.72) return true;
    if (x >= 0.70 && x <= 0.76) {
      return (y >= 0.20) || (y >= -0.15 && y <= 0.08);
    }
    return false;
  };
  ext.extract(prob.anchors(), 0.0, blocked_left);
  assert(ext.preferredSide() == -1);
}

void testHomotopyLockPreventsCornerDominoFlip()
{
  FrenetCorridorParams cp;
  cp.half_width_m = 0.75;
  cp.robot_radius_m = 0.11;
  cp.safety_margin_m = 0.09;  // r_safe = 0.20, r_lon = 0.155
  cp.comfort_margin_m = 0.06;
  cp.hysteresis_bonus_m = 0.22;
  FrenetCorridorExtractor ext(cp);

  auto traj = makeStraight(1.8, 0.18);
  MpcParams mp;
  mp.Ts = 0.10;
  mp.N = 25;
  CondensedMpcProblem prob(mp, traj, 0.50);  // anchors[1..25] span x = 0.518..0.950 m

  // Tick 1: left-biased obstacle -> commits to RIGHT (-1)
  auto initial_left_biased = [](double x, double y) {
    if (std::fabs(y) > 0.72) return true;
    return (x >= 0.45 && x <= 1.15 && y >= -0.08 && y <= 0.18);
  };
  ext.extract(prob.anchors(), 0.0, initial_left_biased);
  assert(ext.preferredSide() == -1);

  // Tick 2 (Run 08 corner domino scenario):
  // Leading face (x < 0.68, hitting k=0 at x=0.518) only leaves left near centerline (ey_lo=+0.11 m vs right -0.36 m),
  // while subsequent sections (x >= 0.68) are full-width symmetric. Homotopy lock must hold ALL N=25 steps RIGHT!
  auto domino_obs = [](double x, double y) {
    if (std::fabs(y) > 0.72) return true;
    if (x >= 0.45 && x < 0.68) {
      return (y >= -0.16 && y <= -0.09);
    }
    if (x >= 0.68 && x <= 1.15) {
      return (y >= -0.16 && y <= 0.16);
    }
    return false;
  };
  const auto b2 = ext.extract(prob.anchors(), -0.10, domino_obs);
  assert(static_cast<int>(b2.size()) == mp.N);
  assert(ext.preferredSide() == -1);
  for (int k = 0; k < mp.N; ++k) {
    assert(b2[static_cast<std::size_t>(k)].ey_max < 0.0);
    assert(b2[static_cast<std::size_t>(k)].ey_ref < 0.0);
  }

  // Tick 3: sudden blockage on RIGHT -> immediate 1-tick release to LEFT (+1)
  auto blocked_right = [](double x, double y) {
    if (std::fabs(y) > 0.72) return true;
    if (x >= 0.45 && x <= 1.15) {
      return (y <= -0.10) || (std::fabs(y) <= 0.16);
    }
    return false;
  };
  ext.extract(prob.anchors(), -0.10, blocked_right);
  assert(ext.preferredSide() == 1);
}

}  // namespace

int main()
{
  testOpenHallway();
  testOnPathCenteredBoxAndHysteresis();
  testNarrowSqueezeAndReset();
  testExactPenaltyAndInfeasibilityImmunity();
  testPersistentOsqpHotUpdatesAcrossCurvature();
  testThinLidarFrontWallNoBlindHole();
  testHomotopyHysteresisSuppressesOneCellLidarJitter();
  testHomotopyLockPreventsCornerDominoFlip();
  std::cout << "ALL FRENET CORRIDOR & PERSISTENT OSQP TESTS PASSED.\n";
  return 0;
}
