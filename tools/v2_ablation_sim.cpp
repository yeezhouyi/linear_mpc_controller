#include "linear_mpc_controller/control/delay_predictor.hpp"
#include "linear_mpc_controller/control/terminal_docking.hpp"
#include "linear_mpc_controller/control/yaw_dob.hpp"
#include "linear_mpc_controller/model/differential_drive_model.hpp"
#include "linear_mpc_controller/mpc/linear_mpc.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace
{

using namespace linear_mpc_controller;

constexpr double kPi = 3.14159265358979323846;

double wrapAngle(double a)
{
  a = std::fmod(a + kPi, 2.0 * kPi);
  if (a < 0.0) {
    a += 2.0 * kPi;
  }
  return a - kPi;
}

enum class Tier { kA0Legacy, kA1Calibrated, kA2DelayDock, kA3FullDob };

struct Metrics
{
  double lat_rms_mm = 0.0;
  double max_lat_mm = 0.0;
  double endpoint_mm = 0.0;
  double heading_deg = 0.0;
  double qp_p99_us = 0.0;
};

struct PlantConfig
{
  double track_width_true = 0.1317;
  double track_width_odom = 0.1317;
  double yaw_gain_mismatch = 0.835;
  double tau_v = 0.08;
  double tau_w = 0.08;
  double delay_s = 0.05;
  double caster_stiction_rad_s = 0.06;
  double deadband_stiction_v = 0.045;
  bool uncompensated_deadband = false;
  bool filtered_odom_lag = false;
};

std::vector<TrackPoint> makePath(
  const std::string & kind, double v_cruise, double a_dec, double v_end)
{
  std::vector<TrackPoint> pts;
  const double ds = 0.01;
  if (kind == "straight_1_2m") {
    const int n = 121;
    for (int i = 0; i < n; ++i) {
      TrackPoint p;
      p.s = i * ds;
      p.x = p.s;
      p.y = 0.0;
      p.yaw = 0.0;
      p.kappa = 0.0;
      p.v = v_cruise;
      pts.push_back(p);
    }
  } else if (kind == "arc_90deg_r045") {
    const double R = 0.45;
    const double L = 0.5 * kPi * R;
    const int n = static_cast<int>(std::round(L / ds)) + 1;
    for (int i = 0; i < n; ++i) {
      const double s = std::min(L, i * ds);
      const double th = s / R;
      TrackPoint p;
      p.s = s;
      p.x = R * std::sin(th);
      p.y = R * (1.0 - std::cos(th));
      p.yaw = th;
      p.kappa = 1.0 / R;
      p.v = std::min(v_cruise, 0.16);
      pts.push_back(p);
    }
  } else {
    // Compact S-curve (~1.42 m): two opposing 60 deg arcs of radius 0.65 m.
    const double R = 0.65;
    const double half_L = (kPi / 3.0) * R;
    const int n_half = static_cast<int>(std::round(half_L / ds));
    double s = 0.0;
    for (int i = 0; i <= n_half; ++i) {
      const double th = (i * ds) / R;
      TrackPoint p;
      p.s = s;
      p.x = R * std::sin(th);
      p.y = R * (1.0 - std::cos(th));
      p.yaw = th;
      p.kappa = 1.0 / R;
      p.v = std::min(v_cruise, 0.16);
      pts.push_back(p);
      s += ds;
    }
    const TrackPoint join = pts.back();
    const double th0 = join.yaw;
    for (int i = 1; i <= n_half; ++i) {
      const double dth = (i * ds) / R;
      const double th = th0 - dth;
      TrackPoint p;
      p.s = join.s + i * ds;
      p.x = join.x + R * (std::sin(th0) - std::sin(th));
      p.y = join.y + R * (std::cos(th) - std::cos(th0));
      p.yaw = th;
      p.kappa = -1.0 / R;
      p.v = std::min(v_cruise, 0.16);
      pts.push_back(p);
    }
  }

  if (a_dec > 0.0 && pts.size() >= 2) {
    pts.back().v = std::min(pts.back().v, v_end);
    for (size_t i = pts.size() - 1; i > 0; --i) {
      const double d = std::max(0.0, pts[i].s - pts[i - 1].s);
      pts[i - 1].v = std::min(pts[i - 1].v, std::sqrt(pts[i].v * pts[i].v + 2.0 * a_dec * d));
    }
    for (size_t i = 1; i < pts.size(); ++i) {
      const double d = std::max(0.0, pts[i].s - pts[i - 1].s);
      pts[i].v = std::min(pts[i].v, std::sqrt(pts[i - 1].v * pts[i - 1].v + 2.0 * a_dec * d));
    }
  }
  return pts;
}

Metrics runEpisode(const std::string & path_kind, Tier tier)
{
  PlantConfig plant;
  if (tier == Tier::kA0Legacy) {
    plant.track_width_odom = 0.150;
    plant.uncompensated_deadband = true;
    plant.filtered_odom_lag = true;
  }

  const double v_cruise = (tier == Tier::kA0Legacy) ? 0.06 : 0.18;
  const double a_dec = (tier == Tier::kA0Legacy) ? 0.0 : 0.25;
  const double v_end = (tier == Tier::kA0Legacy) ? 0.06 : 0.05;
  auto traj = makePath(path_kind, v_cruise, a_dec, v_end);

  MpcParams mp;
  mp.Ts = 0.05;
  mp.N = 20;
  mp.v_min = 0.0;
  mp.v_max = 0.22;
  mp.omega_max = 1.0;
  mp.a_max = 0.55;
  mp.alpha_max = 2.0;
  mp.Q = Eigen::Vector4d(80.0, 14.0, 2.0, 1.0).asDiagonal();
  mp.Q_F = Eigen::Vector4d(160.0, 28.0, 4.0, 2.0).asDiagonal();
  mp.S = Eigen::Vector2d(0.3, 0.3).asDiagonal();
  mp.qp_timeout_s = 0.01;

  LinearMpcController mpc(mp, traj);

  DelayPredictorParams dp;
  dp.delay_s = plant.delay_s;
  dp.tau_v_s = plant.tau_v;
  dp.tau_omega_s = plant.tau_w;
  KinematicDelayPredictor delay_pred(dp);

  YawDobParams yp;
  yp.Ts = mp.Ts;
  yp.tau_omega_s = plant.tau_w;
  yp.cutoff_hz = 2.0;
  yp.max_disturbance_rad_s = 0.45;
  YawDisturbanceObserver dob(yp);

  TerminalDockingParams tp;
  tp.enter_dist_m = 0.10;
  tp.pos_tol_m = 0.0045;
  tp.yaw_tol_rad = 0.018;
  tp.v_min_crawl = 0.055;
  tp.omega_min_align = 0.18;
  tp.settle_cycles = 4;
  TerminalDockingController dock(tp);

  // True physical state
  double x_t = 0.0, y_t = 0.0, yaw_t = 0.0, v_t = 0.0, w_t = 0.0;
  // Odom / EKF measured state
  double x_m = 0.0, y_m = 0.0, yaw_m = 0.0, v_m = 0.0, w_m = 0.0;
  double v_filt = 0.0, w_filt = 0.0;

  const double sub_dt = 0.01;
  const int sub_steps = 5;
  const int delay_substeps = static_cast<int>(std::round(plant.delay_s / sub_dt));
  std::deque<std::pair<double, double>> cmd_pipe(delay_substeps + 1, {0.0, 0.0});

  double last_cmd_w = 0.0;
  std::vector<double> lat_errs;
  std::vector<double> qp_times;
  const double goal_x = traj.back().x;
  const double goal_y = traj.back().y;
  const double goal_yaw = traj.back().yaw;
  const double path_len = traj.back().s;

  const int max_cycles = 360;  // 18 s max
  bool legacy_stopping = false;
  int legacy_stop_ticks = 0;

  for (int cyc = 0; cyc < max_cycles; ++cyc) {
    const double t_now = cyc * mp.Ts;

    // Feedback state used by controller (A0/A1 use odom pose; A2/A3 use EKF = IMU yaw + delay comp)
    double px = x_m;
    double py = y_m;
    double pyaw = (tier >= Tier::kA2DelayDock) ? yaw_t : yaw_m;
    double pv = v_m;
    double pw = (tier >= Tier::kA2DelayDock) ? w_t : w_m;

    if (tier >= Tier::kA2DelayDock) {
      const auto pred = delay_pred.predict(t_now, px, py, pyaw, pv, pw);
      px = pred.x;
      py = pred.y;
      pyaw = pred.yaw;
      pv = pred.v;
      pw = pred.omega;
    }

    double v_cmd = 0.0;
    double w_cmd = 0.0;
    bool finished = false;

    if (tier >= Tier::kA2DelayDock) {
      const double dist_goal = std::hypot(goal_x - px, goal_y - py);
      const bool at_arc_end = mpc.acceptedArc() >= (path_len - tp.enter_dist_m);
      const bool near_end = mpc.acceptedArc() >= (path_len - 2.0 * tp.enter_dist_m);
      if (dock.isActive() || at_arc_end || (near_end && dist_goal <= tp.enter_dist_m)) {
        const auto dr = dock.update(px, py, pyaw, goal_x, goal_y, goal_yaw, true, at_arc_end);
        v_cmd = dr.v_cmd;
        w_cmd = dr.omega_cmd;
        if (dr.phase == TerminalDockingResult::Phase::kSettled) {
          finished = true;
        }
      } else {
        const auto mr = mpc.computeCycle(px, py, pyaw, pv, pw);
        qp_times.push_back(mr.qp_time_us);
        v_cmd = mr.v_cmd;
        w_cmd = mr.omega_cmd;
      }
    } else {
      const auto mr = mpc.computeCycle(px, py, pyaw, pv, pw);
      qp_times.push_back(mr.qp_time_us);
      v_cmd = mr.v_cmd;
      w_cmd = mr.omega_cmd;
      // Legacy V1 20mm hard stop (end_zone_m = 0.02)
      const double dist_goal = std::hypot(goal_x - px, goal_y - py);
      if (!legacy_stopping && (mpc.acceptedArc() >= path_len - 0.02 || dist_goal <= 0.02)) {
        legacy_stopping = true;
      }
      if (legacy_stopping) {
        v_cmd = 0.0;
        w_cmd = 0.0;
        if (std::fabs(v_t) < 0.01 && std::fabs(w_t) < 0.02) {
          ++legacy_stop_ticks;
          if (legacy_stop_ticks >= 3) {
            finished = true;
          }
        }
      }
    }

    const double w_nom_cmd = w_cmd;
    if (tier == Tier::kA3FullDob) {
      const bool dob_active = !dock.isSettled() && (std::fabs(v_cmd) > 1e-3 || std::fabs(w_cmd) > 1e-3);
      const double d_hat = dob.update(last_cmd_w, w_t, dob_active);
      if (dob_active) {
        w_cmd = std::clamp(w_cmd - d_hat, -mp.omega_max, mp.omega_max);
      }
    }

    delay_pred.recordCommand(t_now, v_cmd, w_nom_cmd);
    last_cmd_w = w_cmd;

    // Simulate plant at 100 Hz over Ts = 50 ms
    for (int s = 0; s < sub_steps; ++s) {
      cmd_pipe.push_back({v_cmd, w_cmd});
      const auto delayed = cmd_pipe.front();
      cmd_pipe.pop_front();

      double v_eff_target = delayed.first;
      if (plant.uncompensated_deadband && std::fabs(v_eff_target) > 1e-4 &&
          std::fabs(v_eff_target) < plant.deadband_stiction_v)
      {
        // Uncalibrated deadband chattering/attenuation at very low speed
        v_eff_target *= 0.65;
      }

      // Caster swivel disturbance + yaw-gain mismatch active while moving
      double dist_w = 0.0;
      if (std::fabs(v_t) > 0.015 || std::fabs(delayed.second) > 0.03) {
        const auto proj = closestPoint(traj, x_t, y_t);
        const double kap = traj[std::min<size_t>(proj.seg, traj.size() - 1)].kappa;
        const double sgn = (kap >= 0.0) ? -1.0 : 1.0;
        dist_w = sgn * plant.caster_stiction_rad_s -
                 (1.0 - plant.yaw_gain_mismatch) * delayed.second;
      }
      const double w_eff_target = delayed.second + dist_w;

      v_t += (sub_dt / plant.tau_v) * (v_eff_target - v_t);
      w_t += (sub_dt / plant.tau_w) * (w_eff_target - w_t);

      const double yaw_mid = yaw_t + 0.5 * w_t * sub_dt;
      x_t += v_t * std::cos(yaw_mid) * sub_dt;
      y_t += v_t * std::sin(yaw_mid) * sub_dt;
      yaw_t = wrapAngle(yaw_t + w_t * sub_dt);

      // Measurement update (odom uses track_width_odom scaling on angular rate)
      const double w_wheel_meas = w_t * (plant.track_width_true / plant.track_width_odom);
      if (plant.filtered_odom_lag) {
        v_filt = 0.35 * v_t + 0.65 * v_filt;
        w_filt = 0.35 * w_wheel_meas + 0.65 * w_filt;
        v_m = v_filt;
        w_m = w_filt;
      } else {
        v_m = v_t;
        w_m = w_wheel_meas;
      }
      const double ym_mid = yaw_m + 0.5 * w_m * sub_dt;
      x_m += v_m * std::cos(ym_mid) * sub_dt;
      y_m += v_m * std::sin(ym_mid) * sub_dt;
      yaw_m = wrapAngle(yaw_m + w_m * sub_dt);
    }

    const auto proj = closestPoint(traj, x_t, y_t);
    lat_errs.push_back(std::fabs(proj.e_y));
    if (finished) {
      break;
    }
  }

  double sum_sq = 0.0;
  double max_lat = 0.0;
  for (double e : lat_errs) {
    sum_sq += e * e;
    max_lat = std::max(max_lat, e);
  }
  Metrics m;
  m.lat_rms_mm = lat_errs.empty() ? 0.0 : 1000.0 * std::sqrt(sum_sq / lat_errs.size());
  m.max_lat_mm = 1000.0 * max_lat;
  m.endpoint_mm = 1000.0 * std::hypot(x_t - goal_x, y_t - goal_y);
  m.heading_deg = std::fabs(wrapAngle(yaw_t - goal_yaw)) * 180.0 / kPi;
  if (!qp_times.empty()) {
    std::sort(qp_times.begin(), qp_times.end());
    const size_t idx = std::min(qp_times.size() - 1, (qp_times.size() * 99) / 100);
    m.qp_p99_us = qp_times[idx];
  }
  return m;
}

const char * tierName(Tier t)
{
  switch (t) {
    case Tier::kA0Legacy: return "A0 (Legacy V1)";
    case Tier::kA1Calibrated: return "A1 (+Calib/FF)";
    case Tier::kA2DelayDock: return "A2 (+Delay+Dock)";
    case Tier::kA3FullDob: return "A3 (Full V2+DOB)";
  }
  return "";
}

}  // namespace

int main()
{
  const std::vector<std::string> paths = {"straight_1_2m", "arc_90deg_r045", "s_curve_1_4m"};
  const std::vector<Tier> tiers = {
    Tier::kA0Legacy, Tier::kA1Calibrated, Tier::kA2DelayDock, Tier::kA3FullDob};

  std::cout << "| Scenario | Tier | Lat RMS (mm) | Max Lat (mm) | Endpoint Err (mm) | Heading Err (deg) | QP p99 (us) |\n";
  std::cout << "|---|---|---:|---:|---:|---:|---:|\n";

  bool all_gates_pass = true;
  for (const auto & path : paths) {
    Metrics a0{}, a2{}, a3{};
    for (Tier t : tiers) {
      Metrics m = runEpisode(path, t);
      if (t == Tier::kA0Legacy) a0 = m;
      if (t == Tier::kA2DelayDock) a2 = m;
      if (t == Tier::kA3FullDob) a3 = m;
      std::cout << "| " << path << " | " << tierName(t) << " | "
                << std::fixed << std::setprecision(2)
                << m.lat_rms_mm << " | " << m.max_lat_mm << " | "
                << m.endpoint_mm << " | " << m.heading_deg << " | "
                << std::setprecision(1) << m.qp_p99_us << " |\n";
    }
    if (a3.endpoint_mm >= 6.0 || a3.heading_deg >= 1.5 || a3.lat_rms_mm >= 10.0 ||
        a3.qp_p99_us >= 1000.0 || a3.endpoint_mm >= a0.endpoint_mm ||
        a3.endpoint_mm >= a2.endpoint_mm)
    {
      all_gates_pass = false;
    }
  }

  if (!all_gates_pass) {
    std::cerr << "FAIL: A3 V2 gates not met.\n";
    return 1;
  }
  std::cout << "\nv2_ablation_sim: ALL V2 GATES PASSED.\n";
  return 0;
}
