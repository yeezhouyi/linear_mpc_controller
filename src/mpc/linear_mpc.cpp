#include "linear_mpc_controller/mpc/linear_mpc.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <utility>

namespace linear_mpc_controller
{

LinearMpcController::LinearMpcController(const MpcParams & params, std::vector<TrackPoint> traj)
: params_(params),
  traj_(std::move(traj)),
  fallback_(FallbackParams{
    (params_.cmd_dt > 0.0) ? params_.cmd_dt : params_.Ts,
    params_.v_min, params_.v_max, params_.omega_max,
    0.8, 10})
{
  solver_ = makeDefaultSolver(
    params_.qp_max_iter, params_.qp_abs_tol, params_.qp_rel_tol, params_.qp_timeout_s);
  if (params_.cmd_dt > 0.0) {
    gate_.v_max = params_.v_max;
    gate_.Ts = params_.cmd_dt;
  }
  reacq_.p.max_reject_run = params_.max_reject_run;
  reacq_.p.v_probation = params_.v_probation;
  reacq_.p.probation_steps = params_.probation_steps;
  reacq_.p.reacquire_stable_steps = params_.reacquire_stable_steps;
  reacq_.p.reacquire_timeout_steps = params_.reacquire_timeout_steps;
}

void LinearMpcController::setReference(std::vector<TrackPoint> traj)
{
  traj_ = std::move(traj);
  fallback_.reset();
  have_warm_ = false;
  gate_.reset(0.0);
  gate_initialized_ = false;
  reject_run_ = 0;
  reacq_.resetAll();
}

MpcCycleResult LinearMpcController::computeCycle(
  double px, double py, double yaw, double v, double omega)
{
  ++cycle_;
  MpcCycleResult res;
  if (traj_.size() < 2) {
    res.health = HealthState::NO_REFERENCE;
    res.reason = "no reference set";
    res.fallback_used = true;
    return res;
  }

  if (reacq_.inSeeking()) {
    const WindowedProjection cand = closestPointWindowed(
      traj_, px, py, yaw, -1.0, {}, 0,
      params_.back_m, params_.fwd_m, params_.reacquire_m, params_.wide_m,
      params_.heading_gate_rad, params_.tie_eps_m);
    const ReacquireCycle rc = reacq_.seek(cand.seg, cand.arc, cand.stage);
    res.reacquire_seeking = true;
    res.reacquire_count = rc.reacquire_count;
    res.in_probation = rc.in_probation;
    res.projection_stage = cand.stage;
    res.accepted_arc = gate_.accepted_arc;
    if (rc.lost) {
      res.health = HealthState::EMERGENCY_STOP;
      res.reason = "PROJECTION_LOST";
      res.fallback_used = true;
      return res;
    }
    if (rc.committed) {
      gate_.reset(rc.committed_arc);
      gate_initialized_ = true;
      reject_run_ = 0;
      have_warm_ = false;
      res.accepted_arc = gate_.accepted_arc;
    }
    res.health = HealthState::OK;
    res.reason = "REACQUIRE_SEEKING";
    return res;
  }

  const double s_prev = gate_initialized_ ? gate_.accepted_arc : -1.0;
  const WindowedProjection raw = closestPointWindowed(
    traj_, px, py, yaw, s_prev, {}, 0,
    params_.back_m, params_.fwd_m, params_.reacquire_m, params_.wide_m,
    params_.heading_gate_rad, params_.tie_eps_m);
  res.projection_stage = raw.stage;
  if (raw.stage == 3) {
    res.health = HealthState::EMERGENCY_STOP;
    res.reason = "PROJECTION_AMBIGUOUS";
    res.fallback_used = true;
    res.accepted_arc = gate_.accepted_arc;
    return res;
  }
  if (!gate_initialized_) {
    gate_.reset(raw.arc);
    gate_initialized_ = true;
    reject_run_ = 0;
  } else {
    const TrackPoint tan_pt = sampleByArc(traj_, gate_.accepted_arc);
    const GateDecision dec = gate_.step(px, py, raw.arc, tan_pt.yaw);
    if (!dec.accepted) {
      ++reject_run_;
    } else {
      reject_run_ = 0;
    }
    if (reject_run_ > params_.max_reject_run) {
      reacq_.enterSeeking();
    }
  }

  const bool probation = reacq_.tickProbation();
  res.in_probation = probation;
  res.reacquire_count = reacq_.reacquire_events;

  TrackPoint anchor;
  Eigen::Vector4d x0;
  frenetErrorAtArc(px, py, yaw, v, omega, anchor, x0);
  res.e_used = x0;
  res.accepted_arc = gate_.accepted_arc;
  res.reject_run = reject_run_;

  CondensedMpcProblem prob(params_, traj_, anchor.s);
  const auto & anchors = prob.anchors();
  if (static_cast<int>(anchors.size()) == params_.N + 1) {
    res.anchors_used.assign(anchors.begin() + 1, anchors.end());
  }

  std::vector<CorridorStepBound> corridor;
  if (corridor_provider_) {
    corridor = corridor_provider_(anchors, x0(kEy));
    if (static_cast<int>(corridor.size()) == params_.N) {
      res.corridor_used = corridor;
    } else {
      corridor.clear();
    }
  }

  Eigen::MatrixXd H, C;
  Eigen::VectorXd q, l, u;
  const int nv = prob.build(x0, H, q, C, l, u, corridor, &h_mask_, &c_mask_);

  const Eigen::VectorXd warm_arg =
    (have_warm_ && warm_.size() == nv) ? warm_ : Eigen::VectorXd();
  QpSolution sol = solver_->solveWithMask(H, q, C, l, u, warm_arg, h_mask_, c_mask_);
  res.qp_status = sol.status;
  res.qp_iterations = sol.iterations;
  res.qp_time_us = sol.solve_time_us;

  if (sol.status == QpSolution::Status::kSolved ||
      sol.status == QpSolution::Status::kApproximate)
  {
    const int N = params_.N;
    const int nu = 2 * N;
    warm_ = Eigen::VectorXd::Zero(nv);
    if (nu > 2) {
      warm_.head(nu - 2) = sol.u.head(nu).tail(nu - 2);
    }
    if (nv > nu) {
      const int M = nv - nu;
      warm_.segment(nu, M) = sol.u.segment(nu, M);
      double max_sl = 0.0;
      for (int m = 0; m < M; ++m) {
        max_sl = std::max(max_sl, sol.u(nu + m));
      }
      res.max_corridor_slack = max_sl;
    }
    have_warm_ = true;

    res.predicted_ey.resize(N, 0.0);
    Eigen::Vector4d x_pred = x0;
    for (int k = 0; k < N; ++k) {
      x_pred = prob.A_d()[k] * x_pred + prob.B_d()[k] * sol.u.segment<2>(2 * k);
      res.predicted_ey[k] = x_pred(kEy);
    }

    const double a0 = sol.u(0);
    const double alpha0 = sol.u(1);
    res.a0 = a0;
    res.alpha0 = alpha0;
    const double dt_cmd = (params_.cmd_dt > 0.0) ? params_.cmd_dt : params_.Ts;
    double v_cmd = x0(kV) + dt_cmd * a0;
    const double w_cmd = x0(kOmega) + dt_cmd * alpha0;
    if (reject_run_ > 0) {
      v_cmd = std::min(v_cmd, params_.v_probation);
    }
    res.constraint_violation = maxConstraintViolation(x0, prob, sol.u, corridor);

    int stage = 0;
    HealthState h = HealthState::OK;
    fallback_.apply(v_cmd, w_cmd, HealthState::OK, res.v_cmd, res.omega_cmd, h, stage);
    res.health = h;
    res.fallback_used = stage >= 2;
    if (h != HealthState::OK) res.reason = "clamped/degraded by fallback";
    return res;
  }

  if (sol.status == QpSolution::Status::kTimeout) {
    int stage = 0;
    HealthState h = HealthState::QP_TIMEOUT;
    fallback_.apply(0.0, 0.0, h, res.v_cmd, res.omega_cmd, h, stage);
    res.health = h;
    res.reason = "qp timeout";
    res.fallback_used = true;
    have_warm_ = false;
    return res;
  }

  int stage = 0;
  HealthState h = HealthState::QP_INFEASIBLE;
  fallback_.apply(0.0, 0.0, HealthState::QP_INFEASIBLE, res.v_cmd, res.omega_cmd, h, stage);
  res.health = h;
  res.reason = "qp failed";
  res.fallback_used = true;
  have_warm_ = false;
  return res;
}

double LinearMpcController::maxConstraintViolation(
  const Eigen::Vector4d & x0, const CondensedMpcProblem & prob,
  const Eigen::VectorXd & U, const std::vector<CorridorStepBound> & corridor) const
{
  const int N = params_.N;
  const int nu = 2 * N;
  const bool use_corridor = (static_cast<int>(corridor.size()) == N && U.size() > nu);
  double viol = 0.0;
  Eigen::Vector4d x = x0;
  for (int k = 0; k < N; ++k) {
    x = prob.A_d()[k] * x + prob.B_d()[k] * U.segment<2>(2 * k);
    viol = std::max({viol, params_.v_min - x(kV), x(kV) - params_.v_max,
      std::fabs(x(kOmega)) - params_.omega_max});
    viol = std::max({viol,
      std::fabs(U(2 * k)) - params_.a_max,
      std::fabs(U(2 * k + 1)) - params_.alpha_max});
    if (use_corridor && ((k % 3) == 0 || k == N - 1)) {
      const int m_idx = ((k % 3) == 0) ? (k / 3) : (static_cast<int>(U.size()) - nu - 1);
      const double eps_k = U(nu + m_idx);
      viol = std::max(viol, -eps_k);
      if (corridor[k].ey_min > -1e19) {
        viol = std::max(viol, corridor[k].ey_min - (x(kEy) + eps_k));
      }
      if (corridor[k].ey_max < 1e19) {
        viol = std::max(viol, (x(kEy) - eps_k) - corridor[k].ey_max);
      }
    }
  }
  return std::max(viol, 0.0);
}

void LinearMpcController::frenetErrorAtArc(
  double px, double py, double yaw, double v, double omega,
  TrackPoint & anchor, Eigen::Vector4d & err) const
{
  double arc = gate_.accepted_arc;
  if (params_.lookahead_m > 0.0) {
    arc = std::min(arc + params_.lookahead_m, traj_.back().s);
  }
  arc = std::min(std::max(arc, 0.0), traj_.back().s);
  anchor = sampleByArc(traj_, arc);
  const double e_y = (px - anchor.x) * (-std::sin(anchor.yaw)) +
                     (py - anchor.y) * std::cos(anchor.yaw);
  double dpsi = std::fmod(yaw - anchor.yaw + kPi, 2.0 * kPi);
  if (dpsi < 0.0) {
    dpsi += 2.0 * kPi;
  }
  dpsi -= kPi;
  err << e_y, dpsi, v, omega;
}

}  // namespace linear_mpc_controller
