// Condensed QP problem builder + solver interface (U3 + V2.1 corridor soft constraints).
//
// Mirrors the verified Python builder in mpc_core/mpc.py when corridor bounds
// are empty (2N variables, 8N rows), and extends cleanly to 3N variables
// ([u_0..u_{N-1}, eps_0..eps_{N-1}]) with L1+L2 exact-penalty lateral corridor
// soft constraints when corridor bounds are supplied.
#ifndef LINEAR_MPC_CONTROLLER__MPC__QP_PROBLEM_HPP_
#define LINEAR_MPC_CONTROLLER__MPC__QP_PROBLEM_HPP_

#include <cstddef>
#include <cstdint>
#include <Eigen/Dense>
#include <memory>
#include <vector>

#include "linear_mpc_controller/model/differential_drive_model.hpp"

namespace linear_mpc_controller
{

/// Lateral Frenet corridor bounds at predicted step k+1 (left-positive, metres).
struct CorridorStepBound
{
  double ey_min = -1e20;   // right safe boundary (m)
  double ey_max =  1e20;   // left safe boundary  (m)
  double ey_ref =  0.0;    // shifted safe lateral reference centerline (m)
};

struct MpcParams
{
  double Ts = 0.05;
  int N = 25;
  Eigen::Matrix4d Q = Eigen::Vector4d(60.0, 10.0, 2.0, 1.0).asDiagonal();
  Eigen::Matrix4d Q_F = Eigen::Vector4d(120.0, 20.0, 4.0, 2.0).asDiagonal();
  Eigen::Matrix2d S = Eigen::Vector2d(0.5, 0.5).asDiagonal();
  double v_min = 0.0, v_max = 1.5;
  double omega_max = 2.0;
  double a_max = 1.0, alpha_max = 2.0;
  double lookahead_m = 0.0;
  // ---- A5.1 acceptance gate (declared; numeric copies of Python) ------
  double projection_margin_m = 0.02;
  double allowance_cap_m = 0.30;
  double odom_step_noise_m = 0.015;
  double back_m = 0.08;
  int max_reject_run = 5;
  double v_probation = 0.15;
  // ---- A4.2 reacquire protocol (numeric copies of types.py) ------------
  int probation_steps = 20;           // observation window after commit
  int reacquire_stable_steps = 3;     // consecutive same-seg beats to commit
  int reacquire_timeout_steps = 40;   // seeking timeout -> PROJECTION_LOST
  // ---- A2 windowed projection defaults --------------------------------
  double fwd_m = 0.30;
  double reacquire_m = 1.00;
  double wide_m = 5.00;
  double heading_gate_rad = 1.5708;
  double tie_eps_m = 0.05;
  int qp_max_iter = 1500;
  double qp_abs_tol = 1e-6, qp_rel_tol = 1e-5;
  // Offline core tests leave the deadline disabled; the ROS node loads the
  // explicit 10 ms runtime budget from its parameter YAML.
  double qp_timeout_s = 0.0;
  // ---- V2.1 decoupled outer control period & L1+L2 corridor slack -----
  double cmd_dt = 0.0;                // >0 decouples outer control dt from Ts
  double corridor_slack_l1 = 120.0;   // exact-penalty L1 weight w1 * eps_k
  double corridor_slack_l2 = 400.0;  // quadratic L2 weight 0.5 * w2 * eps_k^2
};

struct QpSolution
{
  enum class Status { kSolved, kApproximate, kTimeout, kFailed };
  Status status = Status::kFailed;
  Eigen::VectorXd u;         // stacked decision sequence (2N, or 3N with corridor slacks)
  int iterations = 0;
  double pri_res = 0.0, dua_res = 0.0;
  double objective = 0.0;
  double solve_time_us = 0.0;
};

/// Abstract QP solver (same contract as the Python AdmmQp / C++ OSQP wrapper).
class QpSolver
{
public:
  using SparsityMask = Eigen::Matrix<uint8_t, Eigen::Dynamic, Eigen::Dynamic>;

  virtual ~QpSolver() = default;
  /// Solve min 0.5 z'Hz + q'z  s.t.  l <= Cz <= u (dense).
  virtual QpSolution solve(const Eigen::MatrixXd & H, const Eigen::VectorXd & q,
    const Eigen::MatrixXd & C, const Eigen::VectorXd & l, const Eigen::VectorXd & u,
    const Eigen::VectorXd & warm_start) = 0;

  /// Fixed-sparsity hot-updatable solve: retains structural zeros where mask != 0
  /// so persistent OSQP workspaces can call osqp_update_P_A without re-setup.
  virtual QpSolution solveWithMask(const Eigen::MatrixXd & H, const Eigen::VectorXd & q,
    const Eigen::MatrixXd & C, const Eigen::VectorXd & l, const Eigen::VectorXd & u,
    const Eigen::VectorXd & warm_start,
    const SparsityMask & h_mask, const SparsityMask & c_mask)
  {
    (void)h_mask;
    (void)c_mask;
    return solve(H, q, C, l, u, warm_start);
  }

  virtual std::size_t setupCount() const { return 0; }
  virtual std::size_t hotUpdateCount() const { return 0; }
};

/// Returns a solver.  Without OSQP: an UnavailableSolver (all solves FAILED).
/// With LINEAR_MPC_HAVE_OSQP: the OSQP-backed persistent solver.
std::unique_ptr<QpSolver> makeDefaultSolver(
  int max_iter, double abs_tol, double rel_tol, double timeout_s = 0.0);

/// Condensed QP for one cycle.
/// Without corridor: decision z = [a_0, alpha_0, ..., a_{N-1}, alpha_{N-1}] (2N).
/// With corridor:    decision z = [a_0, alpha_0, ..., eps_0, ..., eps_{N-1}] (3N).
class CondensedMpcProblem
{
public:
  CondensedMpcProblem(const MpcParams & p, const std::vector<TrackPoint> & traj, double base_arc);

  /// Legacy 2N build (100% parity with Python reference & golden tests).
  int build(const Eigen::Vector4d & x0, Eigen::MatrixXd & H, Eigen::VectorXd & q,
    Eigen::MatrixXd & C, Eigen::VectorXd & l, Eigen::VectorXd & u) const;

  /// Corridor-aware build: if corridor.size() == N, builds 3N soft-constrained QP
  /// and optional structural sparsity masks for persistent OSQP hot updates.
  int build(const Eigen::Vector4d & x0, Eigen::MatrixXd & H, Eigen::VectorXd & q,
    Eigen::MatrixXd & C, Eigen::VectorXd & l, Eigen::VectorXd & u,
    const std::vector<CorridorStepBound> & corridor,
    QpSolver::SparsityMask * h_mask,
    QpSolver::SparsityMask * c_mask) const;

  /// Reference state for step k (0-indexed over predicted states 1..N).
  Eigen::Vector4d referenceState(int k, double ey_ref = 0.0) const;

  int variableCount() const { return 2 * params_.N; }
  const std::vector<Eigen::Matrix4d> & A_d() const { return A_d_; }
  const std::vector<Eigen::Matrix<double, 4, 2>> & B_d() const { return B_d_; }
  const std::vector<TrackPoint> & anchors() const { return anchors_; }

private:
  MpcParams params_;
  std::vector<Eigen::Matrix4d> A_d_;
  std::vector<Eigen::Matrix<double, 4, 2>> B_d_;
  std::vector<TrackPoint> anchors_;
};

}  // namespace linear_mpc_controller

#endif  // LINEAR_MPC_CONTROLLER__MPC__QP_PROBLEM_HPP_
