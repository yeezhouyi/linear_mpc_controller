// Receding-horizon linear MPC controller (U3 + V2.1 corridor soft constraints).
#ifndef LINEAR_MPC_CONTROLLER__MPC__LINEAR_MPC_HPP_
#define LINEAR_MPC_CONTROLLER__MPC__LINEAR_MPC_HPP_

#include <cstddef>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "linear_mpc_controller/model/differential_drive_model.hpp"
#include "linear_mpc_controller/model/projection_gate.hpp"
#include "linear_mpc_controller/model/projection_search.hpp"
#include "linear_mpc_controller/model/reacquire.hpp"
#include "linear_mpc_controller/mpc/fallback_policy.hpp"
#include "linear_mpc_controller/mpc/qp_problem.hpp"

namespace linear_mpc_controller
{

struct MpcCycleResult
{
  double v_cmd = 0.0;
  double omega_cmd = 0.0;
  HealthState health = HealthState::OK;
  std::string reason;
  QpSolution::Status qp_status = QpSolution::Status::kFailed;
  int qp_iterations = 0;
  double qp_time_us = 0.0;
  double a0 = 0.0;
  double alpha0 = 0.0;
  double constraint_violation = 0.0;
  bool fallback_used = false;
  Eigen::Vector4d e_used = Eigen::Vector4d::Zero();
  double accepted_arc = 0.0;
  int projection_stage = 2;
  int reject_run = 0;
  bool in_probation = false;
  int reacquire_count = 0;
  bool reacquire_seeking = false;
  double max_corridor_slack = 0.0;
  std::vector<TrackPoint> anchors_used;
  std::vector<CorridorStepBound> corridor_used;
  std::vector<double> predicted_ey;
};

class LinearMpcController
{
public:
  using CorridorProvider = std::function<std::vector<CorridorStepBound>(
    const std::vector<TrackPoint> & anchors, double current_ey)>;

  LinearMpcController(const MpcParams & params, std::vector<TrackPoint> traj);

  void setReference(std::vector<TrackPoint> traj);
  void setCorridorProvider(CorridorProvider provider) { corridor_provider_ = std::move(provider); }

  MpcCycleResult computeCycle(double px, double py, double yaw, double v, double omega);

  double acceptedArc() const { return gate_.accepted_arc; }
  int rejectRun() const { return reject_run_; }
  bool inSeeking() const { return reacq_.inSeeking(); }
  bool inProbation() const { return reacq_.inProbation(); }
  int reacquireCount() const { return reacq_.reacquire_events; }
  const ReacquireState & reacquire() const { return reacq_; }
  std::size_t solverSetupCount() const { return solver_ ? solver_->setupCount() : 0; }
  std::size_t solverHotUpdateCount() const { return solver_ ? solver_->hotUpdateCount() : 0; }

private:
  double maxConstraintViolation(const Eigen::Vector4d & x0,
    const CondensedMpcProblem & prob, const Eigen::VectorXd & U,
    const std::vector<CorridorStepBound> & corridor) const;
  void frenetErrorAtArc(double px, double py, double yaw, double v, double omega,
    TrackPoint & anchor, Eigen::Vector4d & err) const;

  MpcParams params_;
  std::vector<TrackPoint> traj_;
  FallbackPolicy fallback_;
  std::unique_ptr<QpSolver> solver_;
  CorridorProvider corridor_provider_;
  QpSolver::SparsityMask h_mask_;
  QpSolver::SparsityMask c_mask_;
  Eigen::VectorXd warm_;
  bool have_warm_ = false;
  long long cycle_ = 0;
  ProjectionGateState gate_;
  bool gate_initialized_ = false;
  int reject_run_ = 0;
  ReacquireState reacq_;
};

}  // namespace linear_mpc_controller

#endif  // LINEAR_MPC_CONTROLLER__MPC__LINEAR_MPC_HPP_
