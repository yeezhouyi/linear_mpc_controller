#include "linear_mpc_controller/mpc/qp_problem.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace linear_mpc_controller
{

namespace
{
constexpr double kInf = std::numeric_limits<double>::infinity();

TrackPoint sampleByArcRef(const std::vector<TrackPoint> & traj, double s)
{
  return sampleByArc(traj, s);
}

void buildLtvWindow(const std::vector<TrackPoint> & traj, double base_arc,
  const MpcParams & p, std::vector<Eigen::Matrix4d> & A_d,
  std::vector<Eigen::Matrix<double, 4, 2>> & B_d, std::vector<TrackPoint> & anchors)
{
  A_d.resize(p.N);
  B_d.resize(p.N);
  anchors.resize(p.N + 1);
  std::vector<double> arcs(p.N + 1, traj.back().s);
  double s = base_arc;
  for (int j = 0; j <= p.N; ++j) {
    if (s >= traj.back().s) break;
    arcs[j] = s;
    const TrackPoint pt = sampleByArcRef(traj, s);
    s += p.Ts * std::max(pt.v, 0.0);
  }
  for (int j = p.N; j >= 0; --j) {
    if (arcs[j] >= traj.back().s || arcs[j] < 0.0) arcs[j] = traj.back().s;
  }
  for (int j = 0; j <= p.N; ++j) anchors[j] = sampleByArcRef(traj, arcs[j]);
  for (int j = 0; j < p.N; ++j) {
    Eigen::Matrix4d A_c;
    Eigen::Matrix<double, 4, 2> B_c;
    const TrackPoint & pt = anchors[j];
    linearContinuousMatrices(std::max(pt.v, 1e-9), pt.kappa, A_c, B_c);
    discretizeZoh(A_c, B_c, p.Ts, A_d[j], B_d[j]);
  }
}

/// Deterministic collocation indices (stride 3, always including k=0 and k=N-1)
/// so condensed G_ey rows are well-conditioned while pooling 100% of anchors.
std::vector<int> buildCollocationKnots(int N)
{
  std::vector<int> knots;
  for (int k = 0; k < N; k += 3) {
    knots.push_back(k);
  }
  if (knots.empty() || knots.back() != N - 1) {
    knots.push_back(N - 1);
  }
  return knots;
}
}  // namespace

CondensedMpcProblem::CondensedMpcProblem(const MpcParams & p,
  const std::vector<TrackPoint> & traj, double base_arc)
: params_(p)
{
  buildLtvWindow(traj, base_arc, p, A_d_, B_d_, anchors_);
}

Eigen::Vector4d CondensedMpcProblem::referenceState(int k, double ey_ref) const
{
  Eigen::Vector4d ref = Eigen::Vector4d::Zero();
  const TrackPoint & a = anchors_[k + 1];
  ref(kEy) = ey_ref;
  ref(kV) = a.v;
  ref(kOmega) = a.kappa * a.v;
  return ref;
}

int CondensedMpcProblem::build(const Eigen::Vector4d & x0, Eigen::MatrixXd & H,
  Eigen::VectorXd & q, Eigen::MatrixXd & C, Eigen::VectorXd & l, Eigen::VectorXd & u) const
{
  return build(x0, H, q, C, l, u, {}, nullptr, nullptr);
}

int CondensedMpcProblem::build(const Eigen::Vector4d & x0, Eigen::MatrixXd & H,
  Eigen::VectorXd & q, Eigen::MatrixXd & C, Eigen::VectorXd & l, Eigen::VectorXd & u,
  const std::vector<CorridorStepBound> & corridor,
  QpSolver::SparsityMask * h_mask,
  QpSolver::SparsityMask * c_mask) const
{
  const int N = params_.N;
  const int nu = 2 * N;
  const int nx4 = 4 * N;
  const bool use_corridor = (static_cast<int>(corridor.size()) == N);

  Eigen::MatrixXd F = Eigen::MatrixXd::Zero(nx4, 4);
  Eigen::MatrixXd G = Eigen::MatrixXd::Zero(nx4, nu);
  F.block<4, 4>(0, 0) = A_d_[0];
  G.block<4, 2>(0, 0) = B_d_[0];
  for (int k = 1; k < N; ++k) {
    F.block<4, 4>(4 * k, 0) = A_d_[k] * F.block<4, 4>(4 * (k - 1), 0);
    G.block(4 * k, 0, 4, 2 * k) = A_d_[k] * G.block(4 * (k - 1), 0, 4, 2 * k);
    G.block<4, 2>(4 * k, 2 * k) = B_d_[k];
  }

  Eigen::MatrixXd Qbar = Eigen::MatrixXd::Zero(nx4, nx4);
  for (int k = 0; k < N; ++k) {
    Qbar.block<4, 4>(4 * k, 4 * k) = (k == N - 1) ? params_.Q_F : params_.Q;
  }
  Eigen::MatrixXd Sbar = Eigen::MatrixXd::Zero(nu, nu);
  for (int k = 0; k < N; ++k) Sbar.block<2, 2>(2 * k, 2 * k) = params_.S;

  Eigen::VectorXd Xref = Eigen::VectorXd::Zero(nx4);
  for (int k = 0; k < N; ++k) {
    const double ey_ref = use_corridor ? corridor[k].ey_ref : 0.0;
    Eigen::Vector4d rk = referenceState(k, ey_ref);
    if (use_corridor) {
      const double prev_ey = (k == 0) ? corridor[0].ey_ref : corridor[k - 1].ey_ref;
      const double next_ey = (k + 1 < N) ? corridor[k + 1].ey_ref : corridor[k].ey_ref;
      const double s_lo = (k == 0) ? anchors_[1].s : anchors_[k].s;
      const double s_hi = (k + 1 < N) ? anchors_[k + 2].s : anchors_[k + 1].s;
      const double ds = s_hi - s_lo;
      if (ds > 1e-3) {
        rk(kEpsi) = std::clamp(std::atan2(next_ey - prev_ey, ds), -0.55, 0.55);
      }
    }
    Xref.segment<4>(4 * k) = rk;
  }

  const Eigen::VectorXd x_free = F * x0 - Xref;
  const Eigen::MatrixXd Hu = (G.transpose() * Qbar * G + Sbar).eval();
  const Eigen::VectorXd qu = G.transpose() * Qbar * x_free;

  if (!use_corridor) {
    H = Hu;
    q = qu;

    const int n_rows = 8 * N;
    C = Eigen::MatrixXd::Zero(n_rows, nu);
    l = Eigen::VectorXd::Constant(n_rows, -kInf);
    u = Eigen::VectorXd::Constant(n_rows, kInf);
    if (h_mask) {
      h_mask->setZero(nu, nu);
      for (int j = 0; j < nu; ++j) {
        for (int i = 0; i <= j; ++i) (*h_mask)(i, j) = 1;
      }
    }
    if (c_mask) c_mask->setZero(n_rows, nu);

    int row = 0;
    auto add_row = [&](const Eigen::RowVectorXd & c, double lo, double hi, int active_cols) {
      C.row(row) = c;
      l(row) = lo;
      u(row) = hi;
      if (c_mask && active_cols > 0) {
        for (int j = 0; j < active_cols; ++j) (*c_mask)(row, j) = 1;
      }
      ++row;
    };
    for (int k = 0; k < N; ++k) {
      const Eigen::RowVectorXd Gv = G.row(4 * k + kV);
      const Eigen::RowVectorXd Gw = G.row(4 * k + kOmega);
      const double Fv = F.row(4 * k + kV).dot(x0);
      const double Fw = F.row(4 * k + kOmega).dot(x0);
      const int cols = 2 * (k + 1);
      add_row(Gv, -kInf, params_.v_max - Fv, cols);
      add_row(-Gv, -kInf, -params_.v_min + Fv, cols);
      add_row(Gw, -kInf, params_.omega_max - Fw, cols);
      add_row(-Gw, -kInf, params_.omega_max + Fw, cols);
    }
    for (int k = 0; k < N; ++k) {
      Eigen::RowVectorXd ea = Eigen::RowVectorXd::Zero(nu);
      ea(2 * k) = 1.0;
      Eigen::RowVectorXd eal = Eigen::RowVectorXd::Zero(nu);
      eal(2 * k + 1) = 1.0;
      C.row(row) = ea;  l(row) = -kInf; u(row) = params_.a_max;
      if (c_mask) (*c_mask)(row, 2 * k) = 1;
      ++row;
      C.row(row) = -ea; l(row) = -kInf; u(row) = params_.a_max;
      if (c_mask) (*c_mask)(row, 2 * k) = 1;
      ++row;
      C.row(row) = eal; l(row) = -kInf; u(row) = params_.alpha_max;
      if (c_mask) (*c_mask)(row, 2 * k + 1) = 1;
      ++row;
      C.row(row) = -eal; l(row) = -kInf; u(row) = params_.alpha_max;
      if (c_mask) (*c_mask)(row, 2 * k + 1) = 1;
      ++row;
    }
    return nu;
  }

  // ---- V2.1 Envelope-pooled collocated corridor soft-QP -----------------
  const std::vector<int> knots = buildCollocationKnots(N);
  const int M = static_cast<int>(knots.size());
  const int nv = nu + M;
  const double w1 = std::max(0.0, params_.corridor_slack_l1);
  const double w2 = std::max(1e-3, params_.corridor_slack_l2);

  H = Eigen::MatrixXd::Zero(nv, nv);
  H.topLeftCorner(nu, nu) = Hu;
  for (int m = 0; m < M; ++m) {
    H(nu + m, nu + m) = w2;
  }
  q = Eigen::VectorXd::Zero(nv);
  q.head(nu) = qu;
  q.tail(M).setConstant(w1);

  if (h_mask) {
    h_mask->setZero(nv, nv);
    for (int j = 0; j < nu; ++j) {
      for (int i = 0; i <= j; ++i) (*h_mask)(i, j) = 1;
    }
    for (int m = 0; m < M; ++m) {
      (*h_mask)(nu + m, nu + m) = 1;
    }
  }

  const int n_rows = 4 * N + 3 * M;
  C = Eigen::MatrixXd::Zero(n_rows, nv);
  l = Eigen::VectorXd::Constant(n_rows, -kInf);
  u = Eigen::VectorXd::Constant(n_rows, kInf);
  if (c_mask) c_mask->setZero(n_rows, nv);

  for (int k = 0; k < N; ++k) {
    const int cols = 2 * (k + 1);
    const double Fv = F.row(4 * k + kV).dot(x0);
    const double Fw = F.row(4 * k + kOmega).dot(x0);

    const int rv = k;
    C.block(rv, 0, 1, cols) = G.block(4 * k + kV, 0, 1, cols);
    l(rv) = params_.v_min - Fv;
    u(rv) = params_.v_max - Fv;

    const int rw = N + k;
    C.block(rw, 0, 1, cols) = G.block(4 * k + kOmega, 0, 1, cols);
    l(rw) = -params_.omega_max - Fw;
    u(rw) =  params_.omega_max - Fw;

    const int ra = 2 * N + 2 * k;
    C(ra, 2 * k) = 1.0;
    l(ra) = -params_.a_max;
    u(ra) =  params_.a_max;

    const int ral = 2 * N + 2 * k + 1;
    C(ral, 2 * k + 1) = 1.0;
    l(ral) = -params_.alpha_max;
    u(ral) =  params_.alpha_max;

    if (c_mask) {
      for (int j = 0; j < cols; ++j) {
        (*c_mask)(rv, j) = 1;
        (*c_mask)(rw, j) = 1;
      }
      (*c_mask)(ra, 2 * k) = 1;
      (*c_mask)(ral, 2 * k + 1) = 1;
    }
  }

  for (int m = 0; m < M; ++m) {
    const int k = knots[static_cast<std::size_t>(m)];
    const int k_lo = (m == 0) ? 0 : (knots[static_cast<std::size_t>(m - 1)] + 1);
    double env_min = -1e20;
    double env_max =  1e20;
    for (int j = k_lo; j <= k; ++j) {
      env_min = std::max(env_min, corridor[static_cast<std::size_t>(j)].ey_min);
      env_max = std::min(env_max, corridor[static_cast<std::size_t>(j)].ey_max);
    }
    if (env_min > env_max) {
      const double mid = 0.5 * (env_min + env_max);
      env_min = env_max = mid;
    }

    const int cols = 2 * (k + 1);
    const double Fey = F.row(4 * k + kEy).dot(x0);

    const int rlo = 4 * N + m;
    C.block(rlo, 0, 1, cols) = G.block(4 * k + kEy, 0, 1, cols);
    C(rlo, nu + m) = 1.0;
    l(rlo) = (env_min > -1e19) ? (env_min - Fey) : -kInf;
    u(rlo) = kInf;

    const int rhi = 4 * N + M + m;
    C.block(rhi, 0, 1, cols) = G.block(4 * k + kEy, 0, 1, cols);
    C(rhi, nu + m) = -1.0;
    l(rhi) = -kInf;
    u(rhi) = (env_max < 1e19) ? (env_max - Fey) : kInf;

    const int reps = 4 * N + 2 * M + m;
    C(reps, nu + m) = 1.0;
    l(reps) = 0.0;
    u(reps) = kInf;

    if (c_mask) {
      for (int j = 0; j < cols; ++j) {
        (*c_mask)(rlo, j) = 1;
        (*c_mask)(rhi, j) = 1;
      }
      (*c_mask)(rlo, nu + m) = 1;
      (*c_mask)(rhi, nu + m) = 1;
      (*c_mask)(reps, nu + m) = 1;
    }
  }

  return nv;
}

namespace
{
class UnavailableSolver : public QpSolver
{
public:
  QpSolution solve(const Eigen::MatrixXd &, const Eigen::VectorXd &, const Eigen::MatrixXd &,
    const Eigen::VectorXd &, const Eigen::VectorXd &, const Eigen::VectorXd &) override
  {
    QpSolution sol;
    sol.status = QpSolution::Status::kFailed;
    return sol;
  }
};
}  // namespace

std::unique_ptr<QpSolver> makeDefaultSolver(
  int max_iter, double abs_tol, double rel_tol, double timeout_s)
{
#ifndef LINEAR_MPC_HAVE_OSQP
  (void)max_iter;
  (void)abs_tol;
  (void)rel_tol;
  (void)timeout_s;
  return std::make_unique<UnavailableSolver>();
#else
  extern std::unique_ptr<QpSolver> makeOsqpSolver(
    int max_iter, double abs_tol, double rel_tol, double timeout_s);
  return makeOsqpSolver(max_iter, abs_tol, rel_tol, timeout_s);
#endif
}

}  // namespace linear_mpc_controller
