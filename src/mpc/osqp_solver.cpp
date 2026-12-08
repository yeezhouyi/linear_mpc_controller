// OSQP-backed QP solver with persistent hot-updatable workspace (U3, V2.1).
#include "linear_mpc_controller/mpc/qp_problem.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <vector>

#include <osqp.h>

namespace linear_mpc_controller
{
namespace
{

c_int toCscValueNonzero(
  const Eigen::MatrixXd & dense, bool upper_only,
  std::vector<c_float> & values, std::vector<c_int> & row_idx, std::vector<c_int> & col_ptr)
{
  const c_int rows = static_cast<c_int>(dense.rows());
  const c_int cols = static_cast<c_int>(dense.cols());
  values.clear();
  row_idx.clear();
  col_ptr.assign(cols + 1, 0);
  for (c_int j = 0; j < cols; ++j) {
    for (c_int i = 0; i < rows; ++i) {
      if (upper_only && i > j) continue;
      const double v = dense(i, j);
      if (v == 0.0) continue;
      values.push_back(static_cast<c_float>(v));
      row_idx.push_back(i);
    }
    col_ptr[j + 1] = static_cast<c_int>(values.size());
  }
  return cols;
}

c_int toCscMaskedSym(
  const Eigen::MatrixXd & H, const QpSolver::SparsityMask & mask,
  std::vector<c_float> & values, std::vector<c_int> & row_idx, std::vector<c_int> & col_ptr)
{
  const c_int cols = static_cast<c_int>(H.cols());
  values.clear();
  row_idx.clear();
  col_ptr.assign(cols + 1, 0);
  for (c_int j = 0; j < cols; ++j) {
    for (c_int i = 0; i <= j; ++i) {
      if (mask(i, j) == 0) continue;
      values.push_back(static_cast<c_float>(0.5 * (H(i, j) + H(j, i))));
      row_idx.push_back(i);
    }
    col_ptr[j + 1] = static_cast<c_int>(values.size());
  }
  return cols;
}

c_int toCscMasked(
  const Eigen::MatrixXd & dense, const QpSolver::SparsityMask & mask, bool upper_only,
  std::vector<c_float> & values, std::vector<c_int> & row_idx, std::vector<c_int> & col_ptr)
{
  const c_int rows = static_cast<c_int>(dense.rows());
  const c_int cols = static_cast<c_int>(dense.cols());
  values.clear();
  row_idx.clear();
  col_ptr.assign(cols + 1, 0);
  for (c_int j = 0; j < cols; ++j) {
    for (c_int i = 0; i < rows; ++i) {
      if (upper_only && i > j) continue;
      if (mask(i, j) == 0) continue;
      values.push_back(static_cast<c_float>(dense(i, j)));
      row_idx.push_back(i);
    }
    col_ptr[j + 1] = static_cast<c_int>(values.size());
  }
  return cols;
}

class OsqpSolver : public QpSolver
{
public:
  OsqpSolver(int max_iter, double abs_tol, double rel_tol, double timeout_s)
  : max_iter_(max_iter), abs_tol_(abs_tol), rel_tol_(rel_tol), timeout_s_(timeout_s) {}

  ~OsqpSolver() override
  {
    resetWorkspace();
  }

  std::size_t setupCount() const override { return setup_count_; }
  std::size_t hotUpdateCount() const override { return hot_update_count_; }

  QpSolution solve(const Eigen::MatrixXd & H, const Eigen::VectorXd & q,
    const Eigen::MatrixXd & C, const Eigen::VectorXd & l, const Eigen::VectorXd & u,
    const Eigen::VectorXd & warm_start) override
  {
    std::vector<c_float> px, ax;
    std::vector<c_int> pi, pp, ai, ap;
    toCscValueNonzero(H.selfadjointView<Eigen::Upper>(), true, px, pi, pp);
    toCscValueNonzero(C, false, ax, ai, ap);
    return solveCsc(H, q, C, l, u, warm_start, px, pi, pp, ax, ai, ap, false);
  }

  QpSolution solveWithMask(const Eigen::MatrixXd & H, const Eigen::VectorXd & q,
    const Eigen::MatrixXd & C, const Eigen::VectorXd & l, const Eigen::VectorXd & u,
    const Eigen::VectorXd & warm_start,
    const SparsityMask & h_mask, const SparsityMask & c_mask) override
  {
    if (h_mask.rows() != H.rows() || h_mask.cols() != H.cols() ||
        c_mask.rows() != C.rows() || c_mask.cols() != C.cols())
    {
      return solve(H, q, C, l, u, warm_start);
    }
    toCscMaskedSym(H, h_mask, buf_px_, buf_pi_, buf_pp_);
    toCscMasked(C, c_mask, false, buf_ax_, buf_ai_, buf_ap_);
    return solveCsc(H, q, C, l, u, warm_start, buf_px_, buf_pi_, buf_pp_, buf_ax_, buf_ai_, buf_ap_, true);
  }

private:
  void resetWorkspace()
  {
    if (work_ != nullptr) {
      osqp_cleanup(work_);
      work_ = nullptr;
    }
    cached_n_ = 0;
    cached_m_ = 0;
    cached_pi_.clear();
    cached_pp_.clear();
    cached_ai_.clear();
    cached_ap_.clear();
  }

  bool canHotUpdate(
    c_int n, c_int m,
    const std::vector<c_int> & pi, const std::vector<c_int> & pp,
    const std::vector<c_int> & ai, const std::vector<c_int> & ap) const
  {
    return work_ != nullptr &&
           n == cached_n_ && m == cached_m_ &&
           pp == cached_pp_ && pi == cached_pi_ &&
           ap == cached_ap_ && ai == cached_ai_;
  }

  bool setupWorkspace(
    c_int n, c_int m,
    std::vector<c_float> & px, std::vector<c_int> & pi, std::vector<c_int> & pp,
    std::vector<c_float> & ax, std::vector<c_int> & ai, std::vector<c_int> & ap,
    std::vector<c_float> & qv, std::vector<c_float> & lv, std::vector<c_float> & uv,
    const Eigen::MatrixXd & H, const Eigen::VectorXd & q,
    const Eigen::MatrixXd & C, const Eigen::VectorXd & l, const Eigen::VectorXd & u)
  {
    resetWorkspace();

    OSQPData data{};
    data.n = n;
    data.m = m;
    csc P_mat{};
    csc A_mat{};
    P_mat.m = n; P_mat.n = n; P_mat.nz = -1;
    P_mat.nzmax = static_cast<c_int>(px.size());
    P_mat.x = px.data(); P_mat.i = pi.data(); P_mat.p = pp.data();

    A_mat.m = m; A_mat.n = n; A_mat.nz = -1;
    A_mat.nzmax = static_cast<c_int>(ax.size());
    A_mat.x = ax.data(); A_mat.i = ai.data(); A_mat.p = ap.data();

    data.P = &P_mat;
    data.A = &A_mat;
    data.q = qv.data();
    data.l = lv.data();
    data.u = uv.data();

    OSQPSettings settings;
    osqp_set_default_settings(&settings);
    settings.verbose = 0;
    settings.max_iter = max_iter_;
    settings.eps_abs = abs_tol_;
    settings.eps_rel = rel_tol_;
    settings.polish = (abs_tol_ < 5e-5) ? 1 : 0;
    settings.warm_start = 1;
    settings.adaptive_rho_interval = 25;
#ifdef PROFILING
    settings.time_limit = static_cast<c_float>(std::max(0.0, timeout_s_));
#endif

    const c_int ret = osqp_setup(&work_, &data, &settings);
    if (ret != 0 || work_ == nullptr) {
      work_ = nullptr;
      static bool diag_printed = false;
      if (!diag_printed) {
        diag_printed = true;
        std::cerr << "[osqp_solver] setup failed ret=" << ret
                  << " n=" << H.cols() << " m=" << C.rows()
                  << " finite(H,C,q,l,u)=" << H.allFinite() << C.allFinite()
                  << q.allFinite() << l.allFinite() << u.allFinite()
                  << " nnzP=" << px.size() << " nnzA=" << ax.size() << std::endl;
      }
      return false;
    }

    ++setup_count_;
    cached_n_ = n;
    cached_m_ = m;
    cached_pi_ = pi;
    cached_pp_ = pp;
    cached_ai_ = ai;
    cached_ap_ = ap;
    cached_px_ = px;
    cached_ax_ = ax;
    cached_lv_ = lv;
    cached_uv_ = uv;
    return true;
  }

  QpSolution solveCsc(
    const Eigen::MatrixXd & H, const Eigen::VectorXd & q,
    const Eigen::MatrixXd & C, const Eigen::VectorXd & l, const Eigen::VectorXd & u,
    const Eigen::VectorXd & warm_start,
    std::vector<c_float> & px, std::vector<c_int> & pi, std::vector<c_int> & pp,
    std::vector<c_float> & ax, std::vector<c_int> & ai, std::vector<c_int> & ap,
    bool keep_persistent)
  {
    QpSolution sol;
    const auto t0 = std::chrono::steady_clock::now();

    if (!H.allFinite() || !C.allFinite() || !q.allFinite()) {
      return sol;
    }

    const c_int n = static_cast<c_int>(H.cols());
    const c_int m = static_cast<c_int>(C.rows());

    buf_qv_.assign(q.data(), q.data() + q.size());
    buf_lv_.assign(l.data(), l.data() + l.size());
    buf_uv_.assign(u.data(), u.data() + u.size());
    auto & qv = buf_qv_;
    auto & lv = buf_lv_;
    auto & uv = buf_uv_;
    for (auto & v : lv) if (v <= -1e19 || std::isnan(v)) v = -OSQP_INFTY;
    for (auto & v : uv) if (v >=  1e19 || std::isnan(v)) v =  OSQP_INFTY;

    bool used_hot_update = false;
    if (keep_persistent && canHotUpdate(n, m, pi, pp, ai, ap)) {
      bool pa_changed = (px.size() != cached_px_.size() || ax.size() != cached_ax_.size());
      if (!pa_changed) {
        for (std::size_t i = 0; i < px.size(); ++i) {
          if (std::fabs(px[i] - cached_px_[i]) > 1e-9) { pa_changed = true; break; }
        }
      }
      if (!pa_changed) {
        for (std::size_t i = 0; i < ax.size(); ++i) {
          if (std::fabs(ax[i] - cached_ax_[i]) > 1e-9) { pa_changed = true; break; }
        }
      }
      c_int r_pa = 0;
      if (pa_changed) {
        r_pa = osqp_update_P_A(
          work_, px.data(), OSQP_NULL, static_cast<c_int>(px.size()),
          ax.data(), OSQP_NULL, static_cast<c_int>(ax.size()));
        if (r_pa == 0) {
          cached_px_ = px;
          cached_ax_ = ax;
        }
      }
      const c_int r_q = (r_pa == 0) ? osqp_update_lin_cost(work_, qv.data()) : r_pa;
      const c_int r_b = (r_q == 0) ? osqp_update_bounds(work_, lv.data(), uv.data()) : r_q;
      if (r_b == 0) {
        used_hot_update = true;
        ++hot_update_count_;
      } else {
        resetWorkspace();
      }
    }

    if (!used_hot_update) {
      if (!setupWorkspace(n, m, px, pi, pp, ax, ai, ap, qv, lv, uv, H, q, C, l, u)) {
        return sol;
      }
    }

    if (!used_hot_update) {
      if (warm_start.size() == static_cast<Eigen::Index>(n)) {
        std::vector<c_float> w(warm_start.data(), warm_start.data() + n);
        osqp_warm_start_x(work_, w.data());
      }
    } else if (warm_start.size() != static_cast<Eigen::Index>(n)) {
      std::vector<c_float> zx(static_cast<std::size_t>(n), 0.0);
      std::vector<c_float> zy(static_cast<std::size_t>(m), 0.0);
      osqp_warm_start(work_, zx.data(), zy.data());
    }

    c_int st = osqp_solve(work_);
    c_int status_val = (st == 0) ? work_->info->status_val : st;

    if (used_hot_update &&
        status_val != OSQP_SOLVED &&
        status_val != OSQP_SOLVED_INACCURATE &&
        status_val != OSQP_TIME_LIMIT_REACHED)
    {
      if (setupWorkspace(n, m, px, pi, pp, ax, ai, ap, qv, lv, uv, H, q, C, l, u)) {
        if (warm_start.size() == static_cast<Eigen::Index>(n)) {
          std::vector<c_float> w(warm_start.data(), warm_start.data() + n);
          osqp_warm_start_x(work_, w.data());
        }
        st = osqp_solve(work_);
        status_val = (st == 0) ? work_->info->status_val : st;
      }
    }

    const auto t1 = std::chrono::steady_clock::now();
    sol.solve_time_us = std::chrono::duration<double, std::micro>(t1 - t0).count();

    if (work_ == nullptr) {
      return sol;
    }

    if (status_val == OSQP_TIME_LIMIT_REACHED) {
      sol.status = QpSolution::Status::kTimeout;
      sol.iterations = static_cast<int>(work_->info->iter);
      sol.pri_res = static_cast<double>(work_->info->pri_res);
      sol.dua_res = static_cast<double>(work_->info->dua_res);
      if (!keep_persistent) resetWorkspace();
      return sol;
    }

    if (status_val == OSQP_SOLVED || status_val == OSQP_SOLVED_INACCURATE) {
      sol.status = (status_val == OSQP_SOLVED) ? QpSolution::Status::kSolved :
        QpSolution::Status::kApproximate;
      sol.u = Eigen::VectorXd::Zero(n);
      for (c_int i = 0; i < n; ++i) {
        sol.u(i) = static_cast<double>(work_->solution->x[i]);
      }
      sol.iterations = static_cast<int>(work_->info->iter);
      sol.objective = static_cast<double>(work_->info->obj_val);
      sol.pri_res = static_cast<double>(work_->info->pri_res);
      sol.dua_res = static_cast<double>(work_->info->dua_res);
    } else {
      resetWorkspace();
      return sol;
    }

    if (!keep_persistent) {
      resetWorkspace();
    }
    return sol;
  }

  int max_iter_;
  double abs_tol_;
  double rel_tol_;
  double timeout_s_;

  OSQPWorkspace * work_ = nullptr;
  c_int cached_n_ = 0;
  c_int cached_m_ = 0;
  std::vector<c_int> cached_pi_;
  std::vector<c_int> cached_pp_;
  std::vector<c_int> cached_ai_;
  std::vector<c_int> cached_ap_;
  std::vector<c_float> cached_px_;
  std::vector<c_float> cached_ax_;
  std::vector<c_float> cached_lv_;
  std::vector<c_float> cached_uv_;
  std::vector<c_float> buf_px_, buf_ax_, buf_qv_, buf_lv_, buf_uv_;
  std::vector<c_int> buf_pi_, buf_pp_, buf_ai_, buf_ap_;
  std::size_t setup_count_ = 0;
  std::size_t hot_update_count_ = 0;
};

}  // namespace

std::unique_ptr<QpSolver> makeOsqpSolver(
  int max_iter, double abs_tol, double rel_tol, double timeout_s)
{
  return std::make_unique<OsqpSolver>(max_iter, abs_tol, rel_tol, timeout_s);
}

}  // namespace linear_mpc_controller
