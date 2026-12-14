#include "linear_mpc_controller/control/frenet_corridor.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace linear_mpc_controller
{

FrenetCorridorExtractor::FrenetCorridorExtractor(const FrenetCorridorParams & params)
: params_(params)
{
  free_intervals_.reserve(32);
  candidates_.reserve(32);
}

std::vector<CorridorStepBound> FrenetCorridorExtractor::extract(
  const std::vector<TrackPoint> & anchors,
  double current_ey,
  const LethalQuery & is_lethal)
{
  if (anchors.size() < 2 || !is_lethal) {
    return {};
  }
  const int N = static_cast<int>(anchors.size()) - 1;
  const double half_w = std::max(0.20, params_.half_width_m);
  const double step = std::max(0.01, params_.scan_step_m);
  const int n_samples = static_cast<int>(std::floor(2.0 * half_w / step)) + 1;
  const double actual_half_w = 0.5 * (n_samples - 1) * step;

  const double r_robot = std::max(0.02, params_.robot_radius_m);
  const double r_safe = r_robot + std::max(0.0, params_.safety_margin_m);
  const double r_lon = r_robot + 0.5 * std::max(0.0, params_.safety_margin_m);
  // Sample densely (< 5 cm costmap cell) along +/- r_lon so 1-cell LiDAR thin walls never slip through.
  const int lon_steps = std::max(1, static_cast<int>(std::ceil(r_lon / 0.04)));
  const double lon_step = r_lon / static_cast<double>(lon_steps);
  const double min_pass_width = 2.0 * r_robot + 0.02;

  std::vector<CorridorStepBound> out(static_cast<std::size_t>(N));
  double guide_ey = current_ey;
  bool any_split_around_zero = false;
  bool preferred_side_seen_passable = false;
  int active_side_votes = 0;

  for (int k = 0; k < N; ++k) {
    const TrackPoint & a = anchors[static_cast<std::size_t>(k + 1)];
    const double tx = std::cos(a.yaw);
    const double ty = std::sin(a.yaw);
    const double nx = -ty;  // left normal
    const double ny =  tx;

    // 1) Sample lateral cross-section with dense longitudinal footprint check
    free_intervals_.clear();
    bool in_free = false;
    double seg_start = -actual_half_w;

    for (int i = 0; i < n_samples; ++i) {
      const double d = -actual_half_w + i * step;
      const double cx = a.x + d * nx;
      const double cy = a.y + d * ny;
      bool hit = false;
      for (int j = -lon_steps; j <= lon_steps; ++j) {
        const double dl = j * lon_step;
        if (is_lethal(cx + dl * tx, cy + dl * ty)) {
          hit = true;
          break;
        }
      }

      if (!hit) {
        if (!in_free) {
          in_free = true;
          seg_start = (i == 0) ? -actual_half_w : (d - 0.5 * step);
        }
      } else if (in_free) {
        in_free = false;
        const double seg_end = d - 0.5 * step;
        free_intervals_.emplace_back(seg_start, seg_end);
      }
    }
    if (in_free) {
      free_intervals_.emplace_back(seg_start, actual_half_w);
    }

    // 2) Filter passable intervals (fallback to widest interval if squeezed)
    candidates_.clear();
    for (const auto & iv : free_intervals_) {
      if ((iv.second - iv.first) >= min_pass_width) {
        candidates_.push_back(iv);
      }
    }
    if (candidates_.empty() && !free_intervals_.empty()) {
      auto widest = *std::max_element(
        free_intervals_.begin(), free_intervals_.end(),
        [](const auto & lhs, const auto & rhs) {
          return (lhs.second - lhs.first) < (rhs.second - rhs.first);
        });
      candidates_.push_back(widest);
    }

    if (candidates_.empty()) {
      out[static_cast<std::size_t>(k)].ey_min = guide_ey;
      out[static_cast<std::size_t>(k)].ey_max = guide_ey;
      out[static_cast<std::size_t>(k)].ey_ref = guide_ey;
      continue;
    }

    // 3) Spatial continuity + homotopy lock interval selection
    bool has_center_iv = false;
    bool has_locked_side_iv = false;
    for (const auto & iv : candidates_) {
      const double width = iv.second - iv.first;
      double c_lo = iv.first + r_safe;
      double c_hi = iv.second - r_safe;
      if (c_lo > c_hi) {
        c_lo = c_hi = 0.5 * (iv.first + iv.second);
      }
      int iv_side = 0;
      if (c_lo > 1e-3) iv_side = 1;
      else if (c_hi < -1e-3) iv_side = -1;
      if (iv_side == 0) {
        has_center_iv = true;
      } else if (preferred_side_ != 0 && iv_side == preferred_side_ && width >= min_pass_width) {
        has_locked_side_iv = true;
      }
    }

    double best_cost = std::numeric_limits<double>::infinity();
    std::pair<double, double> chosen = candidates_.front();

    for (const auto & iv : candidates_) {
      const double width = iv.second - iv.first;
      double c_lo = iv.first + r_safe;
      double c_hi = iv.second - r_safe;
      if (c_lo > c_hi) {
        c_lo = c_hi = 0.5 * (iv.first + iv.second);
      }
      const double near0 = std::clamp(0.0, c_lo, c_hi);
      const double near_guide = std::clamp(guide_ey, c_lo, c_hi);
      const double dist_guide = std::fabs(guide_ey - near_guide);
      const double dist_zero = std::fabs(near0);

      int iv_side = 0;
      if (c_lo > 1e-3) iv_side = 1;
      else if (c_hi < -1e-3) iv_side = -1;
      if (preferred_side_ != 0 && iv_side == preferred_side_ && width >= min_pass_width) {
        preferred_side_seen_passable = true;
      }
      // Homotopy lock: once committed around a centerline obstacle, skip opposite-side
      // candidates on split sections as long as the committed side stays passable.
      if (preferred_side_ != 0 && !has_center_iv && has_locked_side_iv &&
          iv_side == -preferred_side_) {
        continue;
      }

      double cost = 1.0 * dist_guide + 0.65 * dist_zero - 0.05 * std::min(width, 1.0);
      if (preferred_side_ != 0 && iv_side == preferred_side_) {
        cost -= params_.hysteresis_bonus_m;
      }
      if (cost < best_cost) {
        best_cost = cost;
        chosen = iv;
      }
    }

    // 4) Shrink chosen raw free interval by safety radius
    double ey_lo = chosen.first + r_safe;
    double ey_hi = chosen.second - r_safe;
    if (ey_lo > ey_hi) {
      ey_lo = ey_hi = 0.5 * (chosen.first + chosen.second);
    }

    if (ey_lo > 1e-3) {
      any_split_around_zero = true;
      ++active_side_votes;
    } else if (ey_hi < -1e-3) {
      any_split_around_zero = true;
      --active_side_votes;
    }

    const double mc = std::min(
      std::max(0.0, params_.comfort_margin_m),
      0.5 * std::max(0.0, ey_hi - ey_lo));
    const double ey_ref_raw = std::clamp(0.0, ey_lo + mc, ey_hi - mc);

    out[static_cast<std::size_t>(k)].ey_min = ey_lo;
    out[static_cast<std::size_t>(k)].ey_max = ey_hi;
    out[static_cast<std::size_t>(k)].ey_ref = ey_ref_raw;
    guide_ey = ey_ref_raw;
  }

  if (!any_split_around_zero) {
    preferred_side_ = 0;
    opposite_side_streak_ = 0;
  } else {
    const int winning_side =
      (active_side_votes > 0) ? 1 : (active_side_votes < 0 ? -1 : 0);
    if (winning_side != 0) {
      if (preferred_side_ == 0 || winning_side == preferred_side_) {
        preferred_side_ = winning_side;
        opposite_side_streak_ = 0;
      } else {
        ++opposite_side_streak_;
        const int req_ticks = std::max(1, params_.side_switch_debounce_ticks);
        if (!preferred_side_seen_passable || opposite_side_streak_ >= req_ticks) {
          preferred_side_ = winning_side;
          opposite_side_streak_ = 0;
        }
      }
    }
  }

  // 5) Symmetric backward + forward spatial slope ramp on ey_ref so steering
  // begins smoothly before the obstacle and re-centers smoothly after clearing.
  const double slope = std::max(0.05, params_.ramp_slope);
  for (int k = N - 2; k >= 0; --k) {
    const double ds = std::max(1e-3,
      anchors[static_cast<std::size_t>(k + 2)].s - anchors[static_cast<std::size_t>(k + 1)].s);
    const double max_step = slope * ds;
    const double next_ref = out[static_cast<std::size_t>(k + 1)].ey_ref;
    const double raw_ref = out[static_cast<std::size_t>(k)].ey_ref;
    if (next_ref > raw_ref + max_step) {
      out[static_cast<std::size_t>(k)].ey_ref = std::clamp(
        next_ref - max_step,
        out[static_cast<std::size_t>(k)].ey_min,
        out[static_cast<std::size_t>(k)].ey_max);
    } else if (next_ref < raw_ref - max_step) {
      out[static_cast<std::size_t>(k)].ey_ref = std::clamp(
        next_ref + max_step,
        out[static_cast<std::size_t>(k)].ey_min,
        out[static_cast<std::size_t>(k)].ey_max);
    }
  }
  for (int k = 1; k < N; ++k) {
    const double ds = std::max(1e-3,
      anchors[static_cast<std::size_t>(k + 1)].s - anchors[static_cast<std::size_t>(k)].s);
    const double max_step = slope * ds;
    const double prev_ref = out[static_cast<std::size_t>(k - 1)].ey_ref;
    const double raw_ref = out[static_cast<std::size_t>(k)].ey_ref;
    if (prev_ref > raw_ref + max_step) {
      out[static_cast<std::size_t>(k)].ey_ref = std::clamp(
        prev_ref - max_step,
        out[static_cast<std::size_t>(k)].ey_min,
        out[static_cast<std::size_t>(k)].ey_max);
    } else if (prev_ref < raw_ref - max_step) {
      out[static_cast<std::size_t>(k)].ey_ref = std::clamp(
        prev_ref + max_step,
        out[static_cast<std::size_t>(k)].ey_min,
        out[static_cast<std::size_t>(k)].ey_max);
    }
  }

  return out;
}

}  // namespace linear_mpc_controller
