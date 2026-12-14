// ROS-free Frenet free-interval corridor extractor with spatial-temporal
// homotopy hysteresis (V2.1 Stage A).
#ifndef LINEAR_MPC_CONTROLLER__CONTROL__FRENET_CORRIDOR_HPP_
#define LINEAR_MPC_CONTROLLER__CONTROL__FRENET_CORRIDOR_HPP_

#include <functional>
#include <utility>
#include <vector>

#include "linear_mpc_controller/model/differential_drive_model.hpp"
#include "linear_mpc_controller/mpc/qp_problem.hpp"

namespace linear_mpc_controller
{

struct FrenetCorridorParams
{
  double half_width_m = 0.75;        // cross-section scan half-width (m)
  double scan_step_m = 0.025;        // lateral sampling resolution (m)
  double robot_radius_m = 0.11;      // physical chassis inscribed radius (m)
  double safety_margin_m = 0.07;     // extra clearance outside robot_radius_m (m)
  double comfort_margin_m = 0.06;    // extra comfort offset for ey_ref inside corridor (m)
  double ramp_slope = 0.45;          // max |d(ey_ref)/ds| spatial preview ramp (m/m)
  double hysteresis_bonus_m = 0.22;  // temporal side-lock bonus preventing L/R chatter (m)
  int side_switch_debounce_ticks = 4;  // consecutive ticks before flipping when old side is still passable
};

class FrenetCorridorExtractor
{
public:
  /// Returns true if world/path point (x, y) is occupied by a lethal obstacle cell
  /// (raw LETHAL_OBSTACLE == 254, avoiding double inflation with r_safe).
  using LethalQuery = std::function<bool(double x, double y)>;

  explicit FrenetCorridorExtractor(const FrenetCorridorParams & params = FrenetCorridorParams{});

  void setParams(const FrenetCorridorParams & params) { params_ = params; }
  const FrenetCorridorParams & params() const { return params_; }
  void reset() { preferred_side_ = 0; opposite_side_streak_ = 0; }
  int preferredSide() const { return preferred_side_; }

  /// Extract N corridor bounds for anchors[1..N] (anchors has size N + 1).
  /// Reuses internal scratch buffers to avoid per-cycle heap allocations in 20 Hz loops.
  std::vector<CorridorStepBound> extract(
    const std::vector<TrackPoint> & anchors,
    double current_ey,
    const LethalQuery & is_lethal);

private:
  FrenetCorridorParams params_;
  int preferred_side_ = 0;  // +1 left bypass, -1 right bypass, 0 open/uncommitted
  int opposite_side_streak_ = 0;
  std::vector<std::pair<double, double>> free_intervals_;
  std::vector<std::pair<double, double>> candidates_;
};

}  // namespace linear_mpc_controller

#endif  // LINEAR_MPC_CONTROLLER__CONTROL__FRENET_CORRIDOR_HPP_
