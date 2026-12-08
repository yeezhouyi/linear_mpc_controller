#ifndef LEAP_E8_V2_FIRMWARE_V2_MATH_HPP_
#define LEAP_E8_V2_FIRMWARE_V2_MATH_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace leap_fw_v2
{

inline constexpr float kPiF = 3.14159265358979323846f;

inline float normalizeAngleRad(float angle)
{
  while (angle > kPiF) {
    angle -= 2.0f * kPiF;
  }
  while (angle < -kPiF) {
    angle += 2.0f * kPiF;
  }
  return angle;
}

struct RawPulseOdomParams
{
  float wheel_diameter_mm = 65.0f;
  float track_width_mm = 131.7f;
  float pulses_per_rev = 4680.0f;
};

struct RawPulseOdomState
{
  float x_mm = 0.0f;
  float y_mm = 0.0f;
  float yaw_rad = 0.0f;
  float total_distance_mm = 0.0f;
  float vx_mms = 0.0f;
  float wz_rads = 0.0f;
};

inline void stepRawPulseOdomRk2(
  RawPulseOdomState & state,
  int32_t dcount_left,
  int32_t dcount_right,
  float dt,
  const RawPulseOdomParams & params)
{
  if (dt <= 0.0f || params.pulses_per_rev <= 0.0f ||
    params.wheel_diameter_mm <= 0.0f || params.track_width_mm <= 0.0f)
  {
    return;
  }

  const float mm_per_pulse = (kPiF * params.wheel_diameter_mm) / params.pulses_per_rev;
  const float ds_left = static_cast<float>(dcount_left) * mm_per_pulse;
  const float ds_right = static_cast<float>(dcount_right) * mm_per_pulse;
  const float ds = 0.5f * (ds_left + ds_right);
  const float dyaw = (ds_right - ds_left) / params.track_width_mm;

  const float yaw_mid = state.yaw_rad + 0.5f * dyaw;
  state.x_mm += ds * std::cos(yaw_mid);
  state.y_mm += ds * std::sin(yaw_mid);
  state.yaw_rad = normalizeAngleRad(state.yaw_rad + dyaw);
  state.total_distance_mm += std::fabs(ds);
  state.vx_mms = ds / dt;
  state.wz_rads = dyaw / dt;
}

struct WheelPwmParams
{
  float deadband_pwm[2] = {135.0f, 135.0f};
  float ff_pwm_per_rpm[2] = {0.8f, 0.8f};
  float ramp_rpm = 12.0f;
  float max_pwm = 255.0f;
  float zero_rpm_eps = 0.2f;
};

inline int16_t computeSmoothWheelPwm(
  int wheel_idx,
  float target_rpm,
  float pid_output,
  const WheelPwmParams & params)
{
  if (wheel_idx < 0 || wheel_idx > 1) {
    return 0;
  }
  if (!std::isfinite(target_rpm) || !std::isfinite(pid_output)) {
    return 0;
  }
  const float abs_target = std::fabs(target_rpm);
  if (abs_target < params.zero_rpm_eps) {
    return 0;
  }

  const float sign = (target_rpm > 0.0f) ? 1.0f : -1.0f;
  const float ramp_denom = (params.ramp_rpm > 1e-3f) ? params.ramp_rpm : 1e-3f;
  const float ramp_ratio = std::min(1.0f, abs_target / ramp_denom);
  const float db_ff = sign * params.deadband_pwm[wheel_idx] * ramp_ratio;
  const float vel_ff = params.ff_pwm_per_rpm[wheel_idx] * target_rpm;
  const float raw = db_ff + vel_ff + pid_output;
  const float clamped = std::clamp(raw, -params.max_pwm, params.max_pwm);
  return static_cast<int16_t>(std::lround(clamped));
}

struct PingGateState
{
  uint32_t last_ok_ms = 0;
  uint32_t last_ping_ms = 0;
  uint32_t consecutive_pub_failures = 0;
  bool ping_attempted = false;
};

inline void resetPingGate(PingGateState & state, uint32_t now_ms)
{
  state.last_ok_ms = now_ms;
  state.last_ping_ms = now_ms;
  state.consecutive_pub_failures = 0;
  state.ping_attempted = false;
}

inline void recordTransportOk(PingGateState & state, uint32_t now_ms)
{
  state.last_ok_ms = now_ms;
  state.consecutive_pub_failures = 0;
}

inline void recordPublishFailure(PingGateState & state)
{
  ++state.consecutive_pub_failures;
}

inline bool shouldPingAgent(
  PingGateState & state,
  uint32_t now_ms,
  uint32_t idle_timeout_ms = 1500,
  uint32_t max_pub_failures = 3,
  uint32_t min_ping_interval_ms = 1000)
{
  if (state.ping_attempted && (now_ms - state.last_ping_ms) < min_ping_interval_ms) {
    return false;
  }
  const bool idle_expired = (now_ms - state.last_ok_ms) >= idle_timeout_ms;
  const bool pub_failed = state.consecutive_pub_failures >= max_pub_failures;
  if (idle_expired || pub_failed) {
    state.last_ping_ms = now_ms;
    state.ping_attempted = true;
    return true;
  }
  return false;
}

}  // namespace leap_fw_v2

#endif  // LEAP_E8_V2_FIRMWARE_V2_MATH_HPP_
