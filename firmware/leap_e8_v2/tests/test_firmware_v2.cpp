#include "firmware_v2_math.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>

namespace
{

void testRawPulseOdomStraightAndAccel()
{
  leap_fw_v2::RawPulseOdomParams p;
  leap_fw_v2::RawPulseOdomState s;
  const float dt = 0.02f;
  const float mm_per_pulse = (leap_fw_v2::kPiF * p.wheel_diameter_mm) / p.pulses_per_rev;

  int32_t total_counts = 0;
  for (int step = 0; step < 100; ++step) {
    int32_t dc = (step < 20) ? (step + 1) * 2 : ((step < 80) ? 50 : (100 - step) * 2);
    if (total_counts + dc > 4680) {
      dc = 4680 - total_counts;
    }
    total_counts += dc;
    leap_fw_v2::stepRawPulseOdomRk2(s, dc, dc, dt, p);
  }
  assert(total_counts == 4680);
  const float expected_mm = 4680.0f * mm_per_pulse;
  assert(std::fabs(s.x_mm - expected_mm) < 0.05f);
  assert(std::fabs(s.y_mm) < 1e-4f);
  assert(std::fabs(s.yaw_rad) < 1e-5f);
  assert(std::fabs(s.total_distance_mm - expected_mm) < 0.05f);
}

void testRawPulseOdomPureRotation()
{
  leap_fw_v2::RawPulseOdomParams p;
  leap_fw_v2::RawPulseOdomState s;
  const float dt = 0.02f;
  const float mm_per_pulse = (leap_fw_v2::kPiF * p.wheel_diameter_mm) / p.pulses_per_rev;

  const float target_arc_mm = 0.5f * leap_fw_v2::kPiF * (0.5f * p.track_width_mm);
  const int32_t counts_total = static_cast<int32_t>(std::lround(target_arc_mm / mm_per_pulse));
  const int steps = 50;
  int32_t acc = 0;
  for (int i = 0; i < steps; ++i) {
    const int32_t next_acc = (counts_total * (i + 1)) / steps;
    const int32_t dc = next_acc - acc;
    acc = next_acc;
    leap_fw_v2::stepRawPulseOdomRk2(s, -dc, dc, dt, p);
  }
  const float expected_yaw = (2.0f * static_cast<float>(counts_total) * mm_per_pulse) / p.track_width_mm;
  assert(std::fabs(s.x_mm) < 1e-3f);
  assert(std::fabs(s.y_mm) < 1e-3f);
  assert(std::fabs(s.yaw_rad - expected_yaw) < 1e-4f);
}

void testRawPulseOdomCircularArc()
{
  leap_fw_v2::RawPulseOdomParams p;
  leap_fw_v2::RawPulseOdomState s;
  const float dt = 0.02f;
  const float mm_per_pulse = (leap_fw_v2::kPiF * p.wheel_diameter_mm) / p.pulses_per_rev;

  const float R = 450.0f;
  const float arc_l = 0.5f * leap_fw_v2::kPiF * (R - 0.5f * p.track_width_mm);
  const float arc_r = 0.5f * leap_fw_v2::kPiF * (R + 0.5f * p.track_width_mm);
  const int32_t c_l_tot = static_cast<int32_t>(std::lround(arc_l / mm_per_pulse));
  const int32_t c_r_tot = static_cast<int32_t>(std::lround(arc_r / mm_per_pulse));

  const int steps = 200;
  int32_t al = 0, ar = 0;
  for (int i = 0; i < steps; ++i) {
    const int32_t nl = (c_l_tot * (i + 1)) / steps;
    const int32_t nr = (c_r_tot * (i + 1)) / steps;
    leap_fw_v2::stepRawPulseOdomRk2(s, nl - al, nr - ar, dt, p);
    al = nl;
    ar = nr;
  }
  assert(std::fabs(s.x_mm - R) < 0.5f);
  assert(std::fabs(s.y_mm - R) < 0.5f);
  assert(std::fabs(s.yaw_rad - 0.5f * leap_fw_v2::kPiF) < 0.002f);
}

void testSmoothWheelPwm()
{
  leap_fw_v2::WheelPwmParams p;
  assert(leap_fw_v2::computeSmoothWheelPwm(0, 0.0f, 10.0f, p) == 0);
  assert(leap_fw_v2::computeSmoothWheelPwm(0, 0.1f, 10.0f, p) == 0);
  assert(leap_fw_v2::computeSmoothWheelPwm(0, std::numeric_limits<float>::quiet_NaN(), 0.0f, p) == 0);

  int16_t prev = 0;
  for (int rpm = 1; rpm <= 20; ++rpm) {
    int16_t pwm = leap_fw_v2::computeSmoothWheelPwm(0, static_cast<float>(rpm), 0.0f, p);
    assert(pwm > prev);
    prev = pwm;
  }
  const int16_t pos = leap_fw_v2::computeSmoothWheelPwm(1, 30.0f, 5.0f, p);
  const int16_t neg = leap_fw_v2::computeSmoothWheelPwm(1, -30.0f, -5.0f, p);
  assert(pos == -neg);
  assert(leap_fw_v2::computeSmoothWheelPwm(0, 200.0f, 200.0f, p) == 255);
  assert(leap_fw_v2::computeSmoothWheelPwm(0, -200.0f, -200.0f, p) == -255);
}

void testPingGate()
{
  leap_fw_v2::PingGateState g;
  leap_fw_v2::resetPingGate(g, 1000);

  for (uint32_t t = 1050; t <= 6000; t += 50) {
    leap_fw_v2::recordTransportOk(g, t);
    assert(!leap_fw_v2::shouldPingAgent(g, t));
  }

  assert(!leap_fw_v2::shouldPingAgent(g, 7400));
  assert(leap_fw_v2::shouldPingAgent(g, 7500));
  assert(!leap_fw_v2::shouldPingAgent(g, 8000));
  assert(leap_fw_v2::shouldPingAgent(g, 8500));

  leap_fw_v2::recordTransportOk(g, 9000);
  leap_fw_v2::recordPublishFailure(g);
  leap_fw_v2::recordPublishFailure(g);
  assert(!leap_fw_v2::shouldPingAgent(g, 9600));
  leap_fw_v2::recordPublishFailure(g);
  assert(leap_fw_v2::shouldPingAgent(g, 9600));
}

}  // namespace

int main()
{
  testRawPulseOdomStraightAndAccel();
  testRawPulseOdomPureRotation();
  testRawPulseOdomCircularArc();
  testSmoothWheelPwm();
  testPingGate();
  std::printf("test_firmware_v2: ALL PASSED\n");
  return 0;
}
