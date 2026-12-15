#ifndef INTEG_WRENCH_COMPENSATION__DETAIL__ONLINE_BIAS_POLICY_HPP_
#define INTEG_WRENCH_COMPENSATION__DETAIL__ONLINE_BIAS_POLICY_HPP_

#include <array>
#include <cmath>
#include <cstdint>

namespace integ_wrench_compensation::detail
{
inline constexpr std::int64_t kOnlineCaptureNs = 2'000'000'000;
inline constexpr std::int64_t kMinuteNs = 60'000'000'000;
inline constexpr std::int64_t kBiasLifetimeNs = 90 * kMinuteNs;
inline constexpr double kStationaryVelocityRadS = 0.5 * 3.14159265358979323846 / 180.0;

inline bool bias_is_current(std::int64_t age_ns)
{
  return age_ns >= 0 && age_ns < kBiasLifetimeNs;
}

inline bool bias_jump_allowed(const std::array<double, 6> & delta, std::int64_t age_ns)
{
  if (age_ns < 0) {return false;}
  const double minutes = static_cast<double>(age_ns) / static_cast<double>(kMinuteNs);
  return std::hypot(delta[0], delta[1], delta[2]) <= 2.0 + 0.1 * minutes &&
         std::hypot(delta[3], delta[4], delta[5]) <= 0.3 + 0.01 * minutes;
}
}  // namespace integ_wrench_compensation::detail

#endif  // INTEG_WRENCH_COMPENSATION__DETAIL__ONLINE_BIAS_POLICY_HPP_
