#ifndef INTEG_SURFACE_ALIGNMENT__STABILITY_HPP_
#define INTEG_SURFACE_ALIGNMENT__STABILITY_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <deque>
#include <limits>
#include <optional>
#include <utility>

namespace integ_surface_alignment
{

template<std::size_t N>
using Samples = std::deque<std::pair<double, std::array<double, N>>>;

template<std::size_t N>
struct Window
{
  std::array<double, N> mean{}, stddev{}, range{};
};

// Interpolate at both window boundaries and integrate the piecewise linear signal.
template<std::size_t N>
std::optional<Window<N>> summarize(const Samples<N> & samples, double from, double to)
{
  constexpr double epsilon = 1e-8;
  if (samples.size() < 2 || to <= from ||
      samples.front().first > from + epsilon || samples.back().first < to - epsilon) {
    return std::nullopt;
  }
  Window<N> stats;
  std::array<double, N> square{}, lower, upper;
  lower.fill(std::numeric_limits<double>::infinity());
  upper.fill(-std::numeric_limits<double>::infinity());
  double elapsed = 0.0;
  const auto & origin = samples.front().second;
  for (std::size_t i = 1; i < samples.size(); ++i) {
    const auto & [t0, values0] = samples[i - 1];
    const auto & [t1, values1] = samples[i];
    const double a = std::max(t0, from), b = std::min(t1, to);
    if (b <= a) { continue; }
    const double dt = b - a;
    elapsed += dt;
    for (std::size_t j = 0; j < N; ++j) {
      const double v0 = values0[j] - origin[j];
      const double v1 = values1[j] - origin[j];
      const double va = v0 + (v1 - v0) * (a - t0) / (t1 - t0);
      const double vb = v0 + (v1 - v0) * (b - t0) / (t1 - t0);
      stats.mean[j] += (va + vb) * 0.5 * dt;
      square[j] += (va * va + va * vb + vb * vb) * dt / 3.0;
      lower[j] = std::min({lower[j], va, vb});
      upper[j] = std::max({upper[j], va, vb});
    }
  }
  if (elapsed < to - from - epsilon || elapsed <= 0.0) { return std::nullopt; }
  for (std::size_t j = 0; j < N; ++j) {
    const double centered = stats.mean[j] / elapsed;
    stats.stddev[j] = std::sqrt(std::max(0.0, square[j] / elapsed - centered * centered));
    stats.mean[j] = centered + origin[j];
    stats.range[j] = upper[j] - lower[j];
  }
  return stats;
}

}  // namespace integ_surface_alignment

#endif
