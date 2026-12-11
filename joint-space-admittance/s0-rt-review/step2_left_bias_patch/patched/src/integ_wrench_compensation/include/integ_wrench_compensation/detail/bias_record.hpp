#ifndef INTEG_WRENCH_COMPENSATION__DETAIL__BIAS_RECORD_HPP_
#define INTEG_WRENCH_COMPENSATION__DETAIL__BIAS_RECORD_HPP_
#include "integ_wrench_compensation/backend.hpp"
#include "integ_wrench_compensation/detail/resources.hpp"
namespace integ_wrench_compensation::detail
{
struct RestoredBias
{
  std::array<double, 6> bias;
  std::array<double, 6> deviation;
  Vector3 gravity;
  std::int64_t stamp_ns;
  std::uint64_t generation;
  std::size_t samples;
  std::string id;
};
// Only an explicitly selected, hash-pinned accepted record can be restored.
std::optional<RestoredBias> load_startup_bias(
  const BackendConfiguration & config, const CompensationIdentity & identity);
}
#endif
