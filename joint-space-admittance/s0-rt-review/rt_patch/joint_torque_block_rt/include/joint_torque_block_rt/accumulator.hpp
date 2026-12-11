#ifndef JOINT_TORQUE_BLOCK_RT__ACCUMULATOR_HPP_
#define JOINT_TORQUE_BLOCK_RT__ACCUMULATOR_HPP_

#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace joint_torque_block_rt
{

constexpr std::size_t kJointCount = 14;
constexpr std::size_t kSideCount = 2;
constexpr std::size_t kWrenchAxes = 6;
constexpr std::size_t kSamplesPerBlock = 20;

struct CycleSample
{
  std::uint64_t monotonic_stamp_ns{0};
  std::array<double, kJointCount> position_rad{};
  std::array<double, kJointCount> torque_raw{};
  std::array<std::array<double, kWrenchAxes>, kSideCount> wrench_raw_si{};
  std::array<double, kJointCount> temperature_c{};
};

struct BlockSnapshot
{
  std::uint64_t monotonic_stamp_ns{0};
  std::uint64_t block_sequence{0};
  std::uint64_t dropped_blocks{0};
  std::uint16_t samples_per_block{kSamplesPerBlock};
  std::array<double, kJointCount> position_rad{};
  std::array<double, kJointCount> torque_raw_mean{};
  std::array<std::uint16_t, kJointCount> valid_samples{};
  std::array<std::array<double, kWrenchAxes>, kSideCount> wrench_mean{};
  std::array<std::uint16_t, kSideCount> wrench_valid_samples{};
  std::array<double, kJointCount> temperature_c{};
};

// Single RT producer, single non-RT consumer. Fixed storage; push/pop never allocate or lock.
template<std::size_t Capacity>
class SpscRing
{
  static_assert(Capacity >= 2, "ring needs at least two slots");
public:
  bool push(const BlockSnapshot & value) noexcept
  {
    const auto write = write_.load(std::memory_order_relaxed);
    const auto next = (write + 1U) % Capacity;
    if (next == read_.load(std::memory_order_acquire)) {return false;}
    slots_[write] = value;
    write_.store(next, std::memory_order_release);
    return true;
  }

  bool pop(BlockSnapshot & value) noexcept
  {
    const auto read = read_.load(std::memory_order_relaxed);
    if (read == write_.load(std::memory_order_acquire)) {return false;}
    value = slots_[read];
    read_.store((read + 1U) % Capacity, std::memory_order_release);
    return true;
  }

private:
  std::array<BlockSnapshot, Capacity> slots_{};
  alignas(64) std::atomic<std::size_t> write_{0};
  alignas(64) std::atomic<std::size_t> read_{0};
};

class Accumulator
{
public:
  void add_cycle(const CycleSample & sample) noexcept
  {
    last_stamp_ns_ = sample.monotonic_stamp_ns;
    last_position_ = sample.position_rad;
    last_temperature_ = sample.temperature_c;
    for (std::size_t joint = 0; joint < kJointCount; ++joint) {
      if (std::isfinite(sample.torque_raw[joint])) {
        torque_sum_[joint] += sample.torque_raw[joint];
        ++torque_count_[joint];
      }
    }
    for (std::size_t side = 0; side < kSideCount; ++side) {
      bool complete = true;
      for (std::size_t axis = 0; axis < kWrenchAxes; ++axis) {
        complete = complete && std::isfinite(sample.wrench_raw_si[side][axis]);
      }
      if (complete) {
        for (std::size_t axis = 0; axis < kWrenchAxes; ++axis) {
          wrench_sum_[side][axis] += sample.wrench_raw_si[side][axis];
        }
        ++wrench_count_[side];
      }
    }
    if (++cycles_ == kSamplesPerBlock) {finish_block();}
  }

  bool take(BlockSnapshot & out) noexcept {return ready_.pop(out);}

private:
  void finish_block() noexcept
  {
    BlockSnapshot block;
    block.monotonic_stamp_ns = last_stamp_ns_;
    block.block_sequence = ++sequence_;
    block.dropped_blocks = dropped_;
    block.position_rad = last_position_;
    block.temperature_c = last_temperature_;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    for (std::size_t joint = 0; joint < kJointCount; ++joint) {
      block.valid_samples[joint] = torque_count_[joint];
      block.torque_raw_mean[joint] = torque_count_[joint] == 0 ? nan :
        torque_sum_[joint] / static_cast<double>(torque_count_[joint]);
    }
    for (std::size_t side = 0; side < kSideCount; ++side) {
      block.wrench_valid_samples[side] = wrench_count_[side];
      for (std::size_t axis = 0; axis < kWrenchAxes; ++axis) {
        block.wrench_mean[side][axis] = wrench_count_[side] == 0 ? nan :
          wrench_sum_[side][axis] / static_cast<double>(wrench_count_[side]);
      }
    }
    if (!ready_.push(block)) {++dropped_;}
    reset_block();
  }

  void reset_block() noexcept
  {
    cycles_ = 0;
    torque_sum_.fill(0.0);
    torque_count_.fill(0);
    wrench_count_.fill(0);
    for (auto & side : wrench_sum_) {side.fill(0.0);}
  }

  std::size_t cycles_{0};
  std::uint64_t last_stamp_ns_{0};
  std::uint64_t sequence_{0};
  std::uint64_t dropped_{0};
  std::array<double, kJointCount> last_position_{};
  std::array<double, kJointCount> last_temperature_{};
  std::array<double, kJointCount> torque_sum_{};
  std::array<std::uint16_t, kJointCount> torque_count_{};
  std::array<std::array<double, kWrenchAxes>, kSideCount> wrench_sum_{};
  std::array<std::uint16_t, kSideCount> wrench_count_{};
  SpscRing<8> ready_{};
};

}  // namespace joint_torque_block_rt
#endif
