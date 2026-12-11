#ifndef JOINT_TORQUE_BLOCK_RT__RAW_RECORDER_HPP_
#define JOINT_TORQUE_BLOCK_RT__RAW_RECORDER_HPP_

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace joint_torque_block_rt
{

constexpr std::size_t kRawSamples = 120000;

struct LeftRawSample
{
  std::uint64_t monotonic_stamp_ns{0};
  std::array<std::int64_t, 4> position_count{};  // left J3..J6
  std::array<double, 4> torque_raw{};            // left J3..J6
  std::array<double, 6> la77_raw{};              // six un-biased raw channels
};

// Construct this object outside the RT stack. Its complete 120 s storage is allocated up front.
// begin() is an explicit operator action. RT code calls write() only.
class RawRecorder120s
{
public:
  enum class State : std::uint8_t {Idle, Recording, Complete};

  bool begin() noexcept
  {
    State expected = State::Idle;
    if (!state_.compare_exchange_strong(expected, State::Recording, std::memory_order_acq_rel)) {
      return false;
    }
    count_.store(0, std::memory_order_release);
    return true;
  }

  void write(const LeftRawSample & sample) noexcept
  {
    if (state_.load(std::memory_order_relaxed) != State::Recording) {return;}
    const auto index = count_.load(std::memory_order_relaxed);
    if (index >= samples_.size()) {
      state_.store(State::Complete, std::memory_order_release);
      return;
    }
    samples_[index] = sample;
    count_.store(index + 1U, std::memory_order_release);
    if (index + 1U == samples_.size()) {
      state_.store(State::Complete, std::memory_order_release);
    }
  }

  State state() const noexcept {return state_.load(std::memory_order_acquire);}
  std::size_t count() const noexcept {return count_.load(std::memory_order_acquire);}
  const LeftRawSample * data() const noexcept {return samples_.data();}

  // Call only after the non-RT writer has persisted the completed buffer.
  bool acknowledge_written() noexcept
  {
    State expected = State::Complete;
    return state_.compare_exchange_strong(expected, State::Idle, std::memory_order_acq_rel);
  }

private:
  std::array<LeftRawSample, kRawSamples> samples_{};
  std::atomic<std::size_t> count_{0};
  std::atomic<State> state_{State::Idle};
};

}  // namespace joint_torque_block_rt
#endif
