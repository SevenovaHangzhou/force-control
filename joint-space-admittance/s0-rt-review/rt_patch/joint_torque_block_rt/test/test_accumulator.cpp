#include "joint_torque_block_rt/accumulator.hpp"
#include "joint_torque_block_rt/raw_recorder.hpp"

#include <cassert>
#include <cmath>
#include <limits>
#include <memory>

using namespace joint_torque_block_rt;

int main()
{
  Accumulator accumulator;
  for (std::size_t sample = 0; sample < kSamplesPerBlock; ++sample) {
    CycleSample cycle;
    cycle.monotonic_stamp_ns = (sample + 1U) * 1000000U;
    for (std::size_t joint = 0; joint < kJointCount; ++joint) {
      cycle.position_rad[joint] = 100.0 + static_cast<double>(sample);
      cycle.torque_raw[joint] = static_cast<double>(sample + joint);
      cycle.temperature_c[joint] = 30.0 + static_cast<double>(joint);
    }
    if (sample == 3) {cycle.torque_raw[10] = std::numeric_limits<double>::quiet_NaN();}
    for (std::size_t side = 0; side < kSideCount; ++side) {
      for (std::size_t axis = 0; axis < kWrenchAxes; ++axis) {
        cycle.wrench_raw_si[side][axis] = static_cast<double>(sample + side + axis);
      }
    }
    accumulator.add_cycle(cycle);
  }
  BlockSnapshot block;
  assert(accumulator.take(block));
  assert(block.monotonic_stamp_ns == 20000000U);
  assert(block.samples_per_block == 20U);
  assert(block.valid_samples[9] == 20U);
  assert(block.valid_samples[10] == 19U);
  assert(block.position_rad[0] == 119.0);
  assert(std::abs(block.torque_raw_mean[9] - 18.5) < 1e-12);
  assert(block.wrench_valid_samples[0] == 20U);
  assert(!accumulator.take(block));

  // Heap allocation avoids putting the preallocated 120 s buffer on a small thread stack.
  auto recorder = std::make_unique<RawRecorder120s>();
  assert(recorder->begin());
  LeftRawSample raw;
  for (std::size_t index = 0; index < kRawSamples; ++index) {
    raw.monotonic_stamp_ns = index * 1000000U;
    recorder->write(raw);
  }
  assert(recorder->state() == RawRecorder120s::State::Complete);
  assert(recorder->count() == kRawSamples);
  assert(recorder->acknowledge_written());
  return 0;
}
