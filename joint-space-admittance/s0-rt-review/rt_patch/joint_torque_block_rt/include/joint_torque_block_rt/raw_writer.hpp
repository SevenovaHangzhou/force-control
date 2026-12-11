#ifndef JOINT_TORQUE_BLOCK_RT__RAW_WRITER_HPP_
#define JOINT_TORQUE_BLOCK_RT__RAW_WRITER_HPP_

#include <filesystem>
#include <fstream>
#include <iomanip>

#include "joint_torque_block_rt/raw_recorder.hpp"

namespace joint_torque_block_rt
{

// Non-real-time only. The caller must verify Complete before calling and add a SHA-256 manifest.
inline bool write_left_raw_csv(const RawRecorder120s & recorder, const std::filesystem::path & path)
{
  if (recorder.state() != RawRecorder120s::State::Complete || recorder.count() != kRawSamples) {
    return false;
  }
  std::ofstream output(path, std::ios::binary | std::ios::trunc);
  if (!output) {return false;}
  output << "stamp_ns,left_j3_position_count,left_j4_position_count,left_j5_position_count,"
            "left_j6_position_count,left_j3_torque_raw,left_j4_torque_raw,left_j5_torque_raw,"
            "left_j6_torque_raw,left_la77_fx_raw,left_la77_fy_raw,left_la77_fz_raw,"
            "left_la77_tx_raw,left_la77_ty_raw,left_la77_tz_raw\n";
  output << std::setprecision(17);
  for (std::size_t index = 0; index < recorder.count(); ++index) {
    const auto & row = recorder.data()[index];
    output << row.monotonic_stamp_ns;
    for (const auto value : row.position_count) {output << ',' << value;}
    for (const auto value : row.torque_raw) {output << ',' << value;}
    for (const auto value : row.la77_raw) {output << ',' << value;}
    output << '\n';
  }
  output.flush();
  return output.good();
}

}  // namespace joint_torque_block_rt
#endif
