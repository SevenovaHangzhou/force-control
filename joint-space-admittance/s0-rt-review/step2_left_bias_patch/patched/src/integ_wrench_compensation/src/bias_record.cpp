#include "integ_wrench_compensation/detail/bias_record.hpp"
#include <cmath>
#include <stdexcept>
namespace integ_wrench_compensation::detail
{
std::optional<RestoredBias> load_startup_bias(
  const BackendConfiguration & config, const CompensationIdentity & identity)
{
  if (config.startup_bias_resource.empty() && config.startup_bias_sha256.empty()) {return std::nullopt;}
  if (!config.retain_bias_on_stream_reset || config.startup_bias_resource.empty() ||
    config.startup_bias_sha256.size() != 64) {throw std::runtime_error("BIAS_RESTORE_CONFIG_INVALID");}
  const auto bytes = read_file(config.startup_bias_resource);
  const auto hash = sha256_hex(bytes);
  if (hash != config.startup_bias_sha256) {throw std::runtime_error("BIAS_RECORD_HASH_MISMATCH");}
  const auto record = parse_json(bytes);
  if (record.at("kind").as_string("kind") != "startup_bias" || !record.at("accepted").as_bool("accepted")) {
    throw std::runtime_error("BIAS_RECORD_NOT_ACCEPTED");
  }
  for (const auto key : {"no_contact", "no_payload", "assembly_unchanged", "preheated"}) {
    if (!record.at("checks").at(key).as_bool(key)) {throw std::runtime_error("BIAS_RECORD_CHECKS_MISSING");}
  }
  if (record.at("sensor_name").as_string("sensor_name") != config.sensor_name ||
    record.at("sensor_frame").as_string("sensor_frame") != config.sensor_frame ||
    record.at("model_id").as_string("model_id") != identity.model_id ||
    record.at("calibration_id").as_string("calibration_id") != identity.calibration_id ||
    record.at("payload_id").as_string("payload_id") != identity.payload_id) {
    throw std::runtime_error("BIAS_RECORD_IDENTITY_MISMATCH");
  }
  const auto & values = record.at("bias");
  if (values.type != Json::Type::Array || values.array.size() != 6) {throw std::runtime_error("BIAS_VECTOR_INVALID");}
  RestoredBias result;
  for (std::size_t i = 0; i < 6; ++i) {result.bias[i] = values.array[i].as_number("bias");}
  const auto & deviation = record.at("std");
  if (deviation.type != Json::Type::Array || deviation.array.size() != 6) {
    throw std::runtime_error("BIAS_STD_VECTOR_INVALID");
  }
  for (std::size_t i = 0; i < 6; ++i) {
    result.deviation[i] = deviation.array[i].as_number("std");
  }
  result.gravity = record.at("gravity_force_at_capture").as_vector3("gravity_force_at_capture");
  const double stamp = record.at("last_stamp_ns").as_number("last_stamp_ns");
  if (!(stamp > 0 && stamp < 9223372036854775808.0) || std::floor(stamp) != stamp) {
    throw std::runtime_error("BIAS_RECORD_TIME_INVALID");
  }
  result.stamp_ns = static_cast<std::int64_t>(stamp);
  const double generation = record.at("generation").as_number("generation");
  const double samples = record.at("samples").as_number("samples");
  if (!(generation >= 0 && std::floor(generation) == generation) ||
    !(samples > 0 && std::floor(samples) == samples)) {
    throw std::runtime_error("BIAS_RECORD_COUNTS_INVALID");
  }
  result.generation = static_cast<std::uint64_t>(generation);
  result.samples = static_cast<std::size_t>(samples);
  result.id = "sha256:" + hash;
  return result;
}
}
