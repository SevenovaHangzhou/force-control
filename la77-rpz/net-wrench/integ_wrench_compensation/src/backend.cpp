// 净外力补偿后端：静态工具重力 + 本轮固定零偏。
//
// 算法、门限和流程移植自 2026-12-02 实机测试归档的左臂 LA77 净力节点（node.py / core.py）：
// 重力方向沿通过哈希核对的 URDF 关节链计算；零偏在现场确认无接触后静止采集至少 5 s，
// 本会话内固定；可在另一姿态做独立验证。未移植的部分见交接目录 docs/06。
#include "integ_wrench_compensation/backend.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <fstream>
#include <stdexcept>

#include "integ_wrench_compensation/detail/resources.hpp"
#include "integ_wrench_compensation/detail/bias_record.hpp"
#include "integ_wrench_compensation/detail/online_bias_policy.hpp"

namespace integ_wrench_compensation
{
namespace
{

using detail::Vector3;
using Wrench6 = std::array<double, 6>;
using SteadyClock = std::chrono::steady_clock;

constexpr double kStandardGravity = 9.80665;  // m/s²
constexpr std::int64_t kSecondNs = 1000000000LL;

// 零偏采集（与已测 core.py 相同）。
constexpr std::int64_t kCaptureNs = 5 * kSecondNs;           // 至少采 5 s
constexpr std::size_t kCaptureMinSamples = 150;              // 且至少 150 个独立样本
constexpr std::int64_t kCaptureTimeoutNs = 15 * kSecondNs;   // 申请后 15 s 内必须完成
constexpr std::int64_t kSampleGapNs = 100000000LL;           // 采集/验证期间相邻样本间隔上限 0.1 s
constexpr double kPoseRangeRad = 0.002;                      // 期间任一关节的变化范围上限
constexpr double kForceStdLimitN = 0.25;                     // 任一力轴的标准差上限
constexpr double kTorqueStdLimitNm = 0.02;                   // 任一力矩轴的标准差上限
// 会话连续性（与已测 node.py 相同）。
constexpr std::int64_t kFreshNs = 200000000LL;               // 样本间隔超过 0.2 s 即丢弃本轮零偏
constexpr std::uint64_t kCounterJumpLimit = 100000U;         // 计数一次跳变达到该值视为复位
constexpr std::chrono::milliseconds kRequestFreshFor{200};   // 申请采集/验证时最近样本的最大年龄
// 独立姿态验证（与已测 node.py 相同）。
constexpr std::int64_t kValidationNs = 5 * kSecondNs;
constexpr std::size_t kValidationMinSamples = 150;
constexpr std::size_t kValidationMaxSamples = 20000;         // 有界缓存；1 kHz 下 5 s 为 5000
constexpr double kValidationForceRmsLimitN = 2.0;
constexpr double kValidationForceP99LimitN = 4.0;
constexpr double kValidationMinAngleDeg = 10.0;              // 与取零偏姿态的重力夹角下限
// W03：关节反馈对齐。两帧之间线性插值，两帧间隔不得超过该值；不外推。
constexpr std::int64_t kMaxJointBracketNs = 25000000LL;
// 标定内容的合理范围，用来拦截单位写错（例如质心按毫米填）。
constexpr double kMaxToolMassKg = 100.0;
constexpr double kMaxCenterOfMassM = 1.0;

std::string number(double value)
{
  char buffer[40];
  std::snprintf(buffer, sizeof(buffer), "%.17g", value);
  return buffer;
}

std::string brief(double value)
{
  char buffer[40];
  std::snprintf(buffer, sizeof(buffer), "%.4f", value);
  return buffer;
}

std::string signed_component(double value)
{
  char buffer[48];
  std::snprintf(buffer, sizeof(buffer), "%+.6f", value);
  return buffer;
}

std::string tenths(double value)
{
  char buffer[40];
  std::snprintf(buffer, sizeof(buffer), "%.1f", value);
  return buffer;
}

std::string list(const double * values, std::size_t count, std::string (*format)(double))
{
  std::string out;
  for (std::size_t i = 0; i < count; ++i) {
    out += (i == 0 ? "" : ",") + format(values[i]);
  }
  return out;
}

double norm3(const double * v)
{
  return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

// 与 numpy.percentile 默认的线性插值一致。values 会被排序。
double percentile(std::vector<double> & values, double fraction)
{
  std::sort(values.begin(), values.end());
  const double rank = fraction * static_cast<double>(values.size() - 1U);
  const auto low = static_cast<std::size_t>(std::floor(rank));
  const auto high = std::min(low + 1U, values.size() - 1U);
  return values[low] + (rank - static_cast<double>(low)) * (values[high] - values[low]);
}

double root_mean_square(const std::vector<double> & values)
{
  double sum = 0.0;
  for (const double value : values) {
    sum += value * value;
  }
  return std::sqrt(sum / static_cast<double>(values.size()));
}

struct Calibration
{
  std::string sensor_serial;
  double mass_kg{0.0};
  Vector3 center_of_mass_m{};
  bool formal{false};          // fit_approved
  std::string release_level;   // formal / engineering_trial
};

class StaticGravityBackend final : public CompensationBackend
{
public:
  StaticGravityBackend(
    CompensationIdentity identity, detail::SensorChain chain, const Calibration & calibration,
    const BackendConfiguration & configuration, std::string records_directory)
  : identity_(std::move(identity)), chain_(std::move(chain)), arm_indices_(chain_.joint_indices()),
    calibration_(calibration), weight_(calibration.mass_kg * kStandardGravity),
    sensor_name_(configuration.sensor_name), sensor_frame_(configuration.sensor_frame),
    joint_count_(configuration.joint_names.size()), records_directory_(std::move(records_directory)),
    require_independent_validation_(configuration.require_independent_validation),
    retain_bias_(configuration.retain_bias_on_stream_reset),
    online_bias_policy_(configuration.online_bias_policy)
  {
    if (const auto record = detail::load_startup_bias(configuration, identity_)) {
      bias_ = record->bias;
      bias_stamp_ns_ = record->stamp_ns;
      bias_gravity_force_ = record->gravity;
      restored_record_id_ = record->id;
      bias_source_ = "restored_record";
      ++bias_generation_;
      capture_result_ = "RESTORED_ACCEPTED_RECORD";
    }
  }

  const CompensationIdentity & identity() const noexcept override { return identity_; }
  bool preparation_active() const override {return capturing_ || validating_;}

  // W01（会话部分）：静态资源在工厂里已核对；这里只看本会话的零偏和验证。
  bool qualified(std::uint64_t generation, std::string & reason) const override
  {
    if (generation == 0U || generation != generation_) {
      reason = "SESSION_GENERATION_MISMATCH";
      return false;
    }
    if (!bias_) {
      reason = capturing_ ? "CAPTURING_BIAS" : "NEEDS_NO_CONTACT_CONFIRMATION";
      return false;
    }
    if ((calibration_.formal || require_independent_validation_) && !validated_) {
      reason = validating_ ? "VALIDATING" : "NEEDS_INDEPENDENT_VALIDATION";
      return false;
    }
    if (online_bias_policy_ && (!last_ || !detail::bias_is_current(
        last_->stamp_ns - bias_stamp_ns_)))
    {
      reason = "BIAS_EXPIRED";
      return false;
    }
    reason.clear();
    return true;
  }

  // A stream reset discards transient data; retained bias stays bound to immutable resources.
  void reset_session(std::uint64_t generation) override
  {
    const bool drop_bias = bias_.has_value() && !retain_bias_;
    generation_ = generation;
    last_.reset();
    if (capturing_) {capture_result_ = "INTERRUPTED:NEW_SESSION";}
    if (validating_) {validation_result_ = "INTERRUPTED:NEW_SESSION";}
    capturing_ = false;
    validating_ = false;
    if (!retain_bias_) {validated_ = false; bias_.reset();}
    capture_ = {};
    validation_ = {};
    if (!bias_) {capture_result_ = "none"; validation_result_ = "none";}
    if (drop_bias) {
      last_bias_drop_ = "NEW_SESSION";  // 保留到下一次零偏冻结为止，便于现场查原因
      ++bias_drop_count_;
    }
    net_wrench_.reset();
    rate_window_start_ns_ = 0;
    rate_window_count_ = 0;
    rate_hz_.reset();
  }

  // W08：只接收已绑定、已对齐的样本。按 generation + counter + stamp 幂等：
  // 时间或计数不前进的样本直接忽略，重复调用不会多计样本。
  void observe_preparation_sample(const AlignedSample & sample) override
  {
    if (sample.generation != generation_ || sample.positions.size() != joint_count_) {
      return;
    }
    if (last_ && (sample.stamp_ns <= last_->stamp_ns || sample.sample_counter <= last_->counter)) {
      return;
    }
    Seen seen;
    seen.stamp_ns = sample.stamp_ns;
    seen.counter = sample.sample_counter;
    seen.measured = sample.measured_wrench;
    seen.gravity = gravity_wrench(sample.positions);
    seen.arm_positions.reserve(arm_indices_.size());
    for (const auto index : arm_indices_) {
      seen.arm_positions.push_back(sample.positions[index]);
    }
    seen.received = SteadyClock::now();
    const std::optional<Seen> previous = std::move(last_);
    last_ = seen;
    // 实际进入后端的独立样本频率：按源时间每满 1 s 统计一次，只用于显示。
    if (rate_window_start_ns_ == 0) {
      rate_window_start_ns_ = seen.stamp_ns;
      rate_window_count_ = 0;
    } else {
      ++rate_window_count_;
      if (seen.stamp_ns - rate_window_start_ns_ >= kSecondNs) {
        rate_hz_ = static_cast<double>(rate_window_count_) * static_cast<double>(kSecondNs) /
          static_cast<double>(seen.stamp_ns - rate_window_start_ns_);
        rate_window_start_ns_ = seen.stamp_ns;
        rate_window_count_ = 0;
      }
    }
    if (previous) {
      if (seen.stamp_ns - previous->stamp_ns > kFreshNs) {
        interrupt("DATA_GAP");
      } else if (seen.counter - previous->counter >= kCounterJumpLimit) {
        interrupt("COUNTER_JUMP");
      }
    }
    if (capturing_) {
      update_capture(seen, previous);
    } else if (validating_) {
      update_validation(seen);
    }
  }

  // W04：传感器坐标系、传感器原点；净力 = 实测 − 当前姿态的工具重力和重力矩 − 本轮固定零偏。
  // W05：TCP 输出没有经过实测验证，工厂在配置了 tcp_frame 时拒绝构造，这里不产生 TCP 结果。
  std::optional<CompensatedWrench> evaluate(const AlignedSample & sample) override
  {
    std::string reason;
    if (!qualified(sample.generation, reason) || sample.positions.size() != joint_count_) {
      return std::nullopt;
    }
    const Wrench6 gravity = last_ && last_->stamp_ns == sample.stamp_ns &&
      last_->counter == sample.sample_counter && sample.generation == generation_ &&
      std::equal(last_->arm_positions.begin(), last_->arm_positions.end(), arm_indices_.begin(),
        [&sample](double q, std::size_t index) {return q == sample.positions[index];}) ?
      last_->gravity : gravity_wrench(sample.positions);
    CompensatedWrench result;
    result.stamp_ns = sample.stamp_ns;
    result.sample_counter = sample.sample_counter;
    result.generation = sample.generation;
    result.sensor_frame = sensor_frame_;
    result.sensor = compensate(sample.measured_wrench, gravity);
    net_wrench_ = result.sensor;
    return result;
  }

  bool request_bias_capture(std::string & reason, BiasCapture mode) override
  {
    if (generation_ == 0U) {
      reason = "SESSION_NOT_ACTIVE";
    } else if (!last_) {
      reason = "NO_FRESH_DATA";
    } else if (SteadyClock::now() - last_->received > kRequestFreshFor) {
      reason = "STALE_DATA";
    } else if (mode == BiasCapture::OnlineRefresh && (!online_bias_policy_ || !bias_)) {
      reason = "ONLINE_REFRESH_REQUIRES_STARTUP_BIAS";
    } else if (bias_ && mode != BiasCapture::OnlineRefresh) {
      reason = "BIAS_ALREADY_FROZEN_FOR_SESSION";
    } else if (capturing_) {
      reason = "CAPTURE_IN_PROGRESS";
    } else if (validating_) {
      reason = "VALIDATION_IN_PROGRESS";
    } else if (!records_writable()) {
      // 记录存不下来的零偏不算数（见 update_capture）。先查，免得静止采完 5 s 才发现白采。
      reason = "RECORDS_DIRECTORY_NOT_WRITABLE";
    } else {
      capture_ = {};
      capture_.requested_stamp_ns = last_->stamp_ns;
      capture_.quick = mode == BiasCapture::StartupQuick && !online_bias_policy_;
      capture_.refresh = mode == BiasCapture::OnlineRefresh;
      capturing_ = true;
      capture_result_ = "IN_PROGRESS";
      reason.clear();
      return true;
    }
    return false;
  }

  void cancel_bias_refresh() override
  {
    if (capturing_ && capture_.refresh) {
      reject_capture("NO_CONTACT_PERMISSION_LOST");
    }
  }

  bool request_validation(std::string & reason) override
  {
    if (!bias_ || !last_ || SteadyClock::now() - last_->received > kRequestFreshFor) {
      reason = "NO_FRESH_BIASED_DATA";
      return false;
    }
    if (capturing_ || validating_) {
      reason = capturing_ ? "CAPTURE_IN_PROGRESS" : "VALIDATION_IN_PROGRESS";
      return false;
    }
    // 验证姿态的重力方向必须与取零偏时明显不同，否则质量和质心的误差显不出来。
    const double difference = std::sqrt(
      std::pow(bias_gravity_force_[0] - last_->gravity[0], 2) +
      std::pow(bias_gravity_force_[1] - last_->gravity[1], 2) +
      std::pow(bias_gravity_force_[2] - last_->gravity[2], 2));
    const double pi = std::acos(-1.0);
    if (difference < weight_ * 2.0 * std::sin(kValidationMinAngleDeg / 2.0 * pi / 180.0)) {
      reason = "USE_A_DIFFERENT_GRAVITY_ORIENTATION";
      return false;
    }
    if (!records_writable()) {
      reason = "RECORDS_DIRECTORY_NOT_WRITABLE";
      return false;
    }
    validation_ = {};
    validation_.angle_deg = 2.0 * std::asin(std::min(1.0, difference / (2.0 * weight_))) * 180.0 / pi;
    validated_ = false;
    validating_ = true;
    validation_result_ = "IN_PROGRESS";
    reason.clear();
    return true;
  }

  std::vector<std::pair<std::string, std::string>> session_status() const override
  {
    std::string state = "NEEDS_NO_CONTACT_CONFIRMATION";
    if (capturing_) {
      state = "CAPTURING_BIAS";
    } else if (validating_) {
      state = "VALIDATING";
    } else if (bias_) {
      state = validated_ ? "BIAS_FROZEN_VALIDATED" : "BIAS_FROZEN";
    }
    // 采集/验证进行中时给出进度，现场不用干等到结束才知道有没有在采。
    const auto progress = [this](std::int64_t first_stamp_ns, std::size_t samples, std::int64_t needed_ns) {
        const double elapsed = samples == 0U || !last_ ? 0.0 :
          static_cast<double>(last_->stamp_ns - first_stamp_ns) / static_cast<double>(kSecondNs);
        return "IN_PROGRESS " + tenths(elapsed) + "/" +
               tenths(static_cast<double>(needed_ns) / static_cast<double>(kSecondNs)) + " s samples=" +
               std::to_string(samples);
      };
    const bool fresh = last_ && SteadyClock::now() - last_->received <= kRequestFreshFor;
    std::string qualification;
    const bool current = fresh && qualified(generation_, qualification);
    const auto * net = current && net_wrench_ ? net_wrench_->data() : nullptr;
    // Static readings can be inspected after bias capture without moving to a
    // validation pose. These diagnostic values never qualify a motion input.
    const bool preview_valid = fresh && bias_.has_value();
    const Wrench6 preview = preview_valid ? compensate(last_->measured, last_->gravity) : Wrench6{};
    return {
      {"session_state", state},
      {"release_level", calibration_.release_level},
      {"sensor_serial", calibration_.sensor_serial},
      {"tool_mass_kg", brief(calibration_.mass_kg)},
      {"sample_rate_hz", fresh && rate_hz_ ? tenths(*rate_hz_) : "unavailable"},
      {"bias_N_Nm", bias_ ? list(bias_->data(), 6U, brief) : "unavailable"},
      // 零偏在本会话内固定不更新；已经用了多久，供现场判断温漂影响。
      {"bias_age_s", bias_ && last_ ?
        tenths(static_cast<double>(last_->stamp_ns - bias_stamp_ns_) / static_cast<double>(kSecondNs)) :
        "unavailable"},
      {"bias_generation", std::to_string(bias_generation_)},
      {"bias_source", bias_ ? bias_source_ : "none"},
      {"bias_stamp_ns", bias_ ? std::to_string(bias_stamp_ns_) : "unavailable"},
      {"bias_validity", !bias_ ? "unavailable" :
        (online_bias_policy_ && (!last_ || !detail::bias_is_current(
          last_->stamp_ns - bias_stamp_ns_)) ? "expired" : "current")},
      {"bias_capture", capturing_ ?
        (capture_.quick ? "IN_PROGRESS samples=" + std::to_string(capture_.count) + "/5" :
        progress(capture_.first_stamp_ns, capture_.count,
          capture_.refresh ? detail::kOnlineCaptureNs : kCaptureNs)) : capture_result_},
      {"last_bias_drop", last_bias_drop_},
      {"bias_drop_count", std::to_string(bias_drop_count_)},
      {"bias_retention", retain_bias_ ? "until_replaced" : "stream_session"},
      {"restored_bias_record_id", restored_record_id_},
      {"last_input_interruption", last_interruption_},
      {"validation", validating_ ?
        progress(validation_.first_stamp_ns, validation_.force_norms.size(), kValidationNs) +
        " gravity_angle_deg=" + tenths(validation_.angle_deg) : validation_result_},
      {"preview_valid", preview_valid ? "true" : "false"},
      {"preview_for_motion", "false"},
      {"preview_mode", "static_gravity_and_session_bias"},
      {"preview_source_stamp_ns", preview_valid ? std::to_string(last_->stamp_ns) : "unavailable"},
      {"preview_sample_counter", preview_valid ? std::to_string(last_->counter) : "unavailable"},
      {"preview_force_vector_N", preview_valid ? "[" + list(preview.data(), 3U, brief) + "]" : "unavailable"},
      {"preview_torque_vector_Nm", preview_valid ? "[" + list(preview.data() + 3, 3U, brief) + "]" : "unavailable"},
      {"net_force_vector_N", net ? "[" + list(net, 3U, signed_component) + "]" : "unavailable"},
      {"net_torque_vector_Nm", net ? "[" + list(net + 3, 3U, signed_component) + "]" : "unavailable"},
      {"net_force_norm_N", net ? brief(norm3(net)) : "unavailable"},
      {"net_torque_norm_Nm", net ? brief(norm3(net + 3)) : "unavailable"}};
  }

private:
  Wrench6 compensate(const Wrench6 & measured, const Wrench6 & gravity) const
  {
    Wrench6 result{};
    for (std::size_t axis = 0; axis < result.size(); ++axis) {
      result[axis] = measured[axis] - gravity[axis] - (*bias_)[axis];
    }
    return result;
  }

  struct Seen
  {
    std::int64_t stamp_ns{0};
    std::uint64_t counter{0};
    Wrench6 measured{};
    Wrench6 gravity{};
    std::vector<double> arm_positions;
    SteadyClock::time_point received{};
  };

  struct Capture
  {
    bool quick{false};
    bool refresh{false};
    std::int64_t requested_stamp_ns{0};
    std::int64_t first_stamp_ns{0};
    std::size_t count{0};
    Wrench6 origin{};        // 第一帧读数；累加相对它的偏差，避免大数相减
    Wrench6 sum{};
    Wrench6 sum_squares{};
    Wrench6 sum_residual{};  // 实测 − 重力
    Vector3 first_gravity_force{};
    std::vector<double> position_min;
    std::vector<double> position_max;
  };

  struct Validation
  {
    double angle_deg{0.0};
    std::int64_t first_stamp_ns{0};
    std::int64_t last_stamp_ns{0};
    std::vector<double> first_positions;
    std::vector<double> force_norms;
    std::vector<double> torque_norms;
  };

  Wrench6 gravity_wrench(const std::vector<double> & positions) const
  {
    const Vector3 down = chain_.down(positions);
    const Vector3 force{weight_ * down[0], weight_ * down[1], weight_ * down[2]};
    const Vector3 & c = calibration_.center_of_mass_m;
    return {force[0], force[1], force[2],
      c[1] * force[2] - c[2] * force[1], c[2] * force[0] - c[0] * force[2],
      c[0] * force[1] - c[1] * force[0]};
  }

  // Interrupt preparation and transient output; retained calibration bias is unchanged.
  void interrupt(const std::string & why)
  {
    last_interruption_ = why;
    net_wrench_.reset();
    if (capturing_) {
      capturing_ = false;
      capture_result_ = "REJECTED:" + why;
    }
    if (validating_) {
      validating_ = false;
      validation_result_ = "INTERRUPTED:" + why;
    }
    if (bias_ && !retain_bias_) {
      bias_.reset();
      validated_ = false;
      last_bias_drop_ = why;
      ++bias_drop_count_;
      net_wrench_.reset();
    }
  }

  void reject_capture(const std::string & why)
  {
    capturing_ = false;
    capture_result_ = "REJECTED:" + why;
  }

  void update_capture(const Seen & seen, const std::optional<Seen> & previous)
  {
    if (previous && seen.stamp_ns - previous->stamp_ns > kSampleGapNs) {
      return reject_capture("CAPTURE_GAP");
    }
    if (seen.stamp_ns - capture_.requested_stamp_ns > kCaptureTimeoutNs) {
      return reject_capture("CAPTURE_TIMEOUT");
    }
    Capture & c = capture_;
    if (c.count == 0U) {
      c.first_stamp_ns = seen.stamp_ns;
      c.origin = seen.measured;
      if (c.refresh) {
        for (std::size_t i = 0; i < 6U; ++i) {c.origin[i] -= seen.gravity[i];}
      }
      c.first_gravity_force = {seen.gravity[0], seen.gravity[1], seen.gravity[2]};
      c.position_min = seen.arm_positions;
      c.position_max = seen.arm_positions;
    }
    for (std::size_t joint = 0; joint < seen.arm_positions.size(); ++joint) {
      c.position_min[joint] = std::min(c.position_min[joint], seen.arm_positions[joint]);
      c.position_max[joint] = std::max(c.position_max[joint], seen.arm_positions[joint]);
      if (c.position_max[joint] - c.position_min[joint] > kPoseRangeRad) {
        return reject_capture("ARM_MOVED");
      }
    }
    for (std::size_t axis = 0; axis < 6U; ++axis) {
      const double residual = seen.measured[axis] - seen.gravity[axis];
      const double delta = (c.refresh ? residual : seen.measured[axis]) - c.origin[axis];
      c.sum[axis] += delta;
      c.sum_squares[axis] += delta * delta;
      c.sum_residual[axis] += residual;
    }
    ++c.count;
    constexpr std::size_t quick_samples = 5;
    const auto duration_ns = c.refresh ? detail::kOnlineCaptureNs : kCaptureNs;
    if (c.quick ? c.count < quick_samples : seen.stamp_ns - c.first_stamp_ns < duration_ns) {
      return;
    }
    if (!c.quick && c.count < kCaptureMinSamples) {
      return reject_capture("INSUFFICIENT_SAMPLES");
    }
    const double n = static_cast<double>(c.count);
    Wrench6 deviation{};
    Wrench6 bias{};
    for (std::size_t axis = 0; axis < 6U; ++axis) {
      const double mean = c.sum[axis] / n;
      deviation[axis] = std::sqrt(std::max(0.0, c.sum_squares[axis] / n - mean * mean));
      bias[axis] = c.sum_residual[axis] / n;
    }
    const double force_std = *std::max_element(deviation.begin(), deviation.begin() + 3);
    const double torque_std = *std::max_element(deviation.begin() + 3, deviation.end());
    const std::string summary = "samples=" + std::to_string(c.count) + " force_std_max_N=" +
      brief(force_std) + " torque_std_max_Nm=" + brief(torque_std);
    const double force_limit = c.refresh ? 0.5 : kForceStdLimitN;
    const double torque_limit = c.refresh ? 0.05 : kTorqueStdLimitNm;
    const bool stable = force_std <= force_limit && torque_std <= torque_limit;
    if (!stable && !c.refresh) {
      capturing_ = false;
      capture_result_ = "REJECTED:UNSTABLE " + summary;
      return;
    }
    // 没有存下记录就不算数：现场确认过的零偏必须能追溯。
    const auto age_ns = seen.stamp_ns - bias_stamp_ns_;
    Wrench6 change{};
    if (c.refresh) {
      for (std::size_t i = 0; i < 6U; ++i) {change[i] = bias[i] - (*bias_)[i];}
    }
    const bool accepted = stable && (!c.refresh || detail::bias_jump_allowed(change, age_ns));
    const std::string outcome = accepted ? "OK" : (stable ? "BIAS_JUMP" : "UNSTABLE");
    const std::string kind = c.refresh ? "online_bias_refresh" : "startup_bias";
    const std::string record =
      "{\"kind\":\"" + kind + "\",\"accepted\":" + (accepted ? "true" : "false") +
      ",\"outcome\":\"" + outcome +
      "\",\"checks\":{\"no_contact\":true," +
      "\"no_payload\":true,\"assembly_unchanged\":true,\"preheated\":true}," + record_identity() +
      ",\"first_stamp_ns\":" + std::to_string(c.first_stamp_ns) +
      ",\"last_stamp_ns\":" + std::to_string(seen.stamp_ns) +
      ",\"last_sample_counter\":" + std::to_string(seen.counter) +
      ",\"samples\":" + std::to_string(c.count) +
      ",\"bias\":[" + list(bias.data(), 6U, number) + "]" +
      ",\"previous_bias\":" + (bias_ ? "[" + list(bias_->data(), 6U, number) + "]" : "null") +
      ",\"delta\":[" + list(change.data(), 6U, number) + "]" +
      ",\"previous_bias_age_ns\":" + (bias_ ? std::to_string(age_ns) : "null") +
      ",\"std\":[" + list(deviation.data(), 6U, number) + "]" +
      ",\"gravity_force_at_capture\":[" + list(c.first_gravity_force.data(), 3U, number) + "]" +
      ",\"arm_positions\":[" + list(seen.arm_positions.data(), seen.arm_positions.size(), number) + "]}";
    if (!save_record(kind, record)) {
      return reject_capture("RECORD_NOT_SAVED");
    }
    if (!accepted) {
      return reject_capture(outcome);
    }
    bias_ = bias;
    bias_source_ = c.refresh ? "online_refresh" : "startup";
    ++bias_generation_;
    bias_stamp_ns_ = seen.stamp_ns;
    bias_gravity_force_ = c.first_gravity_force;
    capturing_ = false;
    capture_result_ = "OK " + summary;
    last_bias_drop_ = "none";
  }

  void update_validation(const Seen & seen)
  {
    Validation & v = validation_;
    if (!v.force_norms.empty()) {
      const char * interrupted = nullptr;
      if (seen.stamp_ns - v.last_stamp_ns > kSampleGapNs) {
        interrupted = "DATA_GAP";
      } else {
        for (std::size_t joint = 0; joint < seen.arm_positions.size(); ++joint) {
          if (std::abs(seen.arm_positions[joint] - v.first_positions[joint]) > kPoseRangeRad) {
            interrupted = "ARM_MOVED";
          }
        }
      }
      if (interrupted == nullptr && v.force_norms.size() >= kValidationMaxSamples) {
        interrupted = "TOO_MANY_SAMPLES";
      }
      if (interrupted != nullptr) {
        validating_ = false;
        validation_result_ = std::string("INTERRUPTED:") + interrupted;
        return;
      }
    } else {
      v.first_stamp_ns = seen.stamp_ns;
      v.first_positions = seen.arm_positions;
    }
    Wrench6 net{};
    for (std::size_t axis = 0; axis < 6U; ++axis) {
      net[axis] = seen.measured[axis] - seen.gravity[axis] - (*bias_)[axis];
    }
    v.force_norms.push_back(norm3(net.data()));
    v.torque_norms.push_back(norm3(net.data() + 3));
    v.last_stamp_ns = seen.stamp_ns;
    if (seen.stamp_ns - v.first_stamp_ns < kValidationNs) {
      return;
    }
    const std::size_t samples = v.force_norms.size();
    const double force_rms = root_mean_square(v.force_norms);
    const double torque_rms = root_mean_square(v.torque_norms);
    const double force_p99 = percentile(v.force_norms, 0.99);
    const double torque_p99 = percentile(v.torque_norms, 0.99);
    bool passed = samples >= kValidationMinSamples && force_rms <= kValidationForceRmsLimitN &&
      force_p99 < kValidationForceP99LimitN;
    std::string outcome = passed ? "PASSED" : "FAILED";
    const std::string record = std::string("{\"kind\":\"independent_validation\",\"accepted\":false,") +
      "\"passed\":" + (passed ? "true" : "false") + "," + record_identity() +
      ",\"samples\":" + std::to_string(samples) + ",\"force_rms_N\":" + number(force_rms) +
      ",\"force_p99_N\":" + number(force_p99) + ",\"torque_rms_Nm\":" + number(torque_rms) +
      ",\"torque_p99_Nm\":" + number(torque_p99) + ",\"gravity_angle_deg\":" + number(v.angle_deg) +
      ",\"bias\":[" + list(bias_->data(), 6U, number) + "]}";
    if (!save_record("independent_validation", record)) {
      passed = false;
      outcome = "RECORD_NOT_SAVED";
    }
    validated_ = passed;
    validating_ = false;
    // 力矩只报告、不参与判定；夹角用来判断这次验证对质量误差有多敏感。
    validation_result_ = outcome + " samples=" + std::to_string(samples) + " force_rms_N=" +
      brief(force_rms) + " force_p99_N=" + brief(force_p99) + " torque_rms_Nm=" + brief(torque_rms) +
      " torque_p99_Nm=" + brief(torque_p99) + " gravity_angle_deg=" + brief(v.angle_deg);
  }

  std::string record_identity() const
  {
    return "\"sensor_name\":\"" + sensor_name_ + "\",\"sensor_frame\":\"" + sensor_frame_ +
           "\",\"generation\":" + std::to_string(generation_) + ",\"model_id\":\"" + identity_.model_id +
           "\",\"calibration_id\":\"" + identity_.calibration_id + "\",\"payload_id\":\"" +
           identity_.payload_id + "\",\"release_level\":\"" + calibration_.release_level + "\"";
  }

  // 记录目录现在能不能写：建目录、写一个探针文件再删掉（只删自己刚建的这一个）。
  bool records_writable() const
  {
    try {
      const std::filesystem::path directory(records_directory_);
      std::filesystem::create_directories(directory);
      const auto probe = directory / (".write_probe_" + sensor_name_);
      {
        std::ofstream stream(probe, std::ios::binary | std::ios::trunc);
        stream << '\n';
        stream.flush();
        if (!stream.good()) {
          return false;
        }
      }
      std::error_code ignored;
      std::filesystem::remove(probe, ignored);
      return true;
    } catch (const std::exception &) {
      return false;
    }
  }

  bool save_record(const std::string & kind, const std::string & json) const
  {
    try {
      const auto unix_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
      const std::filesystem::path directory(records_directory_);
      std::filesystem::create_directories(directory);
      const auto path = directory / (std::to_string(unix_ns) + "_" + sensor_name_ + "_" + kind + ".json");
      std::ofstream stream(path, std::ios::binary | std::ios::trunc);
      stream << json << '\n';
      stream.flush();
      return stream.good();
    } catch (const std::exception &) {
      return false;
    }
  }

  // 静态部分（构造后不变）
  CompensationIdentity identity_;
  detail::SensorChain chain_;
  std::vector<std::size_t> arm_indices_;
  Calibration calibration_;
  double weight_;
  std::string sensor_name_;
  std::string sensor_frame_;
  std::size_t joint_count_;
  std::string records_directory_;
  bool require_independent_validation_{false};
  bool retain_bias_{false};
  bool online_bias_policy_{false};
  std::uint64_t bias_generation_{0};
  std::string bias_source_{"none"};
  std::string restored_record_id_{"none"};
  std::string last_interruption_{"none"};
  // Stream state and accepted bias have separate lifetimes.
  std::uint64_t generation_{0};
  std::optional<Seen> last_;
  bool capturing_{false};
  bool validating_{false};
  bool validated_{false};
  std::optional<Wrench6> bias_;
  std::int64_t bias_stamp_ns_{0};
  Vector3 bias_gravity_force_{};
  Capture capture_;
  Validation validation_;
  std::string capture_result_{"none"};
  std::string validation_result_{"none"};
  std::string last_bias_drop_{"none"};
  std::optional<Wrench6> net_wrench_;
  std::int64_t rate_window_start_ns_{0};
  std::size_t rate_window_count_{0};
  std::optional<double> rate_hz_;
  // 进程内累计（不随会话清零）：已冻结的零偏被作废的次数。
  std::size_t bias_drop_count_{0};
};

bool is_sha256(const std::string & text)
{
  return text.size() == 64U && std::all_of(text.begin(), text.end(), [](char c) {
    return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f');
  });
}

// 标识符会写进记录文件名和 JSON，只允许不需要转义的字符。
bool is_plain_identifier(const std::string & text)
{
  return !text.empty() && text.size() <= 128U && std::all_of(text.begin(), text.end(), [](char c) {
    return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
           c == '_' || c == '-' || c == '.';
  });
}

}  // namespace

// W01（静态部分）：读取并核对模型、标定和负载；身份取内容哈希。任何一项不成立都返回空指针。
// 构造成功只说明静态资源自洽，本轮零偏仍要经现场确认后采集。
std::unique_ptr<CompensationBackend> create_backend(
  const BackendConfiguration & configuration, std::string & reason)
{
  const auto reject = [&reason](const std::string & code) {
    reason = code;
    return std::unique_ptr<CompensationBackend>();
  };
  try {
    if (configuration.model_resource.empty()) {
      return reject("MODEL_RESOURCE_NOT_CONFIGURED");
    }
    if (configuration.calibration_resource.empty()) {
      return reject("CALIBRATION_RESOURCE_NOT_CONFIGURED");
    }
    if (configuration.payload_resource.empty()) {
      return reject("PAYLOAD_RESOURCE_NOT_CONFIGURED");
    }
    if (!is_plain_identifier(configuration.sensor_name) || !is_plain_identifier(configuration.sensor_frame) ||
        configuration.joint_names.empty()) {
      return reject("CONFIGURATION_INCOMPLETE");
    }
    if (!configuration.tcp_frame.empty()) {
      // W05 没有经过实测验证的传感器到 TCP 变换，宁可不构造也不给出未验证的 TCP 净力。
      return reject("TCP_OUTPUT_NOT_SUPPORTED");
    }

    std::string urdf;
    try {
      urdf = detail::read_file(configuration.model_resource);
    } catch (const std::exception &) {
      return reject("MODEL_RESOURCE_UNREADABLE");
    }
    std::string calibration_bytes;
    try {
      calibration_bytes = detail::read_file(configuration.calibration_resource);
    } catch (const std::exception &) {
      return reject("CALIBRATION_RESOURCE_UNREADABLE");
    }
    std::string payload_bytes;
    try {
      payload_bytes = detail::read_file(configuration.payload_resource);
    } catch (const std::exception &) {
      return reject("PAYLOAD_RESOURCE_UNREADABLE");
    }

    Calibration calibration;
    std::string expected_model;
    try {
      const detail::Json json = detail::parse_json(calibration_bytes);
      if (json.at("sensor_frame").as_string("sensor_frame") != configuration.sensor_frame) {
        return reject("CALIBRATION_SENSOR_MISMATCH");
      }
      if (const auto * name = json.find("sensor_name")) {
        if (name->as_string("sensor_name") != configuration.sensor_name) {
          return reject("CALIBRATION_SENSOR_MISMATCH");
        }
      }
      calibration.sensor_serial = json.at("sensor_serial").as_string("sensor_serial");
      calibration.mass_kg = json.at("mass_kg").as_number("mass_kg");
      calibration.center_of_mass_m = json.at("center_of_mass_sensor_m").as_vector3("center_of_mass_sensor_m");
      expected_model = json.at("runtime_urdf_sha256").as_string("runtime_urdf_sha256");
      calibration.formal = json.at("fit_approved").as_bool("fit_approved");
      const double com_norm = norm3(calibration.center_of_mass_m.data());
      if (!is_plain_identifier(calibration.sensor_serial) || !is_sha256(expected_model) ||
          !(calibration.mass_kg > 0.0) || calibration.mass_kg > kMaxToolMassKg ||
          com_norm > kMaxCenterOfMassM) {
        return reject("CALIBRATION_INVALID: value out of range");
      }
      // 放行级别由标定内容决定，不由运行参数决定：
      // 拟合已批准为正式级；否则必须带有通过自身门槛的留出验证，按联调级放行。
      bool engineering = false;
      if (const auto * validation = json.find("engineering_validation")) {
        for (const char * key : {"force_N", "torque_Nm"}) {
          const double limit = validation->at("limits").at(key).as_number("limits");
          const double measured = validation->at("holdout_rms").at(key).as_number("holdout_rms");
          if (!(measured >= 0.0 && measured <= limit)) {
            return reject("ENGINEERING_VALIDATION_FAILED");
          }
        }
        engineering = true;
      }
      if (!calibration.formal && !engineering) {
        return reject("CALIBRATION_NOT_RELEASED");
      }
      calibration.release_level = calibration.formal ? "formal" : "engineering_trial";
    } catch (const std::exception & error) {
      return reject(std::string("CALIBRATION_INVALID: ") + error.what());
    }

    const std::string model_hash = detail::model_digest(urdf);
    if (model_hash != expected_model) {
      return reject("MODEL_HASH_MISMATCH");
    }

    std::string payload_name;
    try {
      const detail::Json json = detail::parse_json(payload_bytes);
      payload_name = json.at("payload_id").as_string("payload_id");
      if (!is_plain_identifier(payload_name)) {
        return reject("PAYLOAD_INVALID: payload_id");
      }
      // 已测节点只做过空载（工具自重）补偿；带负载的重力模型没有验证过，不接受。
      if (json.at("mass_kg").as_number("mass_kg") != 0.0) {
        return reject("PAYLOAD_NOT_SUPPORTED");
      }
    } catch (const std::exception & error) {
      return reject(std::string("PAYLOAD_INVALID: ") + error.what());
    }

    std::unique_ptr<detail::SensorChain> chain;
    try {
      chain = std::make_unique<detail::SensorChain>(
        detail::parse_urdf_joints(urdf), configuration.sensor_frame, configuration.joint_names);
    } catch (const std::exception & error) {
      return reject(std::string("MODEL_INVALID: ") + error.what());
    }

    CompensationIdentity identity;
    identity.model_id = "urdf-sha256:" + model_hash;
    identity.calibration_id = "sha256:" + detail::sha256_hex(calibration_bytes);
    identity.payload_id = payload_name + "@sha256:" + detail::sha256_hex(payload_bytes);
    const auto records =
      (std::filesystem::absolute(std::filesystem::path(configuration.calibration_resource)).parent_path() /
      "records").string();
    reason.clear();
    return std::make_unique<StaticGravityBackend>(
      std::move(identity), std::move(*chain), calibration, configuration, records);
  } catch (const std::exception & error) {
    return reject(std::string("BACKEND_CONSTRUCTION_FAILED: ") + error.what());
  } catch (...) {
    return reject("BACKEND_CONSTRUCTION_FAILED");
  }
}

// W02：采样契约。驱动的 ForceTorqueBroadcaster::update() 在同一次调用里读取一个样本，
// 用同一个周期时间 time 给 state（含计数）和 wrench 两条消息打戳（robot_driver d70ea957，
// ctrl_force_torque_broadcaster/src/force_torque_broadcaster.cpp）。因此同一个 broadcaster 发出的
// 两条消息，header.stamp 完全相等就是同一周期的同一个样本；这不是“时间接近”。
// 前提：配置里的 wrench_topic 和 state_topic 来自同一个 broadcaster 实例。
std::optional<BoundSample> bind_source_sample(
  const WrenchObservation & wrench, const std::vector<CounterObservation> & counters,
  std::string & reason)
{
  const CounterObservation * match = nullptr;
  for (const auto & counter : counters) {
    if (counter.generation != wrench.generation || counter.state_stamp_ns != wrench.stamp_ns) {
      continue;
    }
    if (match != nullptr) {
      reason = "SOURCE_BINDING_AMBIGUOUS";
      return std::nullopt;
    }
    match = &counter;
  }
  if (match == nullptr) {
    reason = kReasonCounterNotYetArrived;
    return std::nullopt;
  }
  // 本会话的计数只增不减：更早的观测不能比它大，更晚的不能比它小。否则是计数复位或回绕，
  // 分不清新旧样本，不绑定（框架另有计数下降须重新激活的门禁）。
  for (const auto & counter : counters) {
    if (counter.generation != wrench.generation) {
      continue;
    }
    if ((counter.state_stamp_ns < match->state_stamp_ns && counter.counter > match->counter) ||
        (counter.state_stamp_ns > match->state_stamp_ns && counter.counter < match->counter)) {
      reason = "COUNTER_NOT_MONOTONIC";
      return std::nullopt;
    }
  }
  // 这个计数第一次出现在哪个周期：往前找到最近一个计数不同的观测，取它之后第一条同计数观测。
  // 历史里找不到计数不同的前一条（刚激活，或样本被保持得比历史还久）就不知道样本有多旧，不绑定。
  const CounterObservation * previous = nullptr;
  for (const auto & counter : counters) {
    if (counter.generation == wrench.generation && counter.state_stamp_ns < match->state_stamp_ns &&
        counter.counter != match->counter &&
        (previous == nullptr || counter.state_stamp_ns > previous->state_stamp_ns)) {
      previous = &counter;
    }
  }
  if (previous == nullptr) {
    reason = kReasonFirstAppearanceUnknown;
    return std::nullopt;
  }
  std::int64_t first_seen = match->state_stamp_ns;
  for (const auto & counter : counters) {
    if (counter.generation == wrench.generation && counter.counter == match->counter &&
        counter.state_stamp_ns > previous->state_stamp_ns && counter.state_stamp_ns < first_seen) {
      first_seen = counter.state_stamp_ns;
    }
  }
  reason.clear();
  return BoundSample{wrench, match->counter, first_seen};
}

// W03：把实际关节反馈对齐到力样本第一次出现的周期时刻（保持样本不按重发时刻对齐）。
// 同时间戳的反馈直接使用；否则取前后各一帧线性插值，两帧间隔不得超过 kMaxJointBracketNs。
// 力样本比最新反馈还新时不外推，等下一帧反馈到达后再处理。
// 输出的 stamp_ns 仍是这条力消息自己的时间戳，和框架的来源核对、输出消息头一致。
// 关节都是有限位的转动关节或移动关节，位置连续，不做跨圈处理。
std::optional<AlignedSample> align_actual_joints(
  const BoundSample & sample, const std::vector<ActualJointObservation> & joints,
  const std::vector<std::string> & required_names, std::string & reason)
{
  const std::int64_t target = sample.first_seen_stamp_ns;
  if (target <= 0 || target > sample.source.stamp_ns) {
    reason = "SOURCE_SAMPLE_TIME_INVALID";
    return std::nullopt;
  }
  const ActualJointObservation * before = nullptr;
  const ActualJointObservation * after = nullptr;
  for (const auto & joint : joints) {
    if (joint.generation != sample.source.generation) {
      continue;
    }
    if (joint.stamp_ns <= target && (before == nullptr || joint.stamp_ns > before->stamp_ns)) {
      before = &joint;
    }
    if (joint.stamp_ns >= target && (after == nullptr || joint.stamp_ns < after->stamp_ns)) {
      after = &joint;
    }
  }
  if (after == nullptr) {
    reason = before == nullptr ? "JOINT_HISTORY_EMPTY" : kReasonJointFeedbackNotYetArrived;
    return std::nullopt;
  }
  if (before == nullptr) {
    reason = "JOINT_HISTORY_STARTS_AFTER_SOURCE_TIME";
    return std::nullopt;
  }
  if (after->stamp_ns - before->stamp_ns > kMaxJointBracketNs) {
    reason = "JOINT_FEEDBACK_GAP_TOO_WIDE";
    return std::nullopt;
  }
  const double fraction = after->stamp_ns == before->stamp_ns ? 0.0 :
    static_cast<double>(target - before->stamp_ns) / static_cast<double>(after->stamp_ns - before->stamp_ns);
  AlignedSample aligned;
  aligned.stamp_ns = sample.source.stamp_ns;
  aligned.sample_counter = sample.sample_counter;
  aligned.generation = sample.source.generation;
  aligned.measured_wrench = sample.source.measured_wrench;
  bool velocities = true;
  for (const auto & name : required_names) {
    const auto index_in = [&name](const ActualJointObservation & joint) -> std::optional<std::size_t> {
      const auto found = std::find(joint.names.begin(), joint.names.end(), name);
      if (found == joint.names.end()) {
        return std::nullopt;
      }
      const auto index = static_cast<std::size_t>(std::distance(joint.names.begin(), found));
      return index < joint.positions.size() ? std::optional<std::size_t>(index) : std::nullopt;
    };
    const auto first = index_in(*before);
    const auto second = index_in(*after);
    if (!first || !second) {
      reason = "JOINT_NAME_MISSING";
      return std::nullopt;
    }
    aligned.positions.push_back(
      before->positions[*first] + fraction * (after->positions[*second] - before->positions[*first]));
    if (velocities && *first < before->velocities.size() && *second < after->velocities.size()) {
      aligned.velocities.push_back(
        before->velocities[*first] + fraction * (after->velocities[*second] - before->velocities[*first]));
    } else {
      velocities = false;
    }
  }
  if (!velocities) {
    aligned.velocities.clear();  // 静态重力补偿不需要速度；缺任何一轴就整体不提供，不补零
  }
  reason.clear();
  return aligned;
}

}  // namespace integ_wrench_compensation
