#include "integ_wrench_compensation/node.hpp"

#include <algorithm>
#include <cmath>
#include <exception>

namespace integ_wrench_compensation
{
namespace
{
bool finite(const std::array<double, 6> & values)
{
  return std::all_of(values.begin(), values.end(), [](double value) { return std::isfinite(value); });
}

geometry_msgs::msg::Wrench wrench_message(const std::array<double, 6> & values)
{
  geometry_msgs::msg::Wrench result;
  result.force.x = values[0]; result.force.y = values[1]; result.force.z = values[2];
  result.torque.x = values[3]; result.torque.y = values[4]; result.torque.z = values[5];
  return result;
}
}  // namespace

void WrenchCompensationNode::process_channel(Channel & channel)
{
  // 功能接入后（2026-12-02）：每个回调和诊断计时器都会进到这里，而传感器约 500 Hz 出新样本、
  // 关节反馈更慢，所以多数时候“这一拍没有新样本可处理”：计数重复、样本已发布过、同周期的计数
  // 或该时刻的关节反馈还没到。这些不是故障。最近一次有实质结果的处理还在输入时效内时，
  // 保留它的结论，诊断才不会在“已发布”和“等待”之间来回跳；超过时效仍没有实质结果，才报等待原因。
  const auto steady_now = std::chrono::steady_clock::now();
  const bool settled = channel.settled_at != SteadyTime{} && steady_now - channel.settled_at <= timeout_;
  const bool settled_valid = settled && channel.output_valid;
  const std::string settled_reason = channel.processing_reason;
  const auto no_new_sample = [&](const std::string & reason) {
    channel.output_valid = settled_valid;
    channel.processing_reason = settled ? settled_reason : reason;
  };
  channel.output_valid = false;
  if (observation_only_) {
    channel.processing_reason = "OBSERVATION_ONLY";
    return;
  }
  if (!active_ || !channel.measured || channel.counter_reset ||
      observation_status(channel.wrench) != "observed" ||
      observation_status(channel.state) != "observed" ||
      observation_status(joints_observation_) != "observed" || !channel.counter ||
      std::chrono::steady_clock::now() - channel.counter_changed > timeout_) {
    channel.processing_reason = "INPUT_GATE_CLOSED";
    channel.settled_at = {};
    return;
  }
  if (!channel.backend) {
    channel.processing_reason = "COMPENSATION_BACKEND_UNAVAILABLE";
    channel.settled_at = {};
    return;
  }
  try {
    std::string reason;
    const auto & w = channel.measured->wrench;
    const WrenchObservation observation{channel.wrench.stamp_ns, generation_,
      {w.force.x, w.force.y, w.force.z, w.torque.x, w.torque.y, w.torque.z}};
    // W02: separate ROS arrivals do not establish a physical sample association.
    const auto bound = bind_source_sample(observation, channel.counter_history, reason);
    if (!bound) {
      if (reason == kReasonCounterNotYetArrived || reason == kReasonFirstAppearanceUnknown) {
        no_new_sample(reason);
        return;
      }
      channel.processing_reason = reason.empty() ? "SOURCE_NOT_BOUND" : reason;
      return;
    }
    if (bound->source.stamp_ns != observation.stamp_ns || bound->source.generation != generation_ ||
        bound->source.measured_wrench != observation.measured_wrench) {
      channel.processing_reason = "SOURCE_BINDING_MISMATCH";
      return;
    }
    if (channel.published_counter &&
        (bound->sample_counter <= *channel.published_counter || observation.stamp_ns <= channel.published_stamp_ns)) {
      no_new_sample("SOURCE_ALREADY_PUBLISHED");
      return;
    }
    // W03: bounded actual-joint history is supplied; no latest-position fallback exists.
    const auto aligned = align_actual_joints(*bound, joint_history_, joint_names_, reason);
    if (!aligned) {
      if (reason == kReasonJointFeedbackNotYetArrived) { no_new_sample(reason); return; }
      channel.processing_reason = reason.empty() ? "STATE_NOT_ALIGNED" : reason;
      return;
    }
    if (aligned->stamp_ns != observation.stamp_ns || aligned->generation != generation_ ||
        aligned->sample_counter != bound->sample_counter || aligned->measured_wrench != observation.measured_wrench ||
        !finite(aligned->measured_wrench) ||
        aligned->positions.size() != joint_names_.size() ||
        (!aligned->velocities.empty() && aligned->velocities.size() != joint_names_.size()) ||
        !std::all_of(aligned->positions.begin(), aligned->positions.end(), [](double value) { return std::isfinite(value); }) ||
        !std::all_of(aligned->velocities.begin(), aligned->velocities.end(), [](double value) { return std::isfinite(value); })) {
      channel.processing_reason = "ALIGNED_SAMPLE_INVALID";
      return;
    }
    // W08: 初始化可接收已验证样本；重复回调/计时器不得增加样本计数。
    const bool already_prepared = channel.prepared_counter &&
      aligned->sample_counter == *channel.prepared_counter &&
      aligned->stamp_ns == channel.prepared_stamp_ns;
    if (!already_prepared) {
      if (channel.prepared_counter && aligned->sample_counter == *channel.prepared_counter &&
          aligned->stamp_ns > channel.prepared_stamp_ns) {
        // 计数没变、时间戳更新：驱动在新周期里重读了同一个传感器样本，已经观察过。
        no_new_sample("HELD_SAMPLE_ALREADY_OBSERVED");
        return;
      }
      if (channel.prepared_counter &&
          (aligned->sample_counter <= *channel.prepared_counter ||
           aligned->stamp_ns <= channel.prepared_stamp_ns)) {
        channel.processing_reason = "PREPARATION_SEQUENCE_INVALID";
        return;
      }
      channel.backend->observe_preparation_sample(*aligned);
      // 只在观察调用正常返回后记录；异常部分执行的幂等由后端W08保证。
      channel.prepared_stamp_ns = aligned->stamp_ns;
      channel.prepared_counter = aligned->sample_counter;
    }
    // W01: 初始化数据到达不代表无接触许可或补偿资格，资格失败仍禁止输出。
    reason.clear();
    if (!channel.backend->qualified(generation_, reason)) {
      channel.processing_reason = reason.empty() ? "BACKEND_NOT_QUALIFIED" : reason;
      channel.settled_at = steady_now;
      return;
    }
    const auto & identity = channel.backend->identity();
    if (identity.model_id.empty() || identity.calibration_id.empty() || identity.payload_id.empty()) {
      channel.processing_reason = "BACKEND_IDENTITY_INCOMPLETE";
      return;
    }
    // W04/W05: the implementation must compensate and, if requested, transform the result.
    const auto result = channel.backend->evaluate(*aligned);
    if (!result) { channel.processing_reason = "COMPENSATION_RESULT_UNAVAILABLE"; return; }
    // W06: no result can bypass provenance, freshness, finite-value and frame checks.
    if (!output_matches(channel, *aligned, *result) ||
        observation_status(channel.wrench) != "observed" ||
        observation_status(channel.state) != "observed" ||
        observation_status(joints_observation_) != "observed") {
      channel.processing_reason = "COMPENSATION_RESULT_INVALID";
      return;
    }
    Wrench sensor;
    sensor.header = channel.measured->header;
    sensor.header.frame_id = channel.sensor_frame;
    sensor.wrench = wrench_message(result->sensor);
    channel.output->publish(sensor);
    if (channel.tcp_output) {
      Wrench tcp;
      tcp.header = sensor.header;
      tcp.header.frame_id = channel.tcp_frame;
      tcp.wrench = wrench_message(*result->tcp);
      channel.tcp_output->publish(tcp);
    }
    channel.published_stamp_ns = aligned->stamp_ns;
    channel.published_counter = aligned->sample_counter;
    channel.output_valid = true;
    channel.processing_reason = "OUTPUT_PUBLISHED";
    channel.settled_at = steady_now;
  } catch (const std::exception &) {
    channel.processing_reason = "BACKEND_EXCEPTION";
    channel.settled_at = {};
  } catch (...) {
    channel.processing_reason = "BACKEND_EXCEPTION";
    channel.settled_at = {};
  }
}

bool WrenchCompensationNode::output_matches(
  const Channel & channel, const AlignedSample & sample, const CompensatedWrench & result) const
{
  if (result.stamp_ns != sample.stamp_ns || result.sample_counter != sample.sample_counter ||
      result.generation != generation_ || result.sensor_frame != channel.sensor_frame || !finite(result.sensor)) {
    return false;
  }
  if (channel.tcp_frame.empty()) { return !result.tcp && result.tcp_frame.empty(); }
  return result.tcp && result.tcp_frame == channel.tcp_frame && finite(*result.tcp);
}

}  // namespace integ_wrench_compensation
