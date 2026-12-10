#include "integ_wrench_compensation/node.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <set>
#include <stdexcept>

namespace integ_wrench_compensation
{

WrenchCompensationNode::WrenchCompensationNode(const rclcpp::NodeOptions & options)
: LifecycleNode("wrench_compensation", options)
{
  declare_parameter<std::vector<std::string>>("channels", std::vector<std::string>{});
  declare_parameter<bool>("observation_only", false);
  declare_parameter<bool>("la77_recorder.enabled", false);
  declare_parameter<std::string>("la77_recorder.dynamic_resource", "");
  declare_parameter<std::string>("la77_recorder.calibration_resource", "");
  declare_parameter<std::string>("la77_recorder.input_topic", "/la77/left/rt_feedback_1khz");
  declare_parameter<std::string>("la77_recorder.side", "left");
  declare_parameter<std::string>("la77_recorder.readiness_name", "la77_left_calibration");
  declare_parameter<bool>("la77_recorder.require_independent_validation", false);
  declare_parameter<bool>("la77_recorder.startup_no_contact_confirmed", false);
  declare_parameter<bool>("la77_recorder.retain_bias_on_stream_reset", false);
  declare_parameter<bool>("la77_recorder.online_bias_policy", false);
  declare_parameter<std::string>("la77_recorder.startup_bias_resource", "");
  declare_parameter<std::string>("la77_recorder.startup_bias_sha256", "");
  declare_parameter<std::vector<std::string>>("joint_names", std::vector<std::string>{});
  declare_parameter<std::string>("joint_state_topic", "");
  declare_parameter<double>("input_timeout_ms", 0.0);
  declare_parameter<std::int64_t>("queue_depth", 8);
  declare_parameter<std::int64_t>("diagnostic_period_ms", 250);
  parameter_guard_ = add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter> &) {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = !configured_;
    result.reason = configured_ ? "cleanup before changing configuration" : "";
    return result;
  });
}

void WrenchCompensationNode::read_config()
{
  const auto names = get_parameter("channels").as_string_array();
  observation_only_ = get_parameter("observation_only").as_bool();
  joint_names_ = get_parameter("joint_names").as_string_array();
  joint_topic_ = get_parameter("joint_state_topic").as_string();
  const auto depth = get_parameter("queue_depth").as_int();
  const auto period = get_parameter("diagnostic_period_ms").as_int();
  const auto timeout_ms = get_parameter("input_timeout_ms").as_double();
  if (
    names.empty() || names.size() > 2U ||
    std::set<std::string>(names.begin(), names.end()).size() != names.size()) {
    throw std::invalid_argument("configure one or two distinct channels");
  }
  if (!observation_only_ &&
      (joint_names_.empty() || joint_names_.size() > 64U || joint_topic_.empty())) {
    throw std::invalid_argument("explicit joint_state_topic and 1..64 joint_names required");
  }
  const std::set<std::string> joint_set(joint_names_.begin(), joint_names_.end());
  if (!observation_only_ &&
      (joint_set.size() != joint_names_.size() || joint_set.count("") != 0U)) {
    throw std::invalid_argument("joint_names must be nonempty and unique");
  }
  // Bounds limit this non-RT observer's memory/timer conversion, not robot motion.
  if (depth < 1 || depth > 1024 || period < 1 || period > 60000) {
    throw std::invalid_argument("queue_depth must be 1..1024 and diagnostic_period_ms 1..60000");
  }
  if (!std::isfinite(timeout_ms) || timeout_ms < 0.000001 || timeout_ms > 60000.0) {
    throw std::invalid_argument(
      "input_timeout_ms must be explicit, finite and in [0.000001,60000]");
  }
  queue_depth_ = static_cast<std::size_t>(depth);
  diagnostic_period_ = std::chrono::milliseconds(period);
  timeout_ = std::chrono::nanoseconds(static_cast<std::int64_t>(timeout_ms * 1000000.0));
  std::set<std::string> input_topics;
  if (!observation_only_) {
    input_topics.insert(get_node_topics_interface()->resolve_topic_name(joint_topic_));
  }
  for (const auto & name : names) {
    if (
      name.empty() || name.size() > 48U || !std::isalpha(static_cast<unsigned char>(name[0])) ||
      !std::all_of(name.begin(), name.end(), [](const unsigned char c) {
        return std::isalnum(c) || c == '_';
      })) {
      throw std::invalid_argument("channel names must be distinct identifiers of at most 48 chars");
    }
    Channel channel;
    channel.name = name;
    const auto parameter = [this, &name](const std::string & key, bool required = true) {
      const auto full_name = "channels." + name + "." + key;
      if (!has_parameter(full_name)) {
        declare_parameter<std::string>(full_name, "");
      }
      auto value = get_parameter(full_name).as_string();
      if (required && (value.empty() || value.find("TBD") != std::string::npos)) {
        throw std::invalid_argument("explicit parameter required: " + full_name);
      }
      return value;
    };
    channel.sensor_frame = parameter("sensor_frame");
    channel.tcp_frame = parameter("tcp_frame", false);
    channel.sensor_name = parameter("sensor_name");
    channel.counter_interface = parameter("counter_interface");
    channel.wrench_topic = parameter("wrench_topic");
    channel.state_topic = parameter("state_topic");
    const auto raw_parameter = "channels." + name + ".raw_value_interfaces";
    if (!has_parameter(raw_parameter)) {
      declare_parameter<std::vector<std::string>>(raw_parameter, std::vector<std::string>{});
    }
    channel.raw_value_interfaces = get_parameter(raw_parameter).as_string_array();
    if (!channel.raw_value_interfaces.empty()) {
      const std::set<std::string> raw_names(
        channel.raw_value_interfaces.begin(), channel.raw_value_interfaces.end());
      const auto prefix = channel.sensor_name + "/";
      if (channel.raw_value_interfaces.size() != 6U || raw_names.size() != 6U ||
          raw_names.count(channel.counter_interface) != 0U ||
          !std::all_of(raw_names.begin(), raw_names.end(), [&prefix](const std::string & value) {
            return value.rfind(prefix, 0) == 0 && value.size() > prefix.size() &&
              value.find('/', prefix.size()) == std::string::npos &&
              value.find("TBD") == std::string::npos &&
              std::none_of(value.begin(), value.end(), [](unsigned char c) { return std::isspace(c); });
          })) {
        throw std::invalid_argument(
          raw_parameter + " must contain six distinct component/interface names excluding counter");
      }
    }
    channel.backend_configuration.sensor_name = channel.sensor_name;
    channel.backend_configuration.sensor_frame = channel.sensor_frame;
    channel.backend_configuration.tcp_frame = channel.tcp_frame;
    channel.backend_configuration.joint_names = joint_names_;
    channel.backend_configuration.model_resource = parameter("model_resource", false);
    channel.backend_configuration.calibration_resource = parameter("calibration_resource", false);
    channel.backend_configuration.payload_resource = parameter("payload_resource", false);
    for (const auto & topic : {channel.wrench_topic, channel.state_topic}) {
      if (!input_topics.insert(get_node_topics_interface()->resolve_topic_name(topic)).second) {
        throw std::invalid_argument("input topics must resolve to distinct names");
      }
    }
    channels_.push_back(std::move(channel));
  }
  // Reject input/output feedback even when a remapping aliases their textual names.
  std::set<std::string> output_topics;
  output_topics.insert(get_node_topics_interface()->resolve_topic_name("~/diagnostics"));
  for (const auto & channel : channels_) {
    for (const auto & suffix : {"external_wrench", "external_wrench_tcp", "measured_wrench", "measured_state"}) {
      const auto topic = get_node_topics_interface()->resolve_topic_name(
        "~/channels/" + channel.name + "/" + suffix);
      if (!output_topics.insert(topic).second) {
        throw std::invalid_argument("output topics must resolve to distinct names");
      }
    }
  }
  for (const auto & topic : output_topics) {
    if (input_topics.count(topic) != 0U) {
      throw std::invalid_argument("input and output topics must not alias");
    }
  }
}

}  // namespace integ_wrench_compensation
