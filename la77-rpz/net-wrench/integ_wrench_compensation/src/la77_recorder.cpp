#include "la77_recorder.hpp"
#include "integ_wrench_compensation/detail/resources.hpp"
#include "integ_wrench_compensation/detail/online_bias_policy.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace integ_wrench_compensation
{
namespace
{
using namespace std::chrono_literals;
constexpr auto MaxAge = 100ms;
constexpr std::int64_t MaxAgeNs = 100000000;
constexpr std::int64_t MaxOutputAgeNs = 6000000;

double value(const control_msgs::msg::InterfaceValue & data, const std::string & key)
{
  if (data.interface_names.size() != data.values.size()) {return NAN;}
  const auto found = std::find(data.interface_names.begin(), data.interface_names.end(), key);
  if (found == data.interface_names.end()) {return NAN;}
  return data.values[static_cast<std::size_t>(found - data.interface_names.begin())];
}
}  // namespace

La77RecorderPath::La77RecorderPath(rclcpp_lifecycle::LifecycleNode & node)
: node_(node)
{
  const std::filesystem::path file = node_.get_parameter("la77_recorder.calibration_resource").as_string();
  input_ = node_.get_parameter("la77_recorder.input_topic").as_string();
  side_ = node_.get_parameter("la77_recorder.side").as_string();
  readiness_name_ = node_.get_parameter("la77_recorder.readiness_name").as_string();
  if (input_.empty() || readiness_name_.empty() || (side_ != "left" && side_ != "right")) {
    throw std::runtime_error("LA77 recorder requires an input topic, scope and left/right side");
  }
  const bool left = side_ == "left";
  const int ring = left ? 18 : 26;
  serial_ = left ? "2640142" : "2640145";
  slave_ = "ethercat_slave_" + std::to_string(ring);
  sensor_ = side_ + "_wrist_force_sensor";
  frame_ = side_ + "_ft_sensor_link";
  const auto cfg = detail::parse_json(detail::read_file(file.string()));
  if (cfg.at("sensor_serial").as_string("sensor_serial") != serial_ ||
    cfg.at("ring_position").as_number("ring_position") != ring)
  {
    throw std::runtime_error("wrong LA77 identity for this profile");
  }
  online_bias_policy_ = node_.get_parameter("la77_recorder.online_bias_policy").as_bool();
  BackendConfiguration configuration;
  configuration.online_bias_policy = online_bias_policy_;
  configuration.sensor_name = sensor_;
  configuration.sensor_frame = frame_;
  for (int i = 1; i <= 7; ++i) {
    configuration.joint_names.push_back(side_ + "_joint" + std::to_string(i));
  }
  configuration.require_independent_validation =
    node_.get_parameter("la77_recorder.require_independent_validation").as_bool();
  configuration.retain_bias_on_stream_reset = node_.get_parameter("la77_recorder.retain_bias_on_stream_reset").as_bool();
  configuration.startup_bias_resource = node_.get_parameter("la77_recorder.startup_bias_resource").as_string();
  configuration.startup_bias_sha256 = node_.get_parameter("la77_recorder.startup_bias_sha256").as_string();
  if (online_bias_policy_ &&
    (configuration.retain_bias_on_stream_reset || !configuration.startup_bias_resource.empty()))
  {
    throw std::runtime_error("ONLINE_BIAS_REQUIRES_FRESH_SESSION_CAPTURE");
  }
  configuration.calibration_resource = file.string();
  configuration.model_resource = (file.parent_path() / "approved.urdf").string();
  configuration.payload_resource = (file.parent_path() / "payload_none.json").string();
  std::string failure;
  backend_ = create_backend(configuration, failure);
  if (!backend_) {throw std::runtime_error(failure);}
  expected_hash_ = cfg.at("runtime_urdf_sha256").as_string("runtime_urdf_sha256");
  const auto dynamic_file = node_.get_parameter("la77_recorder.dynamic_resource").as_string();
  if (!dynamic_file.empty()) {
    const auto bytes = detail::read_file(dynamic_file);
    const auto dynamic_cfg = detail::parse_json(bytes);
    if (dynamic_cfg.at("calibration_sha256").as_string("calibration_sha256") !=
      detail::sha256_hex(detail::read_file(file.string()))) {
      throw std::runtime_error("DYNAMIC_CALIBRATION_ID_MISMATCH");
    }
    dynamics_ = std::make_unique<ToolDynamics>(detail::read_file(configuration.model_resource),
      bytes, frame_, cfg.at("mass_kg").as_number("mass_kg"),
      cfg.at("center_of_mass_sensor_m").as_vector3("center_of_mass_sensor_m"));
    motion_.position.resize(dynamics_->joint_names().size());
    motion_.velocity.resize(dynamics_->joint_names().size());
    if (dynamics_->feedback_acceleration()) {motion_.acceleration.resize(dynamics_->joint_names().size());}
  }
  output_ = node_.create_publisher<Wrench>(
    "~/channels/" + side_ + (dynamics_ ? "/external_wrench_dynamic_preview" : "/external_wrench"),
    rclcpp::SensorDataQoS().keep_last(32));
  diag_ = node_.create_publisher<diagnostic_msgs::msg::DiagnosticArray>("~/diagnostics", rclcpp::QoS(1));
  diag_->on_activate();
  source_sub_ = node_.create_subscription<State>(input_, rclcpp::SensorDataQoS().keep_last(32),
    [this](State::ConstSharedPtr m) {receive(*m);});
  model_sub_ = node_.create_subscription<std_msgs::msg::String>(
    "/robot_description", rclcpp::QoS(1).transient_local().reliable(),
    [this](std_msgs::msg::String::ConstSharedPtr m) {description(*m);});
  ready_sub_ = node_.create_subscription<robot_system_interfaces::msg::DomainReadiness>(
    "/rt/readiness", rclcpp::QoS(5).reliable(),
    [this](robot_system_interfaces::msg::DomainReadiness::ConstSharedPtr m) {ready(*m);});
  auto handle = [this](bool verify, Trigger::Response & result) {
      if (!ready_now() || !counter_ || Clock::now() - sample_at_ > MaxAge) {
        result.message = "NO_FRESH_QUALIFIED_RECORDER_DATA";
        return;
      }
      if (online_bias_policy_ && !stationary_now()) {
        result.message = "WAITING_FOR_STATIONARY_JOINTS";
        return;
      }
      if (dynamics_ && (!dynamic_result_.stationary || reason_ == "DYNAMIC_PRIMING")) {
        result.message="DYNAMIC_PREPARATION_REQUIRES_STATIONARY"; return;
      }
      result.success = verify ? backend_->request_validation(result.message) :
        backend_->request_bias_capture(result.message);
      if (result.success) {
        result.message = verify ? "VALIDATION_STARTED" : "STARTUP_BIAS_CAPTURE_STARTED";
      }
    };
  capture_service_ = node_.create_service<Trigger>("~/confirm_startup_bias",
    [handle](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
      handle(false, *response);
    });
  validate_service_ = node_.create_service<Trigger>("~/validate_net_wrench",
    [handle](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
      handle(true, *response);
    });
  if (online_bias_policy_) {
    using Permission = std_srvs::srv::SetBool;
    refresh_service_ = node_.create_service<Permission>("~/permit_bias_refresh",
      [this](const Permission::Request::SharedPtr request, Permission::Response::SharedPtr result) {
        expire_refresh_permission();
        if (!request->data) {
          revoke_refresh_permission();
          result->success = true;
          result->message = "REFRESH_PERMISSION_REVOKED";
          return;
        }
        if (!ready_now() || !counter_ || Clock::now() - sample_at_ > MaxAge) {
          result->message = "NO_FRESH_QUALIFIED_RECORDER_DATA";
          return;
        }
        refresh_permission_until_ = Clock::now() + 500ms;
        result->success = true;
        result->message = refresh_requested_ ? "REFRESH_ALREADY_REQUESTED" :
          "REFRESH_PERMISSION_GRANTED";
      });
  }
  watchdog_ = node_.create_wall_timer(10ms, [this] {
    expire_input();
    expire_refresh_permission();
  });
  diag_timer_ = node_.create_wall_timer(250ms, [this] {diagnostics();});
}

void La77RecorderPath::activate()
{
  active_ = true;
  startup_bias_pending_ = node_.get_parameter("la77_recorder.startup_no_contact_confirmed").as_bool();
  startup_bias_deadline_ = Clock::now() + 15s;
  output_->on_activate();
  clear("NEEDS_CONFIRMATION");
  sent_ = independent_ = duplicate_inputs_ = late_inputs_ = 0;
}

void La77RecorderPath::deactivate()
{
  active_ = false;
  startup_bias_pending_ = false;
  clear("INACTIVE");
  output_->on_deactivate();
}

void La77RecorderPath::clear(const char * reason)
{
  revoke_refresh_permission();
  stationary_from_stamp_ = 0;
  backend_->reset_session(++generation_);
  if (dynamics_) {dynamics_->reset();}
  counter_.reset();
  last_stamp_ = 0;
  has_net_ = false;
  reason_ = reason;
}

void La77RecorderPath::ready(const robot_system_interfaces::msg::DomainReadiness & msg)
{
  if (msg.readiness_name != readiness_name_) {return;}
  // Choosing JTC/Rolling does not change the sensor or its fixed calibration bias.
  const bool stationary_read = !msg.blockers.empty() && msg.errors.empty() &&
    std::all_of(msg.blockers.begin(), msg.blockers.end(), [](const auto & blocker) {
      return blocker == "not_enabled" || blocker == "controller_inactive";
    });
  const bool accepted = msg.readiness_name == readiness_name_ &&
    (msg.ready || stationary_read) && !msg.producer_instance_id.empty();
  const auto scope = accepted ? msg.producer_instance_id : std::string();
  if (scope != session_) {clear(accepted ? "NEEDS_CONFIRMATION" : "RUNTIME_NOT_READY");}
  session_ = scope;
  ready_at_ = Clock::now();
}

void La77RecorderPath::description(const std_msgs::msg::String & msg)
{
  model_ok_ = detail::model_digest(msg.data) == expected_hash_;
  if (!model_ok_) {clear("MODEL_MISMATCH");}
}

bool La77RecorderPath::ready_now() const
{
  return active_ && model_ok_ && !session_.empty() && Clock::now() - ready_at_ < 2s;
}

bool La77RecorderPath::stationary_now() const
{
  return stationary_from_stamp_ != 0 && last_stamp_ - stationary_from_stamp_ >= 1'000'000'000;
}

void La77RecorderPath::expire_refresh_permission()
{
  if (refresh_permission_until_ != Clock::time_point{} && Clock::now() >= refresh_permission_until_) {
    revoke_refresh_permission();
  }
}

void La77RecorderPath::revoke_refresh_permission()
{
  refresh_permission_until_ = {};
  refresh_requested_ = false;
  backend_->cancel_bias_refresh();
}

void La77RecorderPath::receive(const State & msg)
{
  if (!ready_now()) {return;}
  const auto stamp = rclcpp::Time(msg.header.stamp).nanoseconds();
  const auto age = node_.now().nanoseconds() - stamp;
  if (msg.joint_names.size() != msg.interface_values.size() || age < 0 || age > MaxAgeNs) {
    clear("INVALID_OR_STALE_SOURCE");
    return;
  }
  if (last_stamp_ && stamp < last_stamp_) {clear("SOURCE_TIME_ROLLBACK"); return;}
  const auto row = [&msg](const std::string & name) -> const control_msgs::msg::InterfaceValue * {
    const auto found = std::find(msg.joint_names.begin(), msg.joint_names.end(), name);
    if (found == msg.joint_names.end()) {return nullptr;}
    return &msg.interface_values[static_cast<std::size_t>(found - msg.joint_names.begin())];
  };
  const auto s = row(sensor_);
  const auto al = row(slave_);
  const auto master = row("ethercat_master");
  const auto domain = row("ethercat_domain");
  const auto bus_age = domain ? value(*domain, "process_data_age_ms") : NAN;
  if (!s || !al || !master || value(*al, "al_state") != 8 ||
    value(*master, "link_up") != 1 || !(bus_age >= 0 && bus_age <= 100) ||
    value(*s, "status_code_raw") != 0)
  {
    clear("ETHERCAT_FEEDBACK_INVALID"); return;
  }
  const auto raw_counter = value(*s, "sample_counter_raw");
  if (!std::isfinite(raw_counter) || raw_counter < 0 ||
    raw_counter > std::numeric_limits<std::uint32_t>::max() || std::trunc(raw_counter) != raw_counter)
  {
    clear("COUNTER_INVALID"); return;
  }
  const auto counter = static_cast<std::uint32_t>(raw_counter);
  if (counter_) {
    const auto step = static_cast<std::uint32_t>(counter - *counter_);
    if (step == 0) {
      ++duplicate_inputs_;
      return;
    }
    if (counter < *counter_ || step >= 100000 || stamp <= last_stamp_ || Clock::now() - sample_at_ > MaxAge) {
      clear("SAMPLE_STREAM_DISCONTINUITY"); return;
    }
  }
  if (age > MaxOutputAgeNs) {
    ++late_inputs_;
    has_net_ = false;
    reason_ = "SOURCE_TOO_LATE_FOR_OUTPUT";
    return;
  }
  AlignedSample sample;
  sample.stamp_ns = stamp;
  sample.sample_counter = counter;
  sample.generation = generation_;
  sample.positions.resize(7);
  bool stationary = true;
  for (int i = 0; i < 7; ++i) {
    const auto axis = row(side_ + "_joint" + std::to_string(i + 1));
    sample.positions[static_cast<std::size_t>(i)] = axis ? value(*axis, "position") : NAN;
    if (online_bias_policy_) {
      const double speed = axis ? value(*axis, "velocity") : NAN;
      stationary = stationary && std::abs(speed) <= detail::kStationaryVelocityRadS;
    }
  }
  for (std::size_t i = 0; i < sample.measured_wrench.size(); ++i) {
    sample.measured_wrench[i] = value(*s, "channel_" + std::to_string(i + 1) + "_raw") / 10000.0;
  }
  const auto finite = [](const auto & channels) {
      return std::all_of(channels.begin(), channels.end(), [](double x) {return std::isfinite(x);});
    };
  if (!finite(sample.positions) || !finite(sample.measured_wrench)) {
    clear("SAMPLE_NOT_FINITE"); return;
  }
  expire_refresh_permission();
  if (!stationary || (last_stamp_ && stamp - last_stamp_ > MaxAgeNs)) {
    stationary_from_stamp_ = 0;
    if (refresh_requested_) {backend_->cancel_bias_refresh();}
  } else if (stationary_from_stamp_ == 0) {
    stationary_from_stamp_ = stamp;
  }
  counter_ = counter;
  last_stamp_ = stamp;
  sample_at_ = Clock::now();
  ++independent_;
  try {
    if (dynamics_) {
      motion_.stamp_ns=stamp; motion_.counter=counter; motion_.generation=generation_;
      const auto & names=dynamics_->joint_names();
      for (std::size_t i=0; i<names.size(); ++i) {
        const auto axis=row(names[i]);
        motion_.position[i]=axis ? value(*axis,"position") : NAN;
        motion_.velocity[i]=axis ? value(*axis,"velocity") : NAN;
        if (dynamics_->feedback_acceleration()) {
          motion_.acceleration[i]=axis ? value(*axis,"acceleration") : NAN;
        }
      }
      std::string why;
      if (!dynamics_->update(motion_,dynamic_result_,why)) {
        if (why != "DYNAMIC_PRIMING") {clear(why.c_str());}
        reason_=why; has_net_=false; return;
      }
      if (backend_->preparation_active() && !dynamic_result_.stationary) {
        clear("DYNAMIC_PREPARATION_REQUIRES_STATIONARY"); return;
      }
    }
    backend_->observe_preparation_sample(sample);
    if (startup_bias_pending_ && Clock::now() > startup_bias_deadline_) {
      startup_bias_pending_ = false;
    }
    if (startup_bias_pending_ && (!online_bias_policy_ || stationary_now()) &&
      (!dynamics_ || dynamic_result_.stationary))
    {
      startup_bias_pending_ = false;
      std::string failure;
      if (!backend_->request_bias_capture(failure, CompensationBackend::BiasCapture::StartupQuick)) {
        RCLCPP_WARN(node_.get_logger(), "Startup bias capture rejected: %s", failure.c_str());
      }
    }
    if (refresh_permission_until_ != Clock::time_point{} && !refresh_requested_ &&
      stationary_now() && (!dynamics_ || dynamic_result_.stationary))
    {
      std::string failure;
      refresh_requested_ = true;
      if (!backend_->request_bias_capture(failure, CompensationBackend::BiasCapture::OnlineRefresh)) {
        RCLCPP_WARN(node_.get_logger(), "Online bias refresh rejected: %s", failure.c_str());
      }
    }
    if (!backend_->qualified(generation_, reason_)) {has_net_ = false; return;}
    const auto net = backend_->evaluate(sample);
    if (!net || net->stamp_ns != sample.stamp_ns || net->sample_counter != sample.sample_counter ||
      net->generation != generation_ || net->sensor_frame != frame_ || !finite(net->sensor))
    {
      has_net_ = false; reason_ = "COMPENSATION_RESULT_INVALID"; return;
    }
    last_.header.stamp = msg.header.stamp;
    last_.header.frame_id = frame_;
    auto w = net->sensor;
    if (dynamics_) {
      // Existing static gravity and frozen bias stay bound to calibration.
      // URDF mass/COM compatibility was checked at construction.
      for (std::size_t i=0;i<w.size();++i) {w[i]+=dynamic_result_.inertia[i];}
      if (!finite(w)) {clear("DYNAMIC_NET_NOT_FINITE"); return;}
    }
    last_.wrench.force.x = w[0]; last_.wrench.force.y = w[1]; last_.wrench.force.z = w[2];
    last_.wrench.torque.x = w[3]; last_.wrench.torque.y = w[4]; last_.wrench.torque.z = w[5];
    // The RT snapshot drives publication. Never hold or re-stamp the last sample.
    const auto output_age = node_.now().nanoseconds() - stamp;
    if (output_age < 0 || output_age > MaxOutputAgeNs) {
      ++late_inputs_;
      has_net_ = false;
      reason_ = "COMPENSATION_RESULT_TOO_LATE";
      return;
    }
    output_->publish(last_);
    ++sent_;
    has_net_ = true;
    reason_ = dynamics_ ? "DYNAMIC_PREVIEW_READY" : "ENGINEERING_OUTPUT_READY";
  } catch (const std::exception &) {
    clear("COMPENSATION_BACKEND_EXCEPTION");
  }
}

void La77RecorderPath::expire_input()
{
  if (active_ && counter_ && (!ready_now() || Clock::now() - sample_at_ > MaxAge)) {
    clear("INPUT_EXPIRED");
  }
}

void La77RecorderPath::diagnostics()
{
  diagnostic_msgs::msg::DiagnosticArray message;
  message.header.stamp = node_.now();
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = side_ + " LA77 engineering";
  status.hardware_id = serial_;
  const bool valid = ready_now() && has_net_ && Clock::now() - sample_at_ < MaxAge;
  status.level = valid ? status.OK : status.WARN;
  status.message = reason_;
  const auto add = [&status](std::string key, std::string value) {
    diagnostic_msgs::msg::KeyValue item;
    item.key = std::move(key); item.value = std::move(value); status.values.push_back(std::move(item));
  };
  add("integration_wrench_valid", valid && !dynamics_ ? "true" : "false");
  add("compensation_mode", dynamics_ ? "dynamic_preview" : "static");
  if (online_bias_policy_) {
    add("online_bias_lifetime_s", std::to_string(detail::kBiasLifetimeNs / 1'000'000'000));
    add("online_bias_permission", refresh_permission_until_ == Clock::time_point{} ? "false" : "true");
    add("online_bias_stationary", stationary_now() ? "true" : "false");
  }
  add("dynamic_preview_valid", valid && dynamics_ ? "true" : "false");
  if (dynamics_) {
    add("dynamic_config_id", dynamics_->id());
    add("dynamic_load_mass_kg", std::to_string(dynamics_->tool().mass));
    add("dynamic_acceleration_source", dynamics_->feedback_acceleration() ? "feedback" : "velocity_backward_3point");
  }
  add("model_sha256", expected_hash_);
  add("calibration_id", backend_->identity().calibration_id);
  add("payload_id", backend_->identity().payload_id);
  add("generation", std::to_string(generation_));
  for (const auto & item : backend_->session_status()) {
    add("backend_" + item.first, item.second);
  }
  add("session", session_);
  add("source_stamp_ns", std::to_string(last_stamp_));
  add("sample_counter", std::to_string(counter_.value_or(0)));
  add("published_frames", std::to_string(sent_));
  add("independent_samples_received", std::to_string(independent_));
  add("duplicate_source_counters", std::to_string(duplicate_inputs_));
  add("late_samples_dropped", std::to_string(late_inputs_));
  if (valid) {
    const auto & f = last_.wrench.force;
    const auto & t = last_.wrench.torque;
    add("force_norm_N", std::to_string(std::hypot(f.x, f.y, f.z)));
    add("torque_norm_Nm", std::to_string(std::hypot(t.x, t.y, t.z)));
  }
  message.status.push_back(std::move(status));
  diag_->publish(message);
}
}  // namespace integ_wrench_compensation
