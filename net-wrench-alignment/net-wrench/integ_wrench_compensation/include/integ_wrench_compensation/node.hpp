#ifndef INTEG_WRENCH_COMPENSATION__NODE_HPP_
#define INTEG_WRENCH_COMPENSATION__NODE_HPP_

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "control_msgs/msg/dynamic_joint_state.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "geometry_msgs/msg/wrench_stamped.hpp"
#include "integ_wrench_compensation/backend.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace integ_wrench_compensation
{

class La77RecorderPath;

class WrenchCompensationNode final : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit WrenchCompensationNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~WrenchCompensationNode() override;

protected:
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_error(const rclcpp_lifecycle::State &) override;

private:
  using SteadyTime = std::chrono::steady_clock::time_point;
  using Wrench = geometry_msgs::msg::WrenchStamped;
  using SensorState = control_msgs::msg::DynamicJointState;
  using Joints = sensor_msgs::msg::JointState;
  using Trigger = std_srvs::srv::Trigger;

  struct Observation
  {
    std::int64_t stamp_ns{0};
    SteadyTime received{};
    bool present{false};
    std::string error;
    std::uint64_t accepted{0};
    std::uint64_t rejected{0};
  };

  struct Channel
  {
    std::string name;
    std::string sensor_frame;
    std::string tcp_frame;
    std::string sensor_name;
    std::string counter_interface;
    std::string wrench_topic;
    std::string state_topic;
    std::vector<std::string> raw_value_interfaces;
    Observation wrench;
    Observation state;
    Observation raw_observation;
    std::optional<std::array<double, 6>> raw_values;
    std::optional<std::uint64_t> raw_counter;
    Wrench::ConstSharedPtr measured;
    std::optional<std::uint64_t> counter;
    SteadyTime counter_changed{};
    bool counter_reset{false};
    std::uint64_t duplicates{0};
    BackendConfiguration backend_configuration;
    std::unique_ptr<CompensationBackend> backend;
    std::vector<CounterObservation> counter_history;
    std::string backend_reason{"BACKEND_NOT_IMPLEMENTED"};
    std::string processing_reason{"COMPENSATION_BACKEND_UNAVAILABLE"};
    std::int64_t prepared_stamp_ns{0};
    std::optional<std::uint64_t> prepared_counter;
    std::int64_t published_stamp_ns{0};
    std::optional<std::uint64_t> published_counter;
    bool output_valid{false};
    SteadyTime settled_at{};  // 最近一次有实质结果（走到资格判定或完成发布）的处理时刻
    rclcpp::Subscription<Wrench>::SharedPtr wrench_subscription;
    rclcpp::Subscription<SensorState>::SharedPtr state_subscription;
    rclcpp_lifecycle::LifecyclePublisher<Wrench>::SharedPtr measured_output;
    rclcpp_lifecycle::LifecyclePublisher<SensorState>::SharedPtr measured_state_output;
    rclcpp_lifecycle::LifecyclePublisher<Wrench>::SharedPtr output;
    rclcpp_lifecycle::LifecyclePublisher<Wrench>::SharedPtr tcp_output;
    // 会话控制入口（功能侧 2026-12-02 补充）：现场确认无接触后申请零偏采集、申请独立验证。
    rclcpp::Service<Trigger>::SharedPtr confirm_service;
    rclcpp::Service<Trigger>::SharedPtr validate_service;
  };

  void read_config();
  void reset_observations();
  void release_resources();
  bool observe_clock();
  bool accept_stamp(Observation & observation, const builtin_interfaces::msg::Time & stamp);
  void receive_wrench(std::size_t index, Wrench::ConstSharedPtr message);
  void receive_state(std::size_t index, SensorState::ConstSharedPtr message);
  void receive_joints(Joints::ConstSharedPtr message);
  std::string observation_status(const Observation & observation) const;
  void publish_diagnostics();
  void process_channel(Channel & channel);
  void handle_session_request(std::size_t index, bool validation, Trigger::Response & response);
  bool output_matches(const Channel & channel, const AlignedSample & sample,
    const CompensatedWrench & output) const;

  // All callbacks use the default mutually exclusive group. No RT update thread is involved.
  bool configured_{false};
  std::shared_ptr<La77RecorderPath> la77_recorder_;
  bool active_{false};
  bool observation_only_{false};
  std::int64_t activation_stamp_{0};
  std::int64_t last_clock_{0};
  std::uint64_t clock_resets_{0};
  std::uint64_t generation_{0};
  std::chrono::nanoseconds timeout_{0};
  std::chrono::milliseconds diagnostic_period_{250};
  std::size_t queue_depth_{8};
  std::string joint_topic_;
  std::vector<std::string> joint_names_;
  std::vector<Channel> channels_;
  Observation joints_observation_;
  Joints::ConstSharedPtr joints_;
  std::vector<ActualJointObservation> joint_history_;
  rclcpp::Subscription<Joints>::SharedPtr joint_subscription_;
  rclcpp_lifecycle::LifecyclePublisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
    diagnostics_;
  rclcpp::TimerBase::SharedPtr diagnostic_timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_guard_;
};

}  // namespace integ_wrench_compensation

#endif  // INTEG_WRENCH_COMPENSATION__NODE_HPP_
