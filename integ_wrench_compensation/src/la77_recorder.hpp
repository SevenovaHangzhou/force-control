#ifndef INTEG_WRENCH_COMPENSATION__LA77_RECORDER_HPP_
#define INTEG_WRENCH_COMPENSATION__LA77_RECORDER_HPP_

#include <array>
#include <chrono>
#include <filesystem>
#include <optional>
#include <vector>

#include "integ_wrench_compensation/backend.hpp"
#include "integ_wrench_compensation/tool_dynamics.hpp"
#include "control_msgs/msg/dynamic_joint_state.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "geometry_msgs/msg/wrench_stamped.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "robot_system_interfaces/msg/domain_readiness.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "std_srvs/srv/set_bool.hpp"

namespace integ_wrench_compensation
{
class La77RecorderPath
{
public:
  explicit La77RecorderPath(rclcpp_lifecycle::LifecycleNode & node);
  void activate();
  void deactivate();

private:
  using Clock = std::chrono::steady_clock;
  using State = control_msgs::msg::DynamicJointState;
  using Wrench = geometry_msgs::msg::WrenchStamped;
  using Trigger = std_srvs::srv::Trigger;
  void clear(const char * reason);
  void ready(const robot_system_interfaces::msg::DomainReadiness & msg);
  void description(const std_msgs::msg::String & msg);
  void receive(const State & msg);
  void expire_input();
  void diagnostics();
  bool ready_now() const;
  bool stationary_now() const;
  void expire_refresh_permission();
  void revoke_refresh_permission();

  rclcpp_lifecycle::LifecycleNode & node_;
  std::unique_ptr<CompensationBackend> backend_;
  std::unique_ptr<ToolDynamics> dynamics_;
  ToolMotionSample motion_;
  ToolMotionResult dynamic_result_;
  std::string expected_hash_;
  std::uint64_t generation_{0};
  std::string input_;
  std::string side_, sensor_, frame_, slave_, serial_, readiness_name_;
  std::string session_;
  std::string reason_{"INACTIVE"};
  bool active_{false};
  bool startup_bias_pending_{false};
  Clock::time_point startup_bias_deadline_{};
  bool model_ok_{false};
  std::optional<std::uint32_t> counter_;
  std::int64_t last_stamp_{0};
  std::int64_t stationary_from_stamp_{0};
  Clock::time_point refresh_permission_until_{};
  bool refresh_requested_{false};
  bool online_bias_policy_{false};
  Wrench last_;
  bool has_net_{false};
  Clock::time_point ready_at_{};
  Clock::time_point sample_at_{};
  std::uint64_t independent_{0}, sent_{0}, duplicate_inputs_{0}, late_inputs_{0};

  rclcpp_lifecycle::LifecyclePublisher<Wrench>::SharedPtr output_;
  rclcpp_lifecycle::LifecyclePublisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_;
  rclcpp::Subscription<State>::SharedPtr source_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr model_sub_;
  rclcpp::Subscription<robot_system_interfaces::msg::DomainReadiness>::SharedPtr ready_sub_;
  rclcpp::Service<Trigger>::SharedPtr capture_service_, validate_service_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr refresh_service_;
  rclcpp::TimerBase::SharedPtr watchdog_, diag_timer_;
};
}  // namespace integ_wrench_compensation
#endif
