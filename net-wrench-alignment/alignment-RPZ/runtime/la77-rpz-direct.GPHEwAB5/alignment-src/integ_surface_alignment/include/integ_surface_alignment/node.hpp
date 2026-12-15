#ifndef INTEG_SURFACE_ALIGNMENT__NODE_HPP_
#define INTEG_SURFACE_ALIGNMENT__NODE_HPP_

#include <chrono>
#include <cstdint>
#include <deque>
#include <memory>
#include <string>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "geometry_msgs/msg/wrench_stamped.hpp"
#include "integ_surface_alignment/core.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace integ_surface_alignment
{

class SurfaceAlignmentNode final : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit SurfaceAlignmentNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~SurfaceAlignmentNode() override;

protected:
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_error(const rclcpp_lifecycle::State &) override;

private:
  using SteadyClock = std::chrono::steady_clock;
  using Wrench = geometry_msgs::msg::WrenchStamped;
  using Pose = geometry_msgs::msg::PoseStamped;
  using Delta = geometry_msgs::msg::Vector3Stamped;
  using Trigger = std_srvs::srv::Trigger;
  struct Observation
  {
    std::int64_t stamp{0};
    SteadyClock::time_point received{};
    bool present{false};
  };

  void read_config();
  void clear_inputs();
  void release_resources();
  bool observe_clock();
  bool accept_stamp(Observation & observation, const builtin_interfaces::msg::Time & stamp);
  void receive_wrench(Wrench::ConstSharedPtr message);
  void receive_pose(Pose::ConstSharedPtr message);
  void check_forward_samples();
  std::string input_error() const;
  void fail(const std::string & reason);
  void tick();
  void publish_status(const std::string & reason = "");
  void start(Trigger::Response & response);
  void confirm_contact_stop(Trigger::Response & response);
  void notify_valve(Trigger::Response & response);
  void stop(Trigger::Response & response);
  void clear_session(bool clear_metrics = true);
  void reset(Trigger::Response & response);
  std::array<double, 6> transformed_wrench() const;
  std::array<double, 6> corrected_wrench() const;
  static double seconds(SteadyClock::time_point time);

  // The default mutually exclusive callback group serializes all callbacks, including lifecycle.
  bool configured_{false};
  bool active_{false};
  bool output_valid_{false};
  std::string wrench_topic_, pose_topic_, input_frame_, cup_frame_, reference_frame_;
  std::array<double, 3> r_sc_{};
  std::array<double, 4> q_c_s_{};
  std::chrono::nanoseconds input_timeout_{0}, sync_tolerance_{0}, command_ttl_{0};
  std::chrono::milliseconds period_{20};
  std::size_t queue_depth_{8};
  Params policy_;
  double tare_duration_s_{0.0}, tare_force_std_n_{0.5}, tare_moment_std_nm_{0.05};
  double tare_force_limit_n_{5.0}, valve_forward_m_{0.01}, valve_tension_n_{0.0};
  bool validate_only_{false};
  bool taring_{false}, tare_ready_{false}, valve_notified_{false}, in_window_{false};
  bool in_hold_window_{false};
  std::int64_t tare_ready_stamp_{0}, seated_stamp_{0};
  std::optional<double> search_peak_n_, axial_peak_n_, seated_mean_n_, held_mean_min_n_, held_mean_max_n_;
  bool ended_{false};
  std::int64_t tare_last_stamp_{0};
  std::size_t tare_count_{0};
  std::int64_t tare_first_stamp_{0};
  std::array<double, 6> tare_mean_{}, tare_m2_{}, tare_std_{};
  rclcpp_lifecycle::LifecyclePublisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr event_;
  void publish_event(const std::string & reason);
  void collect_tare(const std::array<double, 6> & sample);
  bool use_cached_tare();
  void assess_stable_tare(bool deadline);
  void save_tare_trace();
  void save_tare_stats(const std::string & reason);
  Samples<13> stability_samples_, tare_trace_samples_;
  std::array<double, 6> tare_half_delta_{};
  std::string tare_quality_{"none"}, tare_failure_{}, tare_trace_file_{}, tare_trace_dir_{};
  double tare_pose_delta_m_{0.0}, tare_pose_delta_rad_{0.0}, tare_pose_range_m_{0.0};
  double tare_window_start_{0.0}, tare_stats_end_{0.0};
  std::string tare_stats_file_;
  bool stable_tare_{false}, stddev_tare_{false}, allow_degraded_tare_{true};
  struct TareSample {
    std::int64_t stamp;
    std::array<double, 6> force;
    Pose pose;
  };
  std::deque<TareSample> tare_cache_;
  bool sliding_tare_{false};
  std::string tare_source_{"none"};
  double tare_latency_ms_{0.0};
  std::unique_ptr<Core> core_;
  Observation wrench_observation_, pose_observation_;
  Wrench wrench_;
  Pose pose_;
  struct ForwardSample { std::int64_t stamp; std::array<double, 6> wrench; };
  std::deque<ForwardSample> forward_samples_;
  std::int64_t input_floor_{0}, last_clock_{0}, consumed_stamp_{0};
  std::int64_t contact_wrench_stamp_{0}, contact_pose_stamp_{0};
  std::int64_t output_stamp_{0}, expires_at_{0};
  std::uint64_t session_{0}, sequence_{0}, duplicates_{0};
  SteadyClock::time_point last_step_{}, session_started_{};
  SteadyClock::time_point previous_tick_{};
  std::int64_t tick_gap_us_{0}, tick_work_us_{0}, max_tick_work_us_{0};
  std::uint64_t tick_overruns_{0}, tick_missed_periods_{0};
  rclcpp::Subscription<Wrench>::SharedPtr wrench_subscription_;
  rclcpp::Subscription<Pose>::SharedPtr pose_subscription_;
  rclcpp_lifecycle::LifecyclePublisher<Delta>::SharedPtr output_;
  rclcpp_lifecycle::LifecyclePublisher<Delta>::SharedPtr translation_preview_;
  rclcpp_lifecycle::LifecyclePublisher<Pose>::SharedPtr target_preview_;
  rclcpp_lifecycle::LifecyclePublisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr status_;
  rclcpp::Service<Trigger>::SharedPtr start_service_, confirm_service_, stop_service_, reset_service_, valve_service_;
  rclcpp::Service<Trigger>::SharedPtr suction_hold_service_;
  rclcpp::Service<Trigger>::SharedPtr return_monitor_service_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_guard_;
};

}  // namespace integ_surface_alignment

#endif  // INTEG_SURFACE_ALIGNMENT__NODE_HPP_
