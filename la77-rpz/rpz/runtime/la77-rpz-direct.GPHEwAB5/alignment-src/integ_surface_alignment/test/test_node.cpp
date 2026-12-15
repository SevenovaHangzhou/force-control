#include "integ_surface_alignment/node.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <limits>
#include <map>
#include <thread>
#include <vector>

#include "lifecycle_msgs/msg/state.hpp"
#include "rosgraph_msgs/msg/clock.hpp"

namespace sa = integ_surface_alignment;
using Wrench = geometry_msgs::msg::WrenchStamped;
using Pose = geometry_msgs::msg::PoseStamped;
using Delta = geometry_msgs::msg::Vector3Stamped;
using Trigger = std_srvs::srv::Trigger;

class AlignmentNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  static rclcpp::NodeOptions options(double timeout = 300.0)
  {
    rclcpp::NodeOptions result;
    result.use_intra_process_comms(true).enable_rosout(false);
    result.parameter_overrides({
      {"wrench_topic", "/alignment_fixture/net_wrench"},
      {"pose_topic", "/alignment_fixture/pose"},
      {"input_frame", "sensor"}, {"cup_frame", "cup"}, {"reference_frame", "world"},
      {"r_sc_m", std::vector<double>{0, 0, 0}},
      {"q_c_s_xyzw", std::vector<double>{0, 0, 0, 1}},
      {"input_timeout_ms", timeout}, {"pose_sync_tolerance_ms", 80.0}, {"command_ttl_ms", 100.0},
      {"update_period_ms", 5},
      {"policy.gain_roll", 0.1}, {"policy.gain_pitch", 0.1},
      {"policy.moment_deadband_roll", 0.05}, {"policy.moment_deadband_pitch", 0.05},
      {"policy.axial_force_sign", 1.0}, {"policy.contact_force_on", 2.0},
      {"policy.contact_force_off", 1.0}, {"policy.axial_force_min", 3.0},
      {"policy.axial_force_max", 8.0}, {"policy.axial_force_limit", 12.0},
      {"policy.lateral_force_max", 10.0}, {"policy.moment_norm_max", 5.0},
      {"policy.aligned_moment_roll", 0.1}, {"policy.aligned_moment_pitch", 0.1},
      {"policy.aligned_angular_speed", 0.01}, {"policy.stable_duration_s", 0.05},
      {"policy.contact_loss_timeout_s", 0.1}, {"policy.operation_timeout_s", 30.0},
      {"policy.max_dt_s", 0.3}, {"policy.wrench_lowpass_hz", 10.0},
      {"policy.max_angular_speed", 0.1}, {"policy.max_angular_acceleration", 1.0},
      {"policy.max_step_angle", 0.01}, {"policy.max_cumulative_angle", 0.3}});
    return result;
  }

  static rclcpp::NodeOptions forward_options()
  {
    auto config = options();
    auto overrides = config.parameter_overrides();
    // Synthetic axis and policy only; not robot commissioning values.
    const std::vector<rclcpp::Parameter> forward{
      {"forward.enabled", true},
      {"forward.axis_reference", std::vector<double>{1, 0, 0}},
      {"forward.up_reference", std::vector<double>{0, 0, 1}},
      {"forward.force_sign", 1.0}, {"forward.target_force_n", 5.0},
      {"forward.force_deadband_n", 0.5}, {"forward.force_limit_n", 10.0},
      {"forward.aligned_force_error_n", 1.0},
      {"forward.gain_m_per_n_s", 0.01}, {"forward.max_speed_mps", 0.1},
      {"forward.max_acceleration_mps2", 0.2}, {"forward.max_step_m", 0.02},
      {"forward.max_cumulative_m", 0.2}, {"forward.max_offset_m", 0.1},
      {"forward.aligned_speed_mps", 0.005}};
    overrides.insert(overrides.end(), forward.begin(), forward.end());
    config.parameter_overrides(overrides);
    return config;
  }

  void setup_node(const rclcpp::NodeOptions & configuration = options())
  {
    node = std::make_shared<sa::SurfaceAlignmentNode>(configuration);
    client = std::make_shared<rclcpp::Node>("alignment_test_client",
      rclcpp::NodeOptions().use_intra_process_comms(true).enable_rosout(false));
    executor.add_node(node->get_node_base_interface());
    executor.add_node(client);
    status_sub = client->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/surface_alignment/status", rclcpp::QoS(1).reliable(),
      [this](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr message) {
        if (message->status.empty()) { return; }
        status = message->status.front();
        values.clear();
        for (const auto & value : status.values) { values[value.key] = value.value; }
      });
    delta_sub = client->create_subscription<Delta>("/surface_alignment/delta_rpy", rclcpp::QoS(1).best_effort(),
      [this](Delta::ConstSharedPtr message) { outputs.push_back(*message); });
    translation_sub = client->create_subscription<Delta>(
      "/surface_alignment/delta_translation_preview", rclcpp::QoS(1).best_effort(),
      [this](Delta::ConstSharedPtr message) { translations.push_back(*message); });
    target_sub = client->create_subscription<Pose>(
      "/surface_alignment/target_pose_preview", rclcpp::QoS(1).best_effort(),
      [this](Pose::ConstSharedPtr message) { targets.push_back(*message); });
    wrench_pub = client->create_publisher<Wrench>("/alignment_fixture/net_wrench", rclcpp::SensorDataQoS());
    pose_pub = client->create_publisher<Pose>("/alignment_fixture/pose", rclcpp::SensorDataQoS());
    for (const auto * operation : {"start", "confirm_contact_stop", "stop", "reset"}) {
      services[operation] = client->create_client<Trigger>(std::string("/surface_alignment/") + operation);
    }
    ASSERT_EQ(node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    ASSERT_EQ(node->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  }

  void TearDown() override
  {
    if (node) {
      if (node->get_current_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED) { node->shutdown(); }
      executor.remove_node(node->get_node_base_interface());
    }
    if (client) { executor.remove_node(client); }
  }

  bool wait(const std::function<bool()> & predicate, std::chrono::milliseconds timeout = std::chrono::seconds(2))
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    do {
      executor.spin_some();
      if (predicate()) { return true; }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    } while (std::chrono::steady_clock::now() < deadline);
    return false;
  }

  void pump(std::chrono::milliseconds time)
  {
    (void)wait([]() { return false; }, time);
  }

  Trigger::Response request(const std::string & operation)
  {
    auto future = services.at(operation)->async_send_request(std::make_shared<Trigger::Request>());
    const bool complete = wait([&]() { return future.wait_for(std::chrono::seconds(0)) == std::future_status::ready; });
    EXPECT_TRUE(complete);
    if (!complete) { return Trigger::Response{}; }
    return *future.get();
  }

  void inputs(double fz = 5.0, double mx = 0.0, double my = 0.0)
  {
    last_wrench = Wrench{};
    last_wrench.header.stamp = node->now(); last_wrench.header.frame_id = "sensor";
    last_wrench.wrench.force.z = fz; last_wrench.wrench.torque.x = mx; last_wrench.wrench.torque.y = my;
    last_pose = Pose{};
    last_pose.header.stamp = last_wrench.header.stamp; last_pose.header.frame_id = "world";
    last_pose.pose.orientation.w = 1.0;
    pose_pub->publish(last_pose); wrench_pub->publish(last_wrench);
    executor.spin_some();
  }

  void enter_alignment(double mx = 0.0, double my = 0.0)
  {
    inputs(0.0);
    ASSERT_TRUE(wait([&]() { return values["pose_synchronized"] == "true"; }));
    ASSERT_TRUE(request("start").success);
    inputs(5.0, mx, my);
    ASSERT_TRUE(wait([&]() { return values["phase"] == "WAIT_SETTLED"; }));
    EXPECT_FALSE(request("confirm_contact_stop").success);
    inputs(5.0, mx, my);
    ASSERT_TRUE(request("confirm_contact_stop").success);
    ASSERT_TRUE(wait([&]() { return values["phase"] == "ALIGNING"; }));
  }

  rclcpp::executors::SingleThreadedExecutor executor;
  std::shared_ptr<sa::SurfaceAlignmentNode> node;
  rclcpp::Node::SharedPtr client;
  rclcpp::Publisher<Wrench>::SharedPtr wrench_pub;
  rclcpp::Publisher<Pose>::SharedPtr pose_pub;
  rclcpp::Subscription<Delta>::SharedPtr delta_sub;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr status_sub;
  std::map<std::string, rclcpp::Client<Trigger>::SharedPtr> services;
  diagnostic_msgs::msg::DiagnosticStatus status;
  std::map<std::string, std::string> values;
  rclcpp::Subscription<Delta>::SharedPtr translation_sub;
  rclcpp::Subscription<Pose>::SharedPtr target_sub;
  std::vector<Delta> translations;
  std::vector<Pose> targets;
  std::vector<Delta> outputs;
  Wrench last_wrench;
  Pose last_pose;
};

TEST_F(AlignmentNodeTest, ExplicitConfigurationAndFrozenParameters)
{
  auto missing = std::make_shared<sa::SurfaceAlignmentNode>();
  EXPECT_EQ(missing->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  setup_node();
  EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("policy.gain_roll", 0.2)).successful);
  EXPECT_EQ(node->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("policy.gain_roll", 0.2)).successful);
  EXPECT_EQ(node->cleanup().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_TRUE(node->set_parameter(rclcpp::Parameter("policy.gain_roll", 0.2)).successful);
  EXPECT_EQ(node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
}

TEST_F(AlignmentNodeTest, NoInputsAndPrematureHandshakeCannotStartCorrection)
{
  setup_node();
  EXPECT_FALSE(request("start").success);
  EXPECT_FALSE(request("confirm_contact_stop").success);
  pump(std::chrono::milliseconds(30));
  EXPECT_TRUE(outputs.empty());
  EXPECT_EQ(values["output_valid"], "false");
}

TEST_F(AlignmentNodeTest, StableContactCompletesAndDeactivateReleasesOutput)
{
  setup_node();
  enter_alignment();
  ASSERT_TRUE(wait([&]() { inputs(); return values["phase"] == "ALIGNED_CANDIDATE"; }));
  EXPECT_EQ(values["output_valid"], "false");
  const auto count = outputs.size();
  EXPECT_EQ(node->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  inputs(5.0, 1.0); pump(std::chrono::milliseconds(20));
  EXPECT_EQ(outputs.size(), count);
  EXPECT_FALSE(request("start").success);
  EXPECT_EQ(node->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  EXPECT_FALSE(request("start").success);
}

TEST_F(AlignmentNodeTest, ContactHandshakeAndSourceDeduplication)
{
  setup_node();
  enter_alignment(1.0);
  inputs(5.0, 1.0);
  ASSERT_TRUE(wait([&]() { return !outputs.empty(); }));
  EXPECT_GT(outputs.back().vector.x, 0.0);
  EXPECT_DOUBLE_EQ(outputs.back().vector.z, 0.0);
  EXPECT_EQ(outputs.back().header.frame_id, "cup");
  EXPECT_EQ(outputs.back().header.stamp, last_wrench.header.stamp);
  pump(std::chrono::milliseconds(15));
  const auto count = outputs.size();
  for (int i = 0; i < 3; ++i) { pose_pub->publish(last_pose); wrench_pub->publish(last_wrench); }
  pump(std::chrono::milliseconds(30));
  EXPECT_EQ(outputs.size(), count);
  EXPECT_EQ(values["output_valid"], "false");
  EXPECT_GE(std::stoul(values["duplicate_samples"]), 2U);
  EXPECT_EQ(values["command_contract"], "probe_only_pose_atomic_identity_not_bound");
  EXPECT_GT(std::stoll(values["expires_at_ns"]), std::stoll(values["last_output_stamp_ns"]));
}

TEST_F(AlignmentNodeTest, TranslationMovesMomentToCupCentreBeforeRotation)
{
  auto config = options();
  auto overrides = config.parameter_overrides();
  for (auto & value : overrides) {
    if (value.get_name() == "r_sc_m") { value = rclcpp::Parameter("r_sc_m", std::vector<double>{0.1, 0, 0}); }
    if (value.get_name() == "q_c_s_xyzw") {
      const auto h = std::sqrt(0.5);
      value = rclcpp::Parameter("q_c_s_xyzw", std::vector<double>{0, 0, h, h});
    }
  }
  config.parameter_overrides(overrides);
  setup_node(config);
  // r x F = (0,-0.5,0); input My=0.5 gives centre My=1.0,
  // rotated +90deg around Z this becomes negative cup Mx.
  enter_alignment(0.0, 0.5);
  inputs(5.0, 0.0, 0.5);
  ASSERT_TRUE(wait([&]() { return !outputs.empty(); }));
  EXPECT_LT(outputs.back().vector.x, 0.0);
  EXPECT_NEAR(outputs.back().vector.y, 0.0, 1e-12);
}

TEST_F(AlignmentNodeTest, InvalidFrameLatchesUntilResetAndRestartRequiresNewSamples)
{
  setup_node();
  enter_alignment(1.0);
  auto bad = last_wrench;
  bad.header.stamp = node->now(); bad.header.frame_id = "wrong";
  wrench_pub->publish(bad);
  ASSERT_TRUE(wait([&]() { return values["phase"] == "FAULT"; }));
  EXPECT_EQ(status.message, "WRENCH_FRAME_MISMATCH");
  EXPECT_TRUE(request("stop").success);
  EXPECT_FALSE(request("start").success);
  EXPECT_TRUE(request("reset").success);
  const auto old_wrench = last_wrench; const auto old_pose = last_pose;
  wrench_pub->publish(old_wrench); pose_pub->publish(old_pose);
  pump(std::chrono::milliseconds(10));
  EXPECT_FALSE(request("start").success);
  inputs();
  EXPECT_TRUE(request("start").success);
  EXPECT_EQ(values["session"], "2");
}

TEST_F(AlignmentNodeTest, StaleSourcesStopOutputAndCannotBeRevivedByDuplicates)
{
  setup_node(options(150.0));
  enter_alignment(1.0);
  inputs(5.0, 1.0);
  ASSERT_TRUE(wait([&]() { return !outputs.empty(); }));
  const auto count = outputs.size();
  ASSERT_TRUE(wait([&]() { wrench_pub->publish(last_wrench); pose_pub->publish(last_pose);
    return values["phase"] == "FAULT"; }));
  EXPECT_EQ(outputs.size(), count);
  EXPECT_TRUE(status.message == "SOURCE_STALE" || status.message == "RECEIPT_STALE");
  EXPECT_EQ(values["output_valid"], "false");
}

TEST_F(AlignmentNodeTest, NonfiniteAndInvalidQuaternionAreRejected)
{
  setup_node();
  inputs();
  auto bad = last_wrench;
  bad.header.stamp = node->now(); bad.wrench.torque.y = std::numeric_limits<double>::quiet_NaN();
  wrench_pub->publish(bad);
  ASSERT_TRUE(wait([&]() { return status.message == "NONFINITE_WRENCH"; }));
  ASSERT_TRUE(request("reset").success);
  inputs();
  auto pose = last_pose; pose.header.stamp = node->now(); pose.pose.orientation.w = 0;
  pose_pub->publish(pose);
  ASSERT_TRUE(wait([&]() { return status.message == "INVALID_QUATERNION"; }));
  EXPECT_TRUE(outputs.empty());
}

TEST_F(AlignmentNodeTest, FutureAndRegressedSourceStampsLatchFault)
{
  setup_node();
  inputs();
  auto future = last_wrench;
  future.header.stamp = node->now() + rclcpp::Duration::from_seconds(1.0);
  wrench_pub->publish(future);
  ASSERT_TRUE(wait([&]() { return status.message == "FUTURE_STAMP"; }));
  ASSERT_TRUE(request("reset").success);
  inputs(); const auto previous = last_wrench;
  pump(std::chrono::milliseconds(2)); inputs();
  wrench_pub->publish(previous);
  ASSERT_TRUE(wait([&]() { return status.message == "STAMP_REGRESSION"; }));
  EXPECT_TRUE(outputs.empty());
}

TEST_F(AlignmentNodeTest, PoseSkewFailsAnActiveSession)
{
  setup_node();
  enter_alignment();
  pump(std::chrono::milliseconds(90));
  auto sample = last_wrench; sample.header.stamp = node->now(); wrench_pub->publish(sample);
  ASSERT_TRUE(wait([&]() { return status.message == "POSE_UNSYNCHRONIZED"; }));
  EXPECT_EQ(values["phase"], "FAULT");
}

TEST_F(AlignmentNodeTest, OverloadBetweenTimerTicksCannotBeOverwrittenByNormalSample)
{
  setup_node();
  enter_alignment(1.0);
  auto peak = last_wrench;
  peak.header.stamp = node->now(); peak.wrench.force.z = 13.0;
  wrench_pub->publish(peak);
  auto normal = last_wrench;
  normal.header.stamp = node->now(); normal.wrench.force.z = 5.0;
  wrench_pub->publish(normal);
  ASSERT_TRUE(wait([&]() { return status.message == "AXIAL_FORCE_LIMIT"; }));
  const auto count = outputs.size();
  inputs(5.0, 1.0);
  pump(std::chrono::milliseconds(20));
  EXPECT_EQ(outputs.size(), count);
  EXPECT_EQ(values["phase"], "FAULT");
}

TEST_F(AlignmentNodeTest, ClockRollbackLatchesEvenWithoutNewSamples)
{
  auto config = options();
  auto overrides = config.parameter_overrides(); overrides.emplace_back("use_sim_time", true);
  config.parameter_overrides(overrides);
  setup_node(config);
  auto clock = client->create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS());
  rosgraph_msgs::msg::Clock message; message.clock.sec = 10;
  ASSERT_TRUE(wait([&]() { clock->publish(message); return node->now().seconds() >= 10.0; }));
  pump(std::chrono::milliseconds(10));
  message.clock.sec = 9;
  ASSERT_TRUE(wait([&]() { clock->publish(message); return status.message == "ROS_CLOCK_ROLLBACK"; }));
  EXPECT_EQ(values["phase"], "FAULT");
  EXPECT_TRUE(outputs.empty());
}

TEST_F(AlignmentNodeTest, ForwardModeRequiresExplicitParametersAndDistinctTopics)
{
  auto config = options();
  auto overrides = config.parameter_overrides();
  overrides.emplace_back("forward.enabled", true);
  config.parameter_overrides(overrides);
  auto missing = std::make_shared<sa::SurfaceAlignmentNode>(config);
  EXPECT_EQ(missing->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  missing->shutdown();
  config = forward_options();
  config.arguments({"--ros-args", "-r", "~/target_pose_preview:=/alignment_fixture/pose"});
  auto aliased = std::make_shared<sa::SurfaceAlignmentNode>(config);
  EXPECT_EQ(aliased->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  aliased->shutdown();
}

TEST_F(AlignmentNodeTest, ForwardSessionProducesOneCombinedTargetAndResetsWithLifecycle)
{
  setup_node(forward_options());
  enter_alignment(1.0);
  inputs(5.0, 1.0);
  ASSERT_TRUE(wait([&]() { return !targets.empty() && !translations.empty() && !outputs.empty(); }));
  EXPECT_EQ(values["forward_backend"], "pressure_damper");
  EXPECT_EQ(values["surface_mode"], "horizontal_side");
  EXPECT_EQ(values["pressure_axis_reference_x"], "1.000000");
  EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("surface_mode", "top_suction")).successful);
  EXPECT_GT(translations.back().vector.x, 0.0);
  EXPECT_DOUBLE_EQ(translations.back().vector.y, 0.0);
  EXPECT_DOUBLE_EQ(translations.back().vector.z, 0.0);
  EXPECT_DOUBLE_EQ(outputs.back().vector.z, 0.0);
  EXPECT_EQ(targets.back().header.stamp, outputs.back().header.stamp);
  EXPECT_GT(targets.back().pose.position.x, 0.0);
  EXPECT_GT(targets.back().pose.orientation.x, 0.0);
  EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("forward.enabled", false)).successful);
  EXPECT_TRUE(request("stop").success);
  EXPECT_TRUE(request("reset").success);
  EXPECT_EQ(node->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(node->cleanup().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(node->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  EXPECT_EQ(request("start").message, "WAIT_INPUTS");
  outputs.clear(); translations.clear(); targets.clear();
  pump(std::chrono::milliseconds(20));
  EXPECT_TRUE(outputs.empty()); EXPECT_TRUE(translations.empty()); EXPECT_TRUE(targets.empty());
}

TEST_F(AlignmentNodeTest, ForwardPeakCannotBeOverwrittenWhileWaitingForPose)
{
  auto config = forward_options();
  auto overrides = config.parameter_overrides();
  for (auto & p : overrides) {
    if (p.get_name() == "policy.lateral_force_max") { p = rclcpp::Parameter(p.get_name(), 20.0); }
  }
  config.parameter_overrides(overrides);
  setup_node(config);
  enter_alignment();
  pump(std::chrono::milliseconds(90));  // Previous pose is outside the explicit 80 ms pairing window.
  last_wrench.header.stamp = node->now();
  last_wrench.wrench.force.x = 11.0;
  wrench_pub->publish(last_wrench);
  executor.spin_some();
  last_wrench.header.stamp = node->now();
  last_wrench.wrench.force.x = 0.0;
  wrench_pub->publish(last_wrench);
  executor.spin_some();
  last_pose.header.stamp = last_wrench.header.stamp;
  pose_pub->publish(last_pose);
  ASSERT_TRUE(wait([&]() { return values["phase"] == "FAULT"; }));
  EXPECT_EQ(status.message, "FORWARD_FORCE_LIMIT");
  inputs(); pump(std::chrono::milliseconds(20));
  EXPECT_EQ(values["phase"], "FAULT");
}

TEST_F(AlignmentNodeTest, TwoAxisPreviewCarriesOneSampleTargetAndStopsWithLifecycle)
{
  setup_node();
  enter_alignment(1.0);
  inputs(5.0, 1.0);
  ASSERT_TRUE(wait([&]() { return !targets.empty() && !translations.empty() && !outputs.empty(); }));
  EXPECT_EQ(targets.back().header.frame_id, "world");
  EXPECT_EQ(translations.back().header.frame_id, "world");
  EXPECT_EQ(targets.back().header.stamp, outputs.back().header.stamp);
  EXPECT_EQ(translations.back().header.stamp, outputs.back().header.stamp);
  EXPECT_DOUBLE_EQ(targets.back().pose.position.x, last_pose.pose.position.x);
  EXPECT_DOUBLE_EQ(targets.back().pose.position.y, last_pose.pose.position.y);
  EXPECT_DOUBLE_EQ(targets.back().pose.position.z, last_pose.pose.position.z);
  EXPECT_NEAR(targets.back().pose.orientation.x, std::sin(outputs.back().vector.x / 2), 1e-12);
  EXPECT_NEAR(targets.back().pose.orientation.w, std::cos(outputs.back().vector.x / 2), 1e-12);
  EXPECT_DOUBLE_EQ(translations.back().vector.x, 0.0);
  EXPECT_DOUBLE_EQ(translations.back().vector.y, 0.0);
  EXPECT_DOUBLE_EQ(translations.back().vector.z, 0.0);
  const auto count = targets.size();
  pose_pub->publish(last_pose); wrench_pub->publish(last_wrench);
  pump(std::chrono::milliseconds(15));
  EXPECT_EQ(targets.size(), count);
  EXPECT_EQ(node->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  inputs(5.0, 1.0); pump(std::chrono::milliseconds(15));
  EXPECT_EQ(targets.size(), count);
}

TEST_F(AlignmentNodeTest, MeanTareAcceptsFullPeriodsAndReportsQuality)
{
  auto config = options();
  auto params = config.parameter_overrides();
  params.emplace_back("tare.duration_s", 0.4);
  params.emplace_back("tare.mean_stability", true);
  params.emplace_back("tare.force_std_n", 2.0);
  params.emplace_back("tare.moment_std_nm", 0.2);
  config.parameter_overrides(params);
  setup_node(config);
  inputs(0.0);
  ASSERT_TRUE(wait([&]() { return values["pose_synchronized"] == "true"; }));
  ASSERT_TRUE(request("start").success);
  const auto begin = std::chrono::steady_clock::now();
  for (int i = 0; i < 60 && values["tare_ready"] != "true"; ++i) {
    const double dt = std::chrono::duration<double>(std::chrono::steady_clock::now()-begin).count();
    inputs(0.1 + 1.7 * std::sin(10.0 * std::acos(-1.0) * dt));
    pump(std::chrono::milliseconds(10));
  }
  EXPECT_EQ(values["tare_ready"], "true");
  EXPECT_EQ(values["tare_quality"], "normal");
  EXPECT_NEAR(std::stod(values["tare_mean_2"]), 0.1, 0.15);
}

TEST_F(AlignmentNodeTest, FieldTareRetriesTheLatestWindowAfterInitialVibration)
{
  auto config = options();
  auto params = config.parameter_overrides();
  params.emplace_back("tare.duration_s", 0.2);
  params.emplace_back("tare.stddev_sliding", true);
  params.emplace_back("tare.force_std_n", 2.0);
  params.emplace_back("tare.moment_std_nm", 0.2);
  config.parameter_overrides(params);
  const auto record_dir = std::filesystem::temp_directory_path() /
    ("rpz-stats-test-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  auto with_directory = config.parameter_overrides();
  with_directory.emplace_back("tare.trace_dir", record_dir.string());
  config.parameter_overrides(with_directory);
  setup_node(config);
  inputs(0.0);
  ASSERT_TRUE(wait([&]() { return values["pose_synchronized"] == "true"; }));
  ASSERT_TRUE(request("start").success);
  for (int i = 0; i < 24; ++i) {
    inputs(i % 2 == 0 ? 3.5 : -3.5);
    pump(std::chrono::milliseconds(10));
  }
  EXPECT_EQ(values["phase"], "TARE");
  EXPECT_NE(values["tare_ready"], "true");
  for (int i = 0; i < 26 && values["tare_ready"] != "true"; ++i) {
    inputs(0.25);
    pump(std::chrono::milliseconds(10));
  }
  EXPECT_EQ(values["tare_ready"], "true");
  EXPECT_EQ(values["tare_quality"], "normal");
  EXPECT_EQ(values["tare_source"], "stddev_sliding");
  EXPECT_LT(std::stod(values["tare_std_2"]), 2.0);
  const auto success_file = values["tare_stats_file"];
  auto read = [&](const std::string & filename) {
      std::ifstream in(record_dir / filename);
      EXPECT_TRUE(in.is_open());
      std::string contents{std::istreambuf_iterator<char>{in}, std::istreambuf_iterator<char>{}};
      EXPECT_EQ(std::count(contents.begin(), contents.end(), '\n'), 7);
      return contents;
    };
  EXPECT_NE(read(success_file).find("TARE_READY"), std::string::npos);
  ASSERT_TRUE(request("stop").success);
  inputs(.25);
  ASSERT_TRUE(request("start").success);
  const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  int sample = 0;
  while (values["phase"] != "FAULT" && std::chrono::steady_clock::now() < until) {
    inputs(.25, sample++ % 2 == 0 ? .35 : -.35);
    pump(std::chrono::milliseconds(10));
  }
  EXPECT_EQ(values["reason"], "TARE_UNSTABLE");
  EXPECT_GT(std::stod(values["tare_std_3"]), .2);
  const auto failed_file = values["tare_stats_file"];
  EXPECT_NE(failed_file, success_file);
  const auto failed_record = read(failed_file);
  EXPECT_NE(failed_record.find("TARE_UNSTABLE"), std::string::npos);
  EXPECT_NE(failed_record.find(",Mx,N*m,"), std::string::npos);
  EXPECT_NE(failed_record.find(",true,"), std::string::npos);
  std::filesystem::remove(record_dir / success_file);
  std::filesystem::remove(record_dir / failed_file);
  const auto trace_file = values["tare_trace_file"];
  if (!trace_file.empty() && trace_file != "WRITE_FAILED") { std::filesystem::remove(record_dir / trace_file); }
  std::filesystem::remove(record_dir);
}
