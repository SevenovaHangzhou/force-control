#include "integ_wrench_compensation/backend.hpp"
#include "integ_wrench_compensation/node.hpp"

#include <gtest/gtest.h>

#include <functional>
#include <limits>
#include <map>
#include <thread>

#include "lifecycle_msgs/msg/state.hpp"
#include "rosgraph_msgs/msg/clock.hpp"

namespace iw = integ_wrench_compensation;
using Status = diagnostic_msgs::msg::DiagnosticStatus;
using Wrench = geometry_msgs::msg::WrenchStamped;
using SensorState = control_msgs::msg::DynamicJointState;
using Joints = sensor_msgs::msg::JointState;

class WrenchNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  static rclcpp::NodeOptions options(
    double timeout_ms = 500.0, bool observation_only = false, bool raw = false)
  {
    rclcpp::NodeOptions result;
    result.use_intra_process_comms(true).enable_rosout(false);
    std::vector<rclcpp::Parameter> parameters{
      {"channels", std::vector<std::string>{"channel_a", "channel_b"}},
      {"joint_names", std::vector<std::string>{"axis_a", "axis_b"}},
      {"joint_state_topic", "/wrench_fixture/joints"},
      {"input_timeout_ms", timeout_ms},
      {"diagnostic_period_ms", 5}};
    if (observation_only) {
      parameters[1] = rclcpp::Parameter("joint_names", std::vector<std::string>{});
      parameters[2] = rclcpp::Parameter("joint_state_topic", "");
      parameters.emplace_back("observation_only", true);
    }
    for (const auto & id : {"a", "b"}) {
      const auto prefix = std::string("channels.channel_") + id + ".";
      parameters.emplace_back(prefix + "sensor_frame", std::string("sensor_") + id);
      parameters.emplace_back(prefix + "sensor_name", std::string("sensor_") + id);
      parameters.emplace_back(prefix + "counter_interface",
        raw ? std::string("sensor_") + id + "/sample_counter_raw" : "sample_counter");
      if (raw) {
        std::vector<std::string> interfaces;
        for (int axis = 1; axis <= 6; ++axis) {
          interfaces.push_back(std::string("sensor_") + id + "/raw_" + std::to_string(axis));
        }
        parameters.emplace_back(prefix + "raw_value_interfaces", interfaces);
      }
      parameters.emplace_back(
        prefix + "wrench_topic", std::string("/wrench_fixture/") + id + "/wrench");
      parameters.emplace_back(
        prefix + "state_topic", std::string("/wrench_fixture/") + id + "/state");
    }
    parameters.emplace_back("channels.channel_a.tcp_frame", "tcp_a");
    result.parameter_overrides(parameters);
    return result;
  }

  void start(double timeout_ms = 500.0, bool observation_only = false, bool raw = false)
  {
    node = std::make_shared<iw::WrenchCompensationNode>(options(timeout_ms, observation_only, raw));
    client = std::make_shared<rclcpp::Node>(
      "wrench_test_client",
      rclcpp::NodeOptions().use_intra_process_comms(true).enable_rosout(false));
    executor.add_node(node->get_node_base_interface());
    executor.add_node(client);
    diagnostics = client->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/wrench_compensation/diagnostics", rclcpp::QoS(1).reliable(),
      [this](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr message) {
        for (const auto & status : message->status) {
          statuses[status.name.substr(status.name.find_last_of('/') + 1)] = status;
        }
      });
    joint_publisher =
      client->create_publisher<Joints>("/wrench_fixture/joints", rclcpp::SensorDataQoS());
    for (const auto & id : {"a", "b"}) {
      wrench_publishers[id] = client->create_publisher<Wrench>(
        std::string("/wrench_fixture/") + id + "/wrench", rclcpp::SensorDataQoS());
      state_publishers[id] = client->create_publisher<SensorState>(
        std::string("/wrench_fixture/") + id + "/state", rclcpp::SensorDataQoS());
      outputs.push_back(client->create_subscription<Wrench>(
        std::string("/wrench_compensation/channels/channel_") + id + "/external_wrench",
        rclcpp::SensorDataQoS(), [this](Wrench::ConstSharedPtr) { ++wrench_outputs; }));
      measured_wrench_subscriptions.push_back(client->create_subscription<Wrench>(
        std::string("/wrench_compensation/channels/channel_") + id + "/measured_wrench",
        rclcpp::SensorDataQoS(), [this, id](Wrench::ConstSharedPtr message) {
          measured_wrenches[id].push_back(*message);
        }));
      measured_state_subscriptions.push_back(client->create_subscription<SensorState>(
        std::string("/wrench_compensation/channels/channel_") + id + "/measured_state",
        rclcpp::SensorDataQoS(), [this, id](SensorState::ConstSharedPtr message) {
          measured_states[id].push_back(*message);
        }));
    }
    outputs.push_back(client->create_subscription<Wrench>(
      "/wrench_compensation/channels/channel_a/external_wrench_tcp", rclcpp::SensorDataQoS(),
      [this](Wrench::ConstSharedPtr) { ++wrench_outputs; }));
    ASSERT_EQ(node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    ASSERT_EQ(node->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  }

  void TearDown() override
  {
    if (node) {
      if (node->get_current_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED) {
        node->shutdown();
      }
      executor.remove_node(node->get_node_base_interface());
    }
    if (client) {
      executor.remove_node(client);
    }
  }

  bool wait(const std::function<bool()> & predicate)
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    do {
      executor.spin_some();
      if (predicate()) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    } while (std::chrono::steady_clock::now() < deadline);
    return false;
  }

  bool status_is(const std::string & channel, const std::string & expected)
  {
    return wait([&]() { return statuses[channel].message == expected; });
  }

  std::string field(const std::string & channel, const std::string & key)
  {
    for (const auto & item : statuses[channel].values) {
      if (item.key == key) {
        return item.value;
      }
    }
    return "";
  }

  Wrench wrench(const std::string & id)
  {
    Wrench message;
    message.header.stamp = node->now();
    message.header.frame_id = "sensor_" + id;
    message.wrench.force.x = 7.0;
    message.wrench.torque.y = 0.3;
    return message;
  }

  SensorState state(const std::string & id, double counter)
  {
    SensorState message;
    message.header.stamp = node->now();
    message.header.frame_id = "sensor_" + id;
    message.joint_names = {"sensor_" + id};
    message.interface_values.resize(1);
    message.interface_values[0].interface_names = {"reserved", "sample_counter"};
    message.interface_values[0].values = {0, counter};
    return message;
  }

  SensorState raw_state(const std::string & id, double counter)
  {
    SensorState message;
    message.header.stamp = node->now();
    const auto sensor = "sensor_" + id;
    message.header.frame_id = sensor;
    message.joint_names = {"unrelated_component", sensor};
    message.interface_values.resize(2);
    message.interface_values[0].interface_names = {"unrelated_component/reserved"};
    message.interface_values[0].values = {-99};
    // The configured raw order must not depend on the incoming field order.
    message.interface_values[1].interface_names = {
      sensor + "/raw_4", sensor + "/sample_counter_raw", sensor + "/raw_1",
      sensor + "/raw_6", sensor + "/temperature_raw", sensor + "/raw_2",
      sensor + "/raw_5", sensor + "/raw_3"};
    message.interface_values[1].values = {104, counter, 101, 106, 24, 102, 105, 103};
    return message;
  }

  Joints joints()
  {
    Joints message;
    message.header.stamp = node->now();
    message.name = {"axis_b", "axis_a"};
    message.position = {0.2, 0.1};
    return message;
  }

  void inputs(const std::string & id = "a", double counter = 1.0)
  {
    joint_publisher->publish(joints());
    wrench_publishers.at(id)->publish(wrench(id));
    state_publishers.at(id)->publish(state(id, counter));
  }

  rclcpp::executors::SingleThreadedExecutor executor;
  std::shared_ptr<iw::WrenchCompensationNode> node;
  rclcpp::Node::SharedPtr client;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics;
  rclcpp::Publisher<Joints>::SharedPtr joint_publisher;
  std::map<std::string, rclcpp::Publisher<Wrench>::SharedPtr> wrench_publishers;
  std::map<std::string, rclcpp::Publisher<SensorState>::SharedPtr> state_publishers;
  std::vector<rclcpp::Subscription<Wrench>::SharedPtr> outputs;
  std::vector<rclcpp::Subscription<Wrench>::SharedPtr> measured_wrench_subscriptions;
  std::vector<rclcpp::Subscription<SensorState>::SharedPtr> measured_state_subscriptions;
  std::map<std::string, std::vector<Wrench>> measured_wrenches;
  std::map<std::string, std::vector<SensorState>> measured_states;
  std::map<std::string, Status> statuses;
  unsigned wrench_outputs{0};
};

TEST_F(WrenchNodeTest, MissingConfigurationDoesNotCreateInputsOrOutputs)
{
  node = std::make_shared<iw::WrenchCompensationNode>();
  EXPECT_EQ(node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(node->count_publishers("/wrench_compensation/channels/channel_a/external_wrench"), 0U);
  node.reset();
}

TEST_F(WrenchNodeTest, RequiredAgeAndUniqueChannelsAreValidated)
{
  for (const auto timeout : {0.0, -1.0, std::numeric_limits<double>::infinity()}) {
    auto candidate = std::make_shared<iw::WrenchCompensationNode>(options(timeout));
    EXPECT_EQ(candidate->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  }
  auto candidate = std::make_shared<iw::WrenchCompensationNode>(options());
  candidate->set_parameter(rclcpp::Parameter("channels", std::vector<std::string>{"same", "same"}));
  EXPECT_EQ(candidate->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(WrenchNodeTest, FailedConfigurationCanBeCorrectedAndReconfigured)
{
  auto candidate = std::make_shared<iw::WrenchCompensationNode>(options(0.0));
  EXPECT_EQ(candidate->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_TRUE(candidate->set_parameter(rclcpp::Parameter("input_timeout_ms", 500.0)).successful);
  EXPECT_EQ(candidate->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_FALSE(candidate->set_parameter(rclcpp::Parameter("input_timeout_ms", 400.0)).successful);
  EXPECT_EQ(candidate->cleanup().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_TRUE(candidate->set_parameter(rclcpp::Parameter("input_timeout_ms", 400.0)).successful);
  EXPECT_EQ(candidate->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
}

TEST_F(WrenchNodeTest, RemappedInputOutputFeedbackIsRejected)
{
  auto configuration = options();
  configuration.arguments(
    {"--ros-args", "-r",
     "/wrench_fixture/a/wrench:=/wrench_compensation/channels/channel_a/external_wrench"});
  auto candidate = std::make_shared<iw::WrenchCompensationNode>(configuration);
  EXPECT_EQ(candidate->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(WrenchNodeTest, SingleChannelHasNoImplicitSecondWrist)
{
  auto candidate = std::make_shared<iw::WrenchCompensationNode>(options());
  candidate->set_parameter(rclcpp::Parameter("channels", std::vector<std::string>{"channel_a"}));
  ASSERT_EQ(candidate->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(
    candidate->count_publishers("/wrench_compensation/channels/channel_a/external_wrench"), 1U);
  EXPECT_EQ(
    candidate->count_publishers("/wrench_compensation/channels/channel_b/external_wrench"), 0U);
  candidate->shutdown();
}

TEST_F(WrenchNodeTest, ActualRosInputsNeverBecomeUncompensatedOutput)
{
  start();
  inputs("a");
  inputs("b");
  ASSERT_TRUE(status_is("channel_a", "COMPENSATION_BACKEND_UNAVAILABLE"));
  ASSERT_TRUE(status_is("channel_b", "COMPENSATION_BACKEND_UNAVAILABLE"));
  EXPECT_EQ(field("channel_a", "output_valid"), "false");
  EXPECT_EQ(field("channel_a", "alignment"), "not_implemented");
  EXPECT_EQ(field("channel_a", "calibration"), "not_loaded");
  EXPECT_EQ(wrench_outputs, 0U);
  // 夹具没有配置模型、标定和负载资源：工厂拒绝构造，原因指向缺的资源。
  EXPECT_EQ(field("channel_a", "backend_reason"), "MODEL_RESOURCE_NOT_CONFIGURED");
}

TEST_F(WrenchNodeTest, BackendFactoryRejectsResourcesItCannotRead)
{
  iw::BackendConfiguration configuration;
  configuration.sensor_name = "sensor_a";
  configuration.sensor_frame = "sensor_a";
  configuration.joint_names = {"axis_a", "axis_b"};
  configuration.model_resource = "unverified-model";
  configuration.calibration_resource = "unverified-calibration";
  configuration.payload_resource = "unverified-payload";
  std::string reason;
  EXPECT_EQ(iw::create_backend(configuration, reason), nullptr);
  EXPECT_EQ(reason, "MODEL_RESOURCE_UNREADABLE");
}

// 2026-12-02 功能实现后的采样契约（原测试固定的是未实现时的默认拒绝）：
// 同一 broadcaster 同一次 update 发出的 state 与 wrench 时间戳完全相等，以此绑定；
// 仅仅时间接近、计数较新，或拿最新一帧关节反馈顶替，都不成立。详见 test_backend.cpp。
TEST_F(WrenchNodeTest, NearbyStampRecentCounterAndLatestJointAreNotProofOfAlignment)
{
  const iw::WrenchObservation source{1000000, 1, {1, 2, 3, 4, 5, 6}};
  std::string reason;
  const std::vector<iw::CounterObservation> nearby{{999999, 1, 123}, {1000001, 1, 124}};
  EXPECT_FALSE(iw::bind_source_sample(source, nearby, reason));
  EXPECT_EQ(reason, "NO_COUNTER_FROM_SAME_UPDATE");
  const std::vector<iw::CounterObservation> other_session{{1000000, 2, 123}};
  EXPECT_FALSE(iw::bind_source_sample(source, other_session, reason));
  // 同周期计数只有一条、前面没有别的计数：不知道这个样本被保持了多久，也不绑定。
  const std::vector<iw::CounterObservation> first_after_activation{{1000000, 1, 123}};
  EXPECT_FALSE(iw::bind_source_sample(source, first_after_activation, reason));
  EXPECT_EQ(reason, "SAMPLE_FIRST_APPEARANCE_NOT_IN_HISTORY");
  const std::vector<iw::CounterObservation> same_update{{999000, 1, 122}, {1000000, 1, 123}};
  const auto bound = iw::bind_source_sample(source, same_update, reason);
  ASSERT_TRUE(bound);
  EXPECT_EQ(bound->sample_counter, 123U);
  EXPECT_EQ(bound->first_seen_stamp_ns, 1000000);
  const std::vector<iw::ActualJointObservation> only_older{
    {999000, 1, {"axis_a"}, {0.2}, {0.0}}};
  EXPECT_FALSE(iw::align_actual_joints(*bound, only_older, {"axis_a"}, reason));
  EXPECT_EQ(reason, "JOINT_FEEDBACK_NOT_YET_AT_SOURCE_TIME");
}

TEST_F(WrenchNodeTest, SourceHistoriesStayBoundedAndResetWithTheRun)
{
  start();
  for (int counter = 1; counter <= 24; ++counter) {
    inputs("a", counter);
    executor.spin_some();
  }
  ASSERT_TRUE(status_is("channel_a", "COMPENSATION_BACKEND_UNAVAILABLE"));
  EXPECT_LE(std::stoul(field("channel_a", "counter_history_size")), 8U);
  EXPECT_LE(std::stoul(field("channel_a", "joint_history_size")), 8U);
  const auto generation = std::stoul(field("channel_a", "session_generation"));
  node->deactivate(); node->activate();
  ASSERT_TRUE(status_is("channel_a", "WAITING_FOR_INPUT"));
  EXPECT_EQ(field("channel_a", "counter_history_size"), "0");
  EXPECT_EQ(field("channel_a", "joint_history_size"), "0");
  EXPECT_GT(std::stoul(field("channel_a", "session_generation")), generation);
  EXPECT_EQ(wrench_outputs, 0U);
}

TEST_F(WrenchNodeTest, InvalidFrameAndNonfiniteWrenchAffectOnlyOneChannel)
{
  start();
  inputs("b");
  auto bad = wrench("a");
  bad.header.frame_id = "wrong_frame";
  wrench_publishers.at("a")->publish(bad);
  ASSERT_TRUE(status_is("channel_a", "INVALID_INPUT"));
  EXPECT_TRUE(status_is("channel_b", "COMPENSATION_BACKEND_UNAVAILABLE"));
  bad = wrench("a");
  bad.wrench.torque.z = std::numeric_limits<double>::quiet_NaN();
  wrench_publishers.at("a")->publish(bad);
  EXPECT_TRUE(wait([&]() { return field("channel_a", "wrench_rejected") == "2"; }));
  EXPECT_TRUE(measured_wrenches["a"].empty());
  EXPECT_EQ(measured_wrenches["b"].size(), 1U);
  EXPECT_EQ(wrench_outputs, 0U);
}

TEST_F(WrenchNodeTest, OldFutureAndDuplicateTimestampsAreRejected)
{
  start();
  auto sample = wrench("a");
  sample.header.stamp = node->now() - rclcpp::Duration::from_seconds(1);
  wrench_publishers.at("a")->publish(sample);
  EXPECT_TRUE(status_is("channel_a", "INVALID_INPUT"));
  sample.header.stamp = node->now() + rclcpp::Duration::from_seconds(1);
  wrench_publishers.at("a")->publish(sample);
  EXPECT_TRUE(wait([&]() { return field("channel_a", "wrench_rejected") == "2"; }));
  sample = wrench("a");
  wrench_publishers.at("a")->publish(sample);
  EXPECT_TRUE(wait([&]() { return field("channel_a", "wrench_samples") == "1"; }));
  wrench_publishers.at("a")->publish(sample);
  EXPECT_TRUE(wait([&]() { return field("channel_a", "wrench_rejected") == "3"; }));
  EXPECT_EQ(measured_wrenches["a"].size(), 1U);
}

TEST_F(WrenchNodeTest, MissingJointAndInvalidCounterAreReported)
{
  start();
  auto bad_joints = joints();
  bad_joints.name[0] = "unknown_axis";
  joint_publisher->publish(bad_joints);
  ASSERT_TRUE(status_is("channel_a", "INVALID_INPUT"));
  EXPECT_EQ(field("channel_a", "joint_input"), "invalid_joint_state");
  joint_publisher->publish(joints());
  state_publishers.at("a")->publish(state("a", 1.5));
  EXPECT_TRUE(wait([&]() { return field("channel_a", "state_rejected") == "1"; }));
}

TEST_F(WrenchNodeTest, InputLossExpiresWithoutPublishingZero)
{
  start(60.0);
  inputs();
  ASSERT_TRUE(status_is("channel_a", "COMPENSATION_BACKEND_UNAVAILABLE"));
  ASSERT_TRUE(status_is("channel_a", "STALE_INPUT"));
  EXPECT_EQ(wrench_outputs, 0U);
}

TEST_F(WrenchNodeTest, RepeatedCounterCannotRefreshIndependentSampleAge)
{
  start(60.0);
  inputs();
  ASSERT_TRUE(status_is("channel_a", "COMPENSATION_BACKEND_UNAVAILABLE"));
  const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(110);
  while (std::chrono::steady_clock::now() < end) {
    inputs();
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  EXPECT_TRUE(status_is("channel_a", "STALE_INPUT"));
  EXPECT_NE(field("channel_a", "duplicate_counter_samples"), "0");
  EXPECT_EQ(wrench_outputs, 0U);
}

TEST_F(WrenchNodeTest, CounterDecreaseLatchesUntilReactivation)
{
  start();
  inputs("a", 5);
  ASSERT_TRUE(status_is("channel_a", "COMPENSATION_BACKEND_UNAVAILABLE"));
  inputs("a", 2);
  ASSERT_TRUE(status_is("channel_a", "COUNTER_RESET_REQUIRES_REACTIVATION"));
  node->deactivate();
  node->activate();
  inputs("a", 3);
  EXPECT_TRUE(status_is("channel_a", "COMPENSATION_BACKEND_UNAVAILABLE"));
}

TEST_F(WrenchNodeTest, DeactivationDropsSnapshotsAndCleanupReleasesEndpoints)
{
  start();
  inputs();
  ASSERT_TRUE(status_is("channel_a", "COMPENSATION_BACKEND_UNAVAILABLE"));
  const auto old = wrench("a");
  ASSERT_EQ(node->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  inputs();
  ASSERT_TRUE(status_is("channel_a", "INACTIVE"));
  ASSERT_EQ(node->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  ASSERT_TRUE(status_is("channel_a", "WAITING_FOR_INPUT"));
  wrench_publishers.at("a")->publish(old);
  ASSERT_TRUE(status_is("channel_a", "INVALID_INPUT"));
  node->deactivate();
  node->cleanup();
  EXPECT_TRUE(wait([&]() { return wrench_publishers.at("a")->get_subscription_count() == 0U; }));
  EXPECT_EQ(wrench_outputs, 0U);
}

TEST_F(WrenchNodeTest, SimulationClockRewindDropsPriorRunSnapshots)
{
  start();
  node->deactivate();
  node->cleanup();
  ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("use_sim_time", true)).successful);
  auto clock = client->create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS());
  rosgraph_msgs::msg::Clock message;
  message.clock.sec = 100;
  ASSERT_TRUE(wait([&]() {
    clock->publish(message);
    return node->now().nanoseconds() == 100000000000LL;
  }));
  node->configure();
  node->activate();
  inputs();
  ASSERT_TRUE(status_is("channel_a", "COMPENSATION_BACKEND_UNAVAILABLE"));
  message.clock.sec = 90;
  ASSERT_TRUE(wait([&]() {
    clock->publish(message);
    return field("channel_a", "clock_resets") == "1";
  }));
  ASSERT_TRUE(status_is("channel_a", "WAITING_FOR_INPUT"));
  EXPECT_EQ(field("channel_a", "wrench_samples"), "0");
  inputs();
  EXPECT_TRUE(status_is("channel_a", "COMPENSATION_BACKEND_UNAVAILABLE"));
  EXPECT_EQ(wrench_outputs, 0U);
}

TEST_F(WrenchNodeTest, ObservationOnlyReadsBothRawChannelsWithoutJointOrWrench)
{
  start(500.0, true, true);
  EXPECT_EQ(joint_publisher->get_subscription_count(), 0U);
  ASSERT_TRUE(status_is("channel_a", "OBSERVATION_ONLY"));
  EXPECT_EQ(field("channel_a", "raw_input_valid"), "false");
  EXPECT_EQ(field("channel_a", "raw_1"), "unavailable");
  EXPECT_EQ(field("channel_a", "backend"), "disabled_observation_only");
  EXPECT_EQ(field("channel_a", "backend_reason"), "OBSERVATION_ONLY");
  const auto a = raw_state("a", 11);
  const auto b = raw_state("b", 21);
  state_publishers.at("a")->publish(a);
  state_publishers.at("b")->publish(b);
  ASSERT_TRUE(wait([&]() {
    return measured_states["a"].size() == 1U && measured_states["b"].size() == 1U &&
           field("channel_a", "raw_input_valid") == "true" &&
           field("channel_b", "raw_input_valid") == "true";
  }));
  for (const auto & id : {"a", "b"}) {
    const auto & source = std::string(id) == "a" ? a : b;
    const auto & output = measured_states[id].front();
    EXPECT_EQ(output.header, source.header);
    EXPECT_EQ(output.joint_names, (std::vector<std::string>{"sensor_" + std::string(id)}));
    ASSERT_EQ(output.interface_values.size(), 1U);
    EXPECT_EQ(output.interface_values.front(), source.interface_values[1]);
    const auto channel = "channel_" + std::string(id);
    for (int axis = 1; axis <= 6; ++axis) {
      EXPECT_DOUBLE_EQ(std::stod(field(channel, "raw_" + std::to_string(axis))), 100 + axis);
      EXPECT_EQ(field(channel, "raw_interface_" + std::to_string(axis)),
        "sensor_" + std::string(id) + "/raw_" + std::to_string(axis));
    }
    EXPECT_GE(std::stod(field(channel, "raw_source_age_ms")), 0);
    EXPECT_GE(std::stod(field(channel, "raw_receive_age_ms")), 0);
    EXPECT_EQ(field(channel, "measured_input_valid"), "false");
    EXPECT_EQ(field(channel, "output_valid"), "false");
    EXPECT_TRUE(measured_wrenches[id].empty());
  }
  EXPECT_EQ(wrench_outputs, 0U);
}

TEST_F(WrenchNodeTest, RawInterfaceConfigurationRequiresSixDistinctCompleteNames)
{
  const std::vector<std::string> valid{
    "sensor_a/raw_1", "sensor_a/raw_2", "sensor_a/raw_3",
    "sensor_a/raw_4", "sensor_a/raw_5", "sensor_a/raw_6"};
  std::vector<std::vector<std::string>> cases{{"sensor_a/raw_1"}};
  auto bad = valid;
  bad[5] = bad[0]; cases.push_back(bad);
  bad = valid; bad[5] = "raw_6"; cases.push_back(bad);
  bad = valid; bad[5] = ""; cases.push_back(bad);
  bad = valid; bad[5] = "sensor_a/sample_counter_raw"; cases.push_back(bad);
  for (const auto & interfaces : cases) {
    auto configuration = options(500.0, true, true);
    auto parameters = configuration.parameter_overrides();
    for (auto & parameter : parameters) {
      if (parameter.get_name() == "channels.channel_a.raw_value_interfaces") {
        parameter = rclcpp::Parameter(parameter.get_name(), interfaces);
      }
    }
    configuration.parameter_overrides(parameters);
    auto candidate = std::make_shared<iw::WrenchCompensationNode>(configuration);
    EXPECT_EQ(candidate->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
    EXPECT_EQ(candidate->count_publishers("/wrench_compensation/channels/channel_a/measured_state"), 0U);
  }
}

TEST_F(WrenchNodeTest, MissingNonfiniteAndAmbiguousRawFieldsDoNotPublishObservations)
{
  start(500.0, true, true);
  state_publishers.at("b")->publish(raw_state("b", 1));
  ASSERT_TRUE(wait([&]() { return field("channel_b", "raw_input_valid") == "true"; }));
  auto missing = raw_state("a", 1);
  missing.interface_values[1].interface_names.pop_back();
  missing.interface_values[1].values.pop_back();
  state_publishers.at("a")->publish(missing);
  ASSERT_TRUE(wait([&]() { return field("channel_a", "state_rejected") == "1"; }));
  auto nonfinite = raw_state("a", 2);
  nonfinite.interface_values[1].values[2] = std::numeric_limits<double>::quiet_NaN();
  state_publishers.at("a")->publish(nonfinite);
  ASSERT_TRUE(wait([&]() { return field("channel_a", "state_rejected") == "2"; }));
  auto duplicate = raw_state("a", 3);
  duplicate.interface_values[1].interface_names.push_back("sensor_a/raw_1");
  duplicate.interface_values[1].values.push_back(101);
  state_publishers.at("a")->publish(duplicate);
  ASSERT_TRUE(wait([&]() { return field("channel_a", "state_rejected") == "3"; }));
  auto wrong_frame = raw_state("a", 4);
  wrong_frame.header.frame_id = "wrong_frame";
  state_publishers.at("a")->publish(wrong_frame);
  ASSERT_TRUE(wait([&]() { return field("channel_a", "state_rejected") == "4"; }));
  EXPECT_EQ(field("channel_a", "raw_input_valid"), "false");
  EXPECT_EQ(field("channel_a", "raw_1"), "unavailable");
  EXPECT_EQ(field("channel_b", "raw_input_valid"), "true");
  EXPECT_TRUE(measured_states["a"].empty());
  EXPECT_TRUE(measured_wrenches["a"].empty());
  EXPECT_EQ(wrench_outputs, 0U);
}

TEST_F(WrenchNodeTest, RepeatedRawCounterCannotRepublishOrRefreshSampleAge)
{
  start(60.0, true, true);
  const auto first = raw_state("a", 5);
  state_publishers.at("a")->publish(first);
  ASSERT_TRUE(wait([&]() {
    return measured_states["a"].size() == 1U && field("channel_a", "raw_input_valid") == "true";
  }));
  const auto source_stamp = field("channel_a", "raw_source_stamp_ns");
  const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(110);
  while (std::chrono::steady_clock::now() < end) {
    auto duplicate = raw_state("a", 5);
    duplicate.interface_values[1].values[2] = 999;
    state_publishers.at("a")->publish(duplicate);
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  ASSERT_TRUE(wait([&]() { return field("channel_a", "raw_input_valid") == "false"; }));
  EXPECT_EQ(measured_states["a"].size(), 1U);
  EXPECT_EQ(field("channel_a", "raw_source_stamp_ns"), source_stamp);
  EXPECT_DOUBLE_EQ(std::stod(field("channel_a", "raw_1")), 101);
  EXPECT_GT(std::stod(field("channel_a", "raw_source_age_ms")), 60);
  EXPECT_GT(std::stod(field("channel_a", "raw_receive_age_ms")), 60);
  EXPECT_NE(field("channel_a", "duplicate_counter_samples"), "0");
  state_publishers.at("a")->publish(raw_state("a", 6));
  ASSERT_TRUE(wait([&]() {
    return measured_states["a"].size() == 2U && field("channel_a", "raw_input_valid") == "true";
  }));
  EXPECT_EQ(wrench_outputs, 0U);
}

TEST_F(WrenchNodeTest, RawCounterDecreaseLatchesAndOnlyReactivationClearsIt)
{
  start(500.0, true, true);
  state_publishers.at("a")->publish(raw_state("a", 10));
  ASSERT_TRUE(wait([&]() {
    return measured_states["a"].size() == 1U && field("channel_a", "raw_input_valid") == "true";
  }));
  state_publishers.at("a")->publish(raw_state("a", 2));
  ASSERT_TRUE(wait([&]() { return field("channel_a", "raw_input_valid") == "false"; }));
  state_publishers.at("a")->publish(raw_state("a", 11));
  ASSERT_TRUE(wait([&]() { return field("channel_a", "sample_counter") == "11"; }));
  EXPECT_EQ(field("channel_a", "raw_input_valid"), "false");
  EXPECT_EQ(measured_states["a"].size(), 1U);
  node->deactivate(); node->activate();
  state_publishers.at("a")->publish(raw_state("a", 3));
  ASSERT_TRUE(wait([&]() {
    return measured_states["a"].size() == 2U && field("channel_a", "raw_input_valid") == "true";
  }));
  EXPECT_EQ(wrench_outputs, 0U);
}

TEST_F(WrenchNodeTest, SiObservationPreservesBothSourcesWithoutOtherInputsOrBackend)
{
  start();
  for (const auto & id : {"a", "b"}) {
    auto source = wrench(id);
    source.wrench.force.y = -2.1;
    source.wrench.force.z = 3.2;
    source.wrench.torque.x = -0.4;
    source.wrench.torque.z = 0.6;
    wrench_publishers.at(id)->publish(source);
    const auto channel = std::string("channel_") + id;
    ASSERT_TRUE(wait([&]() {
      return measured_wrenches[id].size() == 1U && field(channel, "measured_input_valid") == "true";
    }));
    EXPECT_EQ(measured_wrenches[id].front(), source);
    EXPECT_DOUBLE_EQ(std::stod(field(channel, "measured_Fx_N")), 7.0);
    EXPECT_DOUBLE_EQ(std::stod(field(channel, "measured_Fy_N")), -2.1);
    EXPECT_DOUBLE_EQ(std::stod(field(channel, "measured_Fz_N")), 3.2);
    EXPECT_DOUBLE_EQ(std::stod(field(channel, "measured_Mx_Nm")), -0.4);
    EXPECT_DOUBLE_EQ(std::stod(field(channel, "measured_My_Nm")), 0.3);
    EXPECT_DOUBLE_EQ(std::stod(field(channel, "measured_Mz_Nm")), 0.6);
    EXPECT_GE(std::stod(field(channel, "measured_source_age_ms")), 0);
    EXPECT_GE(std::stod(field(channel, "measured_receive_age_ms")), 0);
    EXPECT_EQ(field(channel, "output_valid"), "false");
  }
  EXPECT_EQ(wrench_outputs, 0U);
}

TEST_F(WrenchNodeTest, LostRawAndSiInputsExpireWithoutZeroOrRepeatedOutput)
{
  start(60.0, true, true);
  state_publishers.at("a")->publish(raw_state("a", 1));
  wrench_publishers.at("a")->publish(wrench("a"));
  ASSERT_TRUE(wait([&]() {
    return field("channel_a", "raw_input_valid") == "true" &&
           field("channel_a", "measured_input_valid") == "true";
  }));
  ASSERT_TRUE(wait([&]() {
    return field("channel_a", "raw_input_valid") == "false" &&
           field("channel_a", "measured_input_valid") == "false";
  }));
  EXPECT_EQ(measured_states["a"].size(), 1U);
  EXPECT_EQ(measured_wrenches["a"].size(), 1U);
  EXPECT_DOUBLE_EQ(std::stod(field("channel_a", "raw_1")), 101);
  EXPECT_DOUBLE_EQ(std::stod(field("channel_a", "measured_Fx_N")), 7.0);
  EXPECT_EQ(field("channel_a", "output_valid"), "false");
  EXPECT_EQ(wrench_outputs, 0U);
}

TEST_F(WrenchNodeTest, ObservationLifecycleDropsOldSamplesAndReleasesAllEndpoints)
{
  start(500.0, true, true);
  EXPECT_EQ(node->count_publishers("/wrench_compensation/channels/channel_a/external_wrench"), 0U);
  EXPECT_EQ(node->count_publishers("/wrench_compensation/channels/channel_a/external_wrench_tcp"), 0U);
  EXPECT_EQ(joint_publisher->get_subscription_count(), 0U);
  EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("observation_only", false)).successful);
  const auto old_state = raw_state("a", 1);
  const auto old_wrench = wrench("a");
  state_publishers.at("a")->publish(old_state);
  wrench_publishers.at("a")->publish(old_wrench);
  ASSERT_TRUE(wait([&]() {
    return measured_states["a"].size() == 1U && measured_wrenches["a"].size() == 1U;
  }));
  ASSERT_EQ(node->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  state_publishers.at("a")->publish(raw_state("a", 2));
  wrench_publishers.at("a")->publish(wrench("a"));
  ASSERT_TRUE(status_is("channel_a", "INACTIVE"));
  executor.spin_some();
  EXPECT_EQ(measured_states["a"].size(), 1U);
  EXPECT_EQ(measured_wrenches["a"].size(), 1U);
  EXPECT_EQ(field("channel_a", "raw_input_valid"), "false");
  EXPECT_EQ(field("channel_a", "measured_input_valid"), "false");
  ASSERT_EQ(node->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  state_publishers.at("a")->publish(old_state);
  wrench_publishers.at("a")->publish(old_wrench);
  ASSERT_TRUE(wait([&]() {
    return field("channel_a", "state_rejected") == "1" &&
           field("channel_a", "wrench_rejected") == "1";
  }));
  EXPECT_EQ(measured_states["a"].size(), 1U);
  EXPECT_EQ(measured_wrenches["a"].size(), 1U);
  node->deactivate(); node->cleanup();
  EXPECT_TRUE(wait([&]() {
    return state_publishers.at("a")->get_subscription_count() == 0U &&
           wrench_publishers.at("a")->get_subscription_count() == 0U;
  }));
  EXPECT_EQ(node->count_publishers("/wrench_compensation/channels/channel_a/measured_state"), 0U);
  EXPECT_EQ(node->count_publishers("/wrench_compensation/channels/channel_a/measured_wrench"), 0U);
  ASSERT_EQ(node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(node->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  state_publishers.at("a")->publish(raw_state("a", 3));
  ASSERT_TRUE(wait([&]() { return measured_states["a"].size() == 2U; }));
  ASSERT_EQ(node->shutdown().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED);
  EXPECT_EQ(node->count_publishers("/wrench_compensation/channels/channel_a/measured_state"), 0U);
  EXPECT_EQ(node->count_publishers("/wrench_compensation/channels/channel_a/measured_wrench"), 0U);
  EXPECT_EQ(wrench_outputs, 0U);
}

TEST_F(WrenchNodeTest, MeasuredEndpointsCannotAliasInputsEvenThroughRemapping)
{
  for (const auto & suffix : {"measured_wrench", "measured_state"}) {
    auto configuration = options(500.0, true, true);
    configuration.arguments({"--ros-args", "-r", std::string("/wrench_fixture/a/") +
      (std::string(suffix) == "measured_wrench" ? "wrench" : "state") +
      ":=/wrench_compensation/channels/channel_a/" + suffix});
    auto candidate = std::make_shared<iw::WrenchCompensationNode>(configuration);
    EXPECT_EQ(candidate->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  }
}
