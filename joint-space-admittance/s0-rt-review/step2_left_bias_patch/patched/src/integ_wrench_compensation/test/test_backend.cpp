// 净外力后端（W01–W05、W07、W08）的纯 C++ 测试，不需要 ROS 运行时。
// 期望值来自 fixtures/golden_left_chain.hpp：由已测 Python 节点和 hashlib 独立算出。
#include "integ_wrench_compensation/backend.hpp"
#include "integ_wrench_compensation/detail/resources.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <functional>
#include <fstream>
#include <random>
#include <sstream>
#include <thread>

#include <unistd.h>

#include "golden_left_chain.hpp"

#ifndef WRENCH_TEST_FIXTURES
#error "WRENCH_TEST_FIXTURES must point at test/fixtures"
#endif

namespace iw = integ_wrench_compensation;
namespace fs = std::filesystem;
using Wrench6 = std::array<double, 6>;

namespace
{

constexpr std::int64_t kMillisecond = 1000000LL;
const std::vector<std::string> kJoints{"left_joint1", "left_joint2", "left_joint3", "left_joint4",
  "left_joint5", "left_joint6", "left_joint7"};
const Wrench6 kBias{2.36, 6.21, 28.9, -0.19, 0.85, 0.80};

std::string fixture_urdf()
{
  return iw::detail::read_file(std::string(WRENCH_TEST_FIXTURES) + "/left_sensor_chain.urdf");
}

void write(const fs::path & path, const std::string & text)
{
  std::ofstream stream(path, std::ios::binary | std::ios::trunc);
  stream << text;
}

std::string status(const iw::CompensationBackend & backend, const std::string & key)
{
  for (const auto & item : backend.session_status()) {
    if (item.first == key) {
      return item.second;
    }
  }
  return "<missing>";
}

double angle_between_deg(const golden::Pose & a, const golden::Pose & b)
{
  const double dot = a.down[0] * b.down[0] + a.down[1] * b.down[1] + a.down[2] * b.down[2];
  return std::acos(std::max(-1.0, std::min(1.0, dot))) * 180.0 / std::acos(-1.0);
}

// 临时目录里的一套资源：模型、标定、负载。各项内容可以在写盘前改。
struct Workspace
{
  fs::path root;
  std::string urdf{fixture_urdf()};
  std::string sensor_frame{"left_ft_sensor_link"};
  std::string calibration_sensor_frame{"left_ft_sensor_link"};
  std::string calibration_sensor_name{"left_wrist_force_sensor"};
  std::string model_hash{golden::kFixtureModelDigest};
  double mass{golden::kMassKg};
  std::array<double, 3> com{golden::kCenterOfMassM};
  bool fit_approved{false};
  std::string engineering{
    R"("engineering_validation":{"limits":{"force_N":5.0,"torque_Nm":3.0},)"
    R"("holdout_rms":{"force_N":3.71,"torque_Nm":1.85}},)"};
  std::string payload{R"({"payload_id":"none","mass_kg":0.0})"};
  std::string tcp_frame;
  std::vector<std::string> joint_names{kJoints};

  Workspace()
  {
    static int serial = 0;
    root = fs::temp_directory_path() /
      ("wrench_backend_test_" + std::to_string(::getpid()) + "_" + std::to_string(++serial));
    fs::remove_all(root);
    fs::create_directories(root);
  }
  ~Workspace() { std::error_code ignored; fs::remove_all(root, ignored); }

  std::string calibration_json() const
  {
    std::ostringstream out;
    out.precision(17);
    out << "{\"sensor_frame\":\"" << calibration_sensor_frame << "\",";
    if (!calibration_sensor_name.empty()) {
      out << "\"sensor_name\":\"" << calibration_sensor_name << "\",";
    }
    out << "\"sensor_serial\":\"1000001\",\"ring_position\":18,\"mass_kg\":" << mass
        << ",\"center_of_mass_sensor_m\":[" << com[0] << "," << com[1] << "," << com[2] << "],"
        << engineering << "\"runtime_urdf_sha256\":\"" << model_hash << "\",\"fit_approved\":"
        << (fit_approved ? "true" : "false") << "}";
    return out.str();
  }

  iw::BackendConfiguration configuration() const
  {
    write(root / "model.urdf", urdf);
    write(root / "calibration.json", calibration_json());
    write(root / "payload.json", payload);
    iw::BackendConfiguration c;
    c.sensor_name = "left_wrist_force_sensor";
    c.sensor_frame = sensor_frame;
    c.tcp_frame = tcp_frame;
    c.joint_names = joint_names;
    c.model_resource = (root / "model.urdf").string();
    c.calibration_resource = (root / "calibration.json").string();
    c.payload_resource = (root / "payload.json").string();
    return c;
  }

  std::unique_ptr<iw::CompensationBackend> create(std::string & reason) const
  {
    return iw::create_backend(configuration(), reason);
  }

  std::vector<fs::path> records() const
  {
    std::vector<fs::path> out;
    if (fs::is_directory(root / "records")) {
      for (const auto & entry : fs::directory_iterator(root / "records")) {
        out.push_back(entry.path());
      }
    }
    return out;
  }
};

// 按参考姿态合成读数：实测 = 参考重力 + 固定零偏 + 外力 + 噪声。
struct Feeder
{
  iw::CompensationBackend & backend;
  std::uint64_t generation{1};
  std::int64_t stamp_ns{1000000000LL};
  std::uint64_t counter{5000};
  Wrench6 external{};
  double force_noise{0.0};
  std::mt19937 random{7};

  iw::AlignedSample make(const golden::Pose & pose, std::int64_t step_ns = 2 * kMillisecond)
  {
    stamp_ns += step_ns;
    ++counter;
    iw::AlignedSample sample;
    sample.stamp_ns = stamp_ns;
    sample.sample_counter = counter;
    sample.generation = generation;
    sample.positions.assign(pose.q.begin(), pose.q.end());
    std::normal_distribution<double> noise(0.0, 1.0);
    for (std::size_t axis = 0; axis < 6U; ++axis) {
      sample.measured_wrench[axis] = pose.gravity[axis] + kBias[axis] + external[axis] +
        (axis < 3U ? force_noise * noise(random) : 0.0);
    }
    return sample;
  }

  iw::AlignedSample feed(const golden::Pose & pose, std::int64_t step_ns = 2 * kMillisecond)
  {
    const auto sample = make(pose, step_ns);
    backend.observe_preparation_sample(sample);
    return sample;
  }

  void feed_for(const golden::Pose & pose, double seconds, std::int64_t step_ns = 2 * kMillisecond)
  {
    const auto steps = static_cast<std::int64_t>(seconds * 1e9) / step_ns;
    for (std::int64_t i = 0; i < steps; ++i) {
      feed(pose, step_ns);
    }
  }

  bool confirm(std::string & reason) { return backend.request_bias_capture(reason); }

  // 走完一次正常的零偏采集。
  void freeze_bias(const golden::Pose & pose)
  {
    feed(pose);
    std::string reason;
    ASSERT_TRUE(backend.request_bias_capture(reason)) << reason;
    feed_for(pose, 5.1);
    ASSERT_TRUE(backend.qualified(generation, reason) || reason == "NEEDS_INDEPENDENT_VALIDATION")
      << reason << " / " << status(backend, "bias_capture");
  }
};

const golden::Pose & kHome = golden::kPoses[1];

const golden::Pose & pose_turned_from_home(double minimum_deg)
{
  for (const auto & pose : golden::kPoses) {
    if (angle_between_deg(kHome, pose) > minimum_deg) {
      return pose;
    }
  }
  throw std::logic_error("no reference pose is turned far enough");
}

}  // namespace

// ---- 资源读取 ------------------------------------------------------------

TEST(Resources, Sha256MatchesPublishedVectors)
{
  EXPECT_EQ(iw::detail::sha256_hex(""),
    "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
  EXPECT_EQ(iw::detail::sha256_hex("abc"),
    "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
  EXPECT_EQ(iw::detail::sha256_hex("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq"),
    "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");  // 跨两个分组
}

TEST(Resources, FixtureHashesMatchPythonReference)
{
  const auto text = fixture_urdf();
  EXPECT_EQ(iw::detail::sha256_hex(text), golden::kFixtureSha256);
  EXPECT_EQ(iw::detail::model_digest(text), golden::kFixtureModelDigest);
  // 与已测节点的 digest() 一致：首尾空白和换行风格不改变模型身份。
  std::string windows;
  for (const char c : text) {
    windows += c == '\n' ? std::string("\r\n") : std::string(1, c);
  }
  EXPECT_EQ(iw::detail::model_digest("\n  " + windows + " \t\n"), golden::kFixtureModelDigest);
  EXPECT_NE(iw::detail::model_digest(text + "<!-- changed -->"), golden::kFixtureModelDigest);
}

TEST(Resources, JsonAcceptsToolParametersAndRejectsMalformedText)
{
  const auto json = iw::detail::parse_json(
    R"({"mass_kg": 3.6268005438337103, "list": [0.5, -1e-3, 2E2], "ok": true, "none": null,)"
    R"( "text": "a\"b\u00e9\n", "nested": {"force_N": 5.0}})");
  EXPECT_EQ(json.at("mass_kg").as_number("mass"), 3.6268005438337103);
  EXPECT_EQ(json.at("list").as_vector3("list"), (std::array<double, 3>{0.5, -1e-3, 200.0}));
  EXPECT_TRUE(json.at("ok").as_bool("ok"));
  EXPECT_EQ(json.at("text").as_string("text"), "a\"b\xC3\xA9\n");
  EXPECT_EQ(json.at("nested").at("force_N").as_number("x"), 5.0);
  EXPECT_EQ(json.find("absent"), nullptr);
  EXPECT_THROW(json.at("absent"), std::runtime_error);
  EXPECT_THROW(json.at("ok").as_number("ok"), std::runtime_error);
  for (const char * bad : {"", "{", "{\"a\":1,}", "{\"a\":1} x", "{\"a\":1,\"a\":2}", "{\"a\":01}",
      "{\"a\":1e999}", "{\"a\":NaN}", "{\"a\":\"\\x\"}", "{'a':1}", "[1,2", "{\"a\":+1}"}) {
    EXPECT_THROW(iw::detail::parse_json(bad), std::runtime_error) << bad;
  }
}

TEST(Resources, UrdfReaderTakesOnlyDirectChildJoints)
{
  const auto joints = iw::detail::parse_urdf_joints(fixture_urdf());
  ASSERT_EQ(joints.size(), 11U);  // ros2_control 块里的两个同名 joint 不算
  EXPECT_EQ(joints[2].name, "left_joint1");
  EXPECT_EQ(joints[2].type, "revolute");
  EXPECT_EQ(joints[2].child, "left_link1");
  EXPECT_EQ(joints[2].rpy, (std::array<double, 3>{1.83259265359, 0.0, 0.0}));
  EXPECT_EQ(joints[2].axis, (std::array<double, 3>{0.0, 0.0, 1.0}));
  EXPECT_EQ(joints[1].type, "prismatic");
  EXPECT_EQ(joints.back().child, "left_ft_sensor_link");
}

TEST(Resources, UrdfReaderRejectsBrokenDocuments)
{
  const std::string head = "<robot name=\"r\">";
  for (const std::string & bad : {
      std::string("<robot name=\"r\">"),                                              // 未闭合
      head + "<joint name=\"j\" type=\"fixed\"><parent link=\"a\"/></joint></robot>",  // 没有 child
      head + "<joint type=\"fixed\"><parent link=\"a\"/><child link=\"b\"/></joint></robot>",
      head + "<joint name=\"j\" type=\"fixed\"><child link=\"b\"/><origin rpy=\"0 0\"/></joint></robot>",
      head + "<joint name=\"j\" type=\"fixed\"><child link=\"b\"/><origin rpy=\"0 0 x\"/></joint></robot>",
      head + "<joint name=\"j\" type=\"fixed\"><child link=\"b\"/></link></robot>",
      std::string("<model/>"), std::string("<robot/><robot/>")}) {
    EXPECT_THROW(iw::detail::parse_urdf_joints(bad), std::runtime_error) << bad;
  }
}

TEST(Resources, GravityDirectionMatchesTestedNode)
{
  const iw::detail::SensorChain chain(
    iw::detail::parse_urdf_joints(fixture_urdf()), "left_ft_sensor_link", kJoints);
  for (const auto & pose : golden::kPoses) {
    const auto down = chain.down(std::vector<double>(pose.q.begin(), pose.q.end()));
    for (std::size_t axis = 0; axis < 3U; ++axis) {
      EXPECT_NEAR(down[axis], pose.down[axis], 1e-14);
    }
  }
  // 关节名在配置里的顺序变了，结果不变：按名字取位置，不按位置序号。
  std::vector<std::string> shuffled{"left_joint7", "left_joint3", "left_joint1", "other_axis",
    "left_joint2", "left_joint6", "left_joint4", "left_joint5"};
  const iw::detail::SensorChain reordered(
    iw::detail::parse_urdf_joints(fixture_urdf()), "left_ft_sensor_link", shuffled);
  const auto & pose = golden::kPoses[5];
  const std::vector<double> q{pose.q[6], pose.q[2], pose.q[0], 123.0, pose.q[1], pose.q[5], pose.q[3], pose.q[4]};
  for (std::size_t axis = 0; axis < 3U; ++axis) {
    EXPECT_NEAR(reordered.down(q)[axis], pose.down[axis], 1e-14);
  }
}

TEST(Resources, ChainRejectsModelsItCannotVouchFor)
{
  const auto joints = iw::detail::parse_urdf_joints(fixture_urdf());
  const auto build = [](std::vector<iw::detail::UrdfJoint> list, const std::string & frame,
      const std::vector<std::string> & names) {
      return iw::detail::SensorChain(list, frame, names);
    };
  EXPECT_THROW(build(joints, "right_ft_sensor_link", kJoints), std::runtime_error);  // 链不存在
  auto fewer = kJoints;
  fewer.pop_back();
  EXPECT_THROW(build(joints, "left_ft_sensor_link", fewer), std::runtime_error);     // 链上关节未配置
  auto floating = joints;
  floating[9].type = "floating";
  EXPECT_THROW(build(floating, "left_ft_sensor_link", kJoints), std::runtime_error);
  auto zero_axis = joints;
  zero_axis[4].axis = {0.0, 0.0, 0.0};
  EXPECT_THROW(build(zero_axis, "left_ft_sensor_link", kJoints), std::runtime_error);
  auto loop = joints;
  loop[0].parent = "left_ft_sensor_link";
  EXPECT_THROW(build(loop, "left_ft_sensor_link", kJoints), std::runtime_error);
  auto twin = joints;
  twin.push_back(joints[3]);
  EXPECT_THROW(build(twin, "left_ft_sensor_link", kJoints), std::runtime_error);     // 同一 link 两个父关节
  auto scaled = joints;                                                              // 轴不是单位长度：归一化
  scaled[5].axis = {0.0, 0.0, 2.0};
  const auto & pose = golden::kPoses[3];
  const auto down = build(scaled, "left_ft_sensor_link", kJoints).down({pose.q.begin(), pose.q.end()});
  EXPECT_NEAR(down[1], pose.down[1], 1e-14);
}

// ---- W01 工厂 ------------------------------------------------------------

TEST(Factory, MissingOrUnreadableResourcesGiveNoBackend)
{
  std::string reason;
  iw::BackendConfiguration empty;
  EXPECT_EQ(iw::create_backend(empty, reason), nullptr);
  EXPECT_EQ(reason, "MODEL_RESOURCE_NOT_CONFIGURED");
  Workspace workspace;
  auto c = workspace.configuration();
  c.payload_resource.clear();
  EXPECT_EQ(iw::create_backend(c, reason), nullptr);
  EXPECT_EQ(reason, "PAYLOAD_RESOURCE_NOT_CONFIGURED");
  c = workspace.configuration();
  c.model_resource = (workspace.root / "absent.urdf").string();
  EXPECT_EQ(iw::create_backend(c, reason), nullptr);
  EXPECT_EQ(reason, "MODEL_RESOURCE_UNREADABLE");
  c = workspace.configuration();
  c.calibration_resource = (workspace.root / "absent.json").string();
  EXPECT_EQ(iw::create_backend(c, reason), nullptr);
  EXPECT_EQ(reason, "CALIBRATION_RESOURCE_UNREADABLE");
}

TEST(Factory, ConsistentResourcesGiveContentIdentities)
{
  Workspace workspace;
  std::string reason = "stale text";
  const auto backend = workspace.create(reason);
  ASSERT_NE(backend, nullptr) << reason;
  EXPECT_TRUE(reason.empty());
  EXPECT_EQ(backend->identity().model_id, std::string("urdf-sha256:") + golden::kFixtureModelDigest);
  EXPECT_EQ(backend->identity().calibration_id,
    "sha256:" + iw::detail::sha256_hex(workspace.calibration_json()));
  EXPECT_EQ(backend->identity().payload_id, "none@sha256:" + iw::detail::sha256_hex(workspace.payload));
  EXPECT_EQ(status(*backend, "release_level"), "engineering_trial");
  // 构造成功不等于可以输出：没有会话、没有零偏。
  EXPECT_FALSE(backend->qualified(1, reason));
  EXPECT_EQ(reason, "SESSION_GENERATION_MISMATCH");
}

TEST(Factory, WrongModelSensorPayloadOrReleaseAreRejected)
{
  std::string reason;
  {
    Workspace w;                       // 模型被改过，与标定记录的哈希不符
    w.urdf += "<!-- edited -->";
    EXPECT_EQ(w.create(reason), nullptr);
    EXPECT_EQ(reason, "MODEL_HASH_MISMATCH");
  }
  {
    Workspace w;                       // 左腕标定用到了别的传感器坐标系
    w.calibration_sensor_frame = "right_ft_sensor_link";
    EXPECT_EQ(w.create(reason), nullptr);
    EXPECT_EQ(reason, "CALIBRATION_SENSOR_MISMATCH");
  }
  {
    Workspace w;
    w.calibration_sensor_name = "right_wrist_force_sensor";
    EXPECT_EQ(w.create(reason), nullptr);
    EXPECT_EQ(reason, "CALIBRATION_SENSOR_MISMATCH");
  }
  {
    Workspace w;                       // 标定里没写它属于哪个传感器坐标系
    auto c = w.configuration();
    write(c.calibration_resource, R"({"sensor_serial":"1000001","mass_kg":3.6,)"
      R"("center_of_mass_sensor_m":[0,0,0.05],"fit_approved":true,"runtime_urdf_sha256":")" +
      std::string(golden::kFixtureModelDigest) + "\"}");
    EXPECT_EQ(iw::create_backend(c, reason), nullptr);
    EXPECT_EQ(reason, "CALIBRATION_INVALID: missing key: sensor_frame");
  }
  {
    Workspace w;                       // 带负载的重力模型没有验证过
    w.payload = R"({"payload_id":"box_10kg","mass_kg":10.0})";
    EXPECT_EQ(w.create(reason), nullptr);
    EXPECT_EQ(reason, "PAYLOAD_NOT_SUPPORTED");
  }
  {
    Workspace w;                       // 空载也要有明确身份
    w.payload = R"({"mass_kg":0.0})";
    EXPECT_EQ(w.create(reason), nullptr);
    EXPECT_EQ(reason, "PAYLOAD_INVALID: missing key: payload_id");
  }
  {
    Workspace w;                       // 既没批准拟合，也没有留出验证
    w.engineering.clear();
    EXPECT_EQ(w.create(reason), nullptr);
    EXPECT_EQ(reason, "CALIBRATION_NOT_RELEASED");
  }
  {
    Workspace w;                       // 留出验证没过自己的门槛
    w.engineering = R"("engineering_validation":{"limits":{"force_N":5.0,"torque_Nm":3.0},)"
      R"("holdout_rms":{"force_N":5.2,"torque_Nm":1.85}},)";
    EXPECT_EQ(w.create(reason), nullptr);
    EXPECT_EQ(reason, "ENGINEERING_VALIDATION_FAILED");
  }
  {
    Workspace w;                       // 质心按毫米填
    w.com = {21.9, -64.7, 42.9};
    EXPECT_EQ(w.create(reason), nullptr);
    EXPECT_EQ(reason, "CALIBRATION_INVALID: value out of range");
  }
  {
    Workspace w;
    w.mass = -3.6;
    EXPECT_EQ(w.create(reason), nullptr);
    EXPECT_EQ(reason, "CALIBRATION_INVALID: value out of range");
  }
  {
    Workspace w;                       // TCP 输出没有验证过的变换
    w.tcp_frame = "left_tool0";
    EXPECT_EQ(w.create(reason), nullptr);
    EXPECT_EQ(reason, "TCP_OUTPUT_NOT_SUPPORTED");
  }
  {
    Workspace w;                       // 配置的关节名不含传感器链上的关节
    w.joint_names = {"axis_a", "axis_b"};
    EXPECT_EQ(w.create(reason), nullptr);
    EXPECT_EQ(reason.rfind("MODEL_INVALID: ", 0), 0U) << reason;
  }
  {
    Workspace w;
    w.sensor_frame = "missing_frame";
    w.calibration_sensor_frame = "missing_frame";
    EXPECT_EQ(w.create(reason), nullptr);
    EXPECT_EQ(reason.rfind("MODEL_INVALID: ", 0), 0U) << reason;
  }
}

// ---- W02 源样本绑定 ------------------------------------------------------

TEST(Binding, OnlyTheCounterFromTheSameUpdateBinds)
{
  const iw::WrenchObservation wrench{1000000, 3, {1, 2, 3, 4, 5, 6}};
  std::string reason;
  // 同一 broadcaster、同一周期：时间戳完全相等。
  const std::vector<iw::CounterObservation> history{{998000, 3, 120}, {999000, 3, 121}, {1000000, 3, 122}};
  const auto bound = iw::bind_source_sample(wrench, history, reason);
  ASSERT_TRUE(bound);
  EXPECT_EQ(bound->sample_counter, 122U);
  EXPECT_EQ(bound->source.stamp_ns, wrench.stamp_ns);
  EXPECT_EQ(bound->source.measured_wrench, wrench.measured_wrench);
  EXPECT_EQ(bound->first_seen_stamp_ns, 1000000);   // 新样本：首次出现就是这一拍
  // 只是时间接近，或只是最新的计数，都不绑定。
  EXPECT_FALSE(iw::bind_source_sample(wrench, {{999999, 3, 122}, {1000001, 3, 123}}, reason));
  EXPECT_EQ(reason, "NO_COUNTER_FROM_SAME_UPDATE");
  EXPECT_FALSE(iw::bind_source_sample(wrench, {}, reason));
  // 上一会话留下的同时间戳计数不算。
  EXPECT_FALSE(iw::bind_source_sample(wrench, {{1000000, 2, 122}}, reason));
  EXPECT_EQ(reason, "NO_COUNTER_FROM_SAME_UPDATE");
  // 同一时间戳出现两个计数：有歧义，拒绝。
  EXPECT_FALSE(iw::bind_source_sample(wrench, {{1000000, 3, 122}, {1000000, 3, 123}}, reason));
  EXPECT_EQ(reason, "SOURCE_BINDING_AMBIGUOUS");
}

TEST(Binding, AHeldSampleKeepsTheTimeItFirstAppeared)
{
  // 驱动 1 kHz 读、传感器 500 Hz 出样本：同一个计数会连着出现两拍，第二拍只是重发。
  const iw::WrenchObservation repeat{1003000, 3, {1, 2, 3, 4, 5, 6}};
  std::string reason;
  auto bound = iw::bind_source_sample(
    repeat, {{1000000, 3, 121}, {1001000, 3, 121}, {1002000, 3, 122}, {1003000, 3, 122}}, reason);
  ASSERT_TRUE(bound) << reason;
  EXPECT_EQ(bound->sample_counter, 122U);
  EXPECT_EQ(bound->source.stamp_ns, 1003000);
  EXPECT_EQ(bound->first_seen_stamp_ns, 1002000);
  // 保持了三拍、中间丢了一条计数消息：取历史里这个计数最早的那一条。
  bound = iw::bind_source_sample(repeat, {{1000000, 3, 121}, {1001000, 3, 122}, {1003000, 3, 122}}, reason);
  ASSERT_TRUE(bound);
  EXPECT_EQ(bound->first_seen_stamp_ns, 1001000);
  // 历史里没有计数不同的前一条：刚激活，或样本被保持得比历史还久，不知道它有多旧。
  EXPECT_FALSE(iw::bind_source_sample(repeat, {{1002000, 3, 122}, {1003000, 3, 122}}, reason));
  EXPECT_EQ(reason, "SAMPLE_FIRST_APPEARANCE_NOT_IN_HISTORY");
  EXPECT_FALSE(iw::bind_source_sample(repeat, {{1003000, 3, 122}}, reason));
  EXPECT_EQ(reason, "SAMPLE_FIRST_APPEARANCE_NOT_IN_HISTORY");
  // 上一会话的计数不能当“前一条”。
  EXPECT_FALSE(iw::bind_source_sample(repeat, {{1002000, 2, 121}, {1003000, 3, 122}}, reason));
  EXPECT_EQ(reason, "SAMPLE_FIRST_APPEARANCE_NOT_IN_HISTORY");
}

// IMPLEMENTATION.md 的 W02 验收项：乱序、丢包、重复、同 stamp 不同计数、不同发布频率、计数复位。
TEST(Binding, DisorderLossRepeatsRatesAndResetsNeverBindWrongly)
{
  std::string reason;
  const auto wrench = [](std::int64_t stamp) { return iw::WrenchObservation{stamp, 3, {1, 2, 3, 4, 5, 6}}; };
  // 乱序：历史的存放顺序不影响结果，只看时间戳。
  const std::vector<iw::CounterObservation> ordered{
    {1000000, 3, 121}, {1001000, 3, 121}, {1002000, 3, 122}, {1003000, 3, 122}, {1004000, 3, 123}};
  auto shuffled = ordered;
  std::mt19937 random{11};
  for (int round = 0; round < 20; ++round) {
    std::shuffle(shuffled.begin(), shuffled.end(), random);
    for (const auto & expected : std::vector<std::array<std::int64_t, 3>>{
        {1002000, 122, 1002000}, {1003000, 122, 1002000}, {1004000, 123, 1004000}}) {
      const auto bound = iw::bind_source_sample(wrench(expected[0]), shuffled, reason);
      ASSERT_TRUE(bound) << reason;
      EXPECT_EQ(bound->sample_counter, static_cast<std::uint64_t>(expected[1]));
      EXPECT_EQ(bound->first_seen_stamp_ns, expected[2]);
    }
  }
  // 丢包：这一拍的计数消息没到，旁边两拍的计数都不能顶替。
  EXPECT_FALSE(iw::bind_source_sample(wrench(1002000), {{1001000, 3, 121}, {1003000, 3, 122}}, reason));
  EXPECT_EQ(reason, "NO_COUNTER_FROM_SAME_UPDATE");
  // 重复：同一条计数观测出现两次，拒绝。
  EXPECT_FALSE(iw::bind_source_sample(wrench(1002000), {{1001000, 3, 121}, {1002000, 3, 122}, {1002000, 3, 122}}, reason));
  EXPECT_EQ(reason, "SOURCE_BINDING_AMBIGUOUS");
  // 不同发布频率：计数话题只有 500 Hz（偶数拍），力话题 1 kHz。奇数拍的力没有同周期计数，不绑定。
  const std::vector<iw::CounterObservation> half_rate{{1000000, 3, 121}, {1002000, 3, 122}, {1004000, 3, 123}};
  EXPECT_FALSE(iw::bind_source_sample(wrench(1003000), half_rate, reason));
  EXPECT_EQ(reason, "NO_COUNTER_FROM_SAME_UPDATE");
  EXPECT_TRUE(iw::bind_source_sample(wrench(1004000), half_rate, reason));
  // 驱动每拍都出新样本（计数一次跳 4）：照常绑定，首次出现就是本拍。
  const auto fast = iw::bind_source_sample(wrench(1002000), {{1001000, 3, 118}, {1002000, 3, 122}}, reason);
  ASSERT_TRUE(fast);
  EXPECT_EQ(fast->first_seen_stamp_ns, 1002000);
  // 计数复位或回绕：更早的观测比它大，或更晚的比它小，都分不清新旧，不绑定。
  EXPECT_FALSE(iw::bind_source_sample(wrench(1002000), {{1001000, 3, 60000}, {1002000, 3, 5}}, reason));
  EXPECT_EQ(reason, "COUNTER_NOT_MONOTONIC");
  EXPECT_FALSE(iw::bind_source_sample(wrench(1002000), {{1001000, 3, 121}, {1002000, 3, 122}, {1003000, 3, 7}}, reason));
  EXPECT_EQ(reason, "COUNTER_NOT_MONOTONIC");
}

// ---- W03 关节对齐 --------------------------------------------------------

TEST(Alignment, ExactStampOrBoundedInterpolationButNeverExtrapolation)
{
  const iw::BoundSample sample{{1004000000, 1, {1, 2, 3, 4, 5, 6}}, 77, 1004000000};
  const std::vector<std::string> required{"axis_b", "axis_a"};
  // 已知的匀速轨迹：axis_a = 0.1 + 2 t，axis_b = -0.5 - t，t 以秒计，自 1.000 s 起。
  const auto at = [](std::int64_t stamp_ns, std::uint64_t generation = 1) {
      const double t = static_cast<double>(stamp_ns - 1000000000) * 1e-9;
      return iw::ActualJointObservation{stamp_ns, generation, {"axis_a", "extra", "axis_b"},
        {0.1 + 2.0 * t, 9.0, -0.5 - t}, {2.0, 0.0, -1.0}};
    };
  std::string reason;
  // 前后各一帧（间隔 8 ms），力样本在中间 4 ms 处。
  auto aligned = iw::align_actual_joints(sample, {at(1000000000), at(1008000000)}, required, reason);
  ASSERT_TRUE(aligned) << reason;
  EXPECT_EQ(aligned->stamp_ns, sample.source.stamp_ns);
  EXPECT_EQ(aligned->sample_counter, 77U);
  EXPECT_EQ(aligned->generation, 1U);
  EXPECT_EQ(aligned->measured_wrench, sample.source.measured_wrench);
  ASSERT_EQ(aligned->positions.size(), 2U);
  EXPECT_NEAR(aligned->positions[0], -0.504, 1e-12);   // 按 required 的顺序：先 axis_b
  EXPECT_NEAR(aligned->positions[1], 0.108, 1e-12);
  EXPECT_NEAR(aligned->velocities[0], -1.0, 1e-12);
  // 同时间戳的反馈直接使用。
  aligned = iw::align_actual_joints(sample, {at(1000000000), at(1004000000), at(1008000000)}, required, reason);
  ASSERT_TRUE(aligned);
  EXPECT_DOUBLE_EQ(aligned->positions[1], 0.1 + 2.0 * 0.004);
  // 力样本比最新反馈还新：不外推，也不拿最新一帧顶替。
  EXPECT_FALSE(iw::align_actual_joints(sample, {at(1000000000), at(1003999999)}, required, reason));
  EXPECT_EQ(reason, "JOINT_FEEDBACK_NOT_YET_AT_SOURCE_TIME");
  EXPECT_FALSE(iw::align_actual_joints(sample, {at(1004000001), at(1008000000)}, required, reason));
  EXPECT_EQ(reason, "JOINT_HISTORY_STARTS_AFTER_SOURCE_TIME");
  EXPECT_FALSE(iw::align_actual_joints(sample, {}, required, reason));
  EXPECT_EQ(reason, "JOINT_HISTORY_EMPTY");
  // 前后两帧隔得太远（超过 25 ms）不插值。
  EXPECT_FALSE(iw::align_actual_joints(sample, {at(1000000000), at(1025000001)}, required, reason));
  EXPECT_EQ(reason, "JOINT_FEEDBACK_GAP_TOO_WIDE");
  EXPECT_TRUE(iw::align_actual_joints(sample, {at(1000000000), at(1025000000)}, required, reason));
  // 上一会话的反馈不参与。
  EXPECT_FALSE(iw::align_actual_joints(sample, {at(1000000000, 0), at(1008000000, 0)}, required, reason));
  // 缺轴拒绝。
  EXPECT_FALSE(iw::align_actual_joints(sample, {at(1000000000), at(1008000000)}, {"axis_a", "axis_c"}, reason));
  EXPECT_EQ(reason, "JOINT_NAME_MISSING");
  // 任何一帧没有速度就整体不给速度，不补零。
  auto without_velocity = at(1008000000);
  without_velocity.velocities.clear();
  aligned = iw::align_actual_joints(sample, {at(1000000000), without_velocity}, required, reason);
  ASSERT_TRUE(aligned);
  EXPECT_TRUE(aligned->velocities.empty());
  EXPECT_NEAR(aligned->positions[1], 0.108, 1e-12);
  // 保持样本：力消息在 1.005 s 重发，样本首次出现在 1.004 s。关节取 1.004 s 的，时间戳仍是消息自己的。
  const iw::BoundSample held{{1005000000, 1, {1, 2, 3, 4, 5, 6}}, 77, 1004000000};
  aligned = iw::align_actual_joints(held, {at(1000000000), at(1008000000)}, required, reason);
  ASSERT_TRUE(aligned) << reason;
  EXPECT_EQ(aligned->stamp_ns, 1005000000);
  EXPECT_NEAR(aligned->positions[1], 0.108, 1e-12);
  // 关节反馈只到 1.0045 s：够得着首次出现的时刻，不必等到重发时刻。
  EXPECT_TRUE(iw::align_actual_joints(held, {at(1000000000), at(1004500000)}, required, reason));
  // 没有首次出现时刻，或它比消息还晚：拒绝。
  EXPECT_FALSE(iw::align_actual_joints(iw::BoundSample{{1005000000, 1, {}}, 77}, {at(1000000000), at(1008000000)}, required, reason));
  EXPECT_EQ(reason, "SOURCE_SAMPLE_TIME_INVALID");
  EXPECT_FALSE(iw::align_actual_joints(iw::BoundSample{{1005000000, 1, {}}, 77, 1005000001}, {at(1000000000), at(1008000000)}, required, reason));
  EXPECT_EQ(reason, "SOURCE_SAMPLE_TIME_INVALID");
}

// ---- W07 / W08 / W04 会话 -------------------------------------------------

TEST(Session, SteadyDataAloneNeverQualifies)
{
  Workspace workspace;
  std::string reason;
  const auto backend = workspace.create(reason);
  ASSERT_NE(backend, nullptr) << reason;
  backend->reset_session(1);
  Feeder feeder{*backend};
  feeder.feed_for(kHome, 12.0);                      // 稳定、持续、足够久，但没有人确认无接触
  EXPECT_FALSE(backend->qualified(1, reason));
  EXPECT_EQ(reason, "NEEDS_NO_CONTACT_CONFIRMATION");
  EXPECT_FALSE(backend->evaluate(feeder.make(kHome)));
  EXPECT_EQ(status(*backend, "session_state"), "NEEDS_NO_CONTACT_CONFIRMATION");
  EXPECT_TRUE(workspace.records().empty());
}

TEST(Session, ConfirmedCaptureFreezesBiasAndCompensatesEveryReferencePose)
{
  Workspace workspace;
  std::string reason;
  const auto backend = workspace.create(reason);
  ASSERT_NE(backend, nullptr) << reason;
  backend->reset_session(4);
  Feeder feeder{*backend, 4};
  feeder.feed(kHome);
  ASSERT_TRUE(feeder.confirm(reason)) << reason;
  EXPECT_FALSE(backend->qualified(4, reason));
  EXPECT_EQ(reason, "CAPTURING_BIAS");
  feeder.feed_for(kHome, 4.9);
  EXPECT_FALSE(backend->qualified(4, reason));       // 不满 5 s
  feeder.feed_for(kHome, 0.2);
  ASSERT_TRUE(backend->qualified(4, reason)) << reason << " / " << status(*backend, "bias_capture");
  EXPECT_EQ(status(*backend, "session_state"), "BIAS_FROZEN");
  EXPECT_EQ(status(*backend, "bias_N_Nm"), "2.3600,6.2100,28.9000,-0.1900,0.8500,0.8000");

  // 各参考姿态：净力 = 外力。期望的重力来自已测 Python 节点，不是本实现。
  feeder.external = {1.5, -2.0, -8.0, 0.3, -0.1, 0.05};
  for (const auto & pose : golden::kPoses) {
    const auto sample = feeder.feed(pose);
    const auto result = backend->evaluate(sample);
    ASSERT_TRUE(result);
    EXPECT_EQ(result->stamp_ns, sample.stamp_ns);
    EXPECT_EQ(result->sample_counter, sample.sample_counter);
    EXPECT_EQ(result->generation, 4U);
    EXPECT_EQ(result->sensor_frame, "left_ft_sensor_link");
    EXPECT_TRUE(result->tcp_frame.empty());
    EXPECT_FALSE(result->tcp);
    for (std::size_t axis = 0; axis < 6U; ++axis) {
      EXPECT_NEAR(result->sensor[axis], feeder.external[axis], 1e-9) << "axis " << axis;
    }
  }
  EXPECT_NEAR(std::stod(status(*backend, "net_force_norm_N")), std::sqrt(1.5 * 1.5 + 4.0 + 64.0), 1e-3);

  // 证据记录：一条零偏记录，写明身份、样本数和零偏。
  const auto records = workspace.records();
  ASSERT_EQ(records.size(), 1U);
  const auto text = iw::detail::read_file(records[0].string());
  const auto record = iw::detail::parse_json(text);
  EXPECT_EQ(record.at("kind").as_string("kind"), "startup_bias");
  EXPECT_TRUE(record.at("accepted").as_bool("accepted"));
  EXPECT_EQ(record.at("generation").as_number("generation"), 4.0);
  EXPECT_EQ(record.at("model_id").as_string("id"), backend->identity().model_id);
  EXPECT_EQ(record.at("calibration_id").as_string("id"), backend->identity().calibration_id);
  EXPECT_GE(record.at("samples").as_number("samples"), 2500.0);
  ASSERT_EQ(record.at("bias").array.size(), 6U);
  for (std::size_t axis = 0; axis < 6U; ++axis) {
    EXPECT_NEAR(record.at("bias").array[axis].as_number("bias"), kBias[axis], 1e-9);
  }
}

TEST(Session, RepeatedAndOutOfOrderSamplesAreCountedOnce)
{
  Workspace workspace;
  std::string reason;
  const auto backend = workspace.create(reason);
  ASSERT_NE(backend, nullptr) << reason;
  backend->reset_session(1);
  Feeder feeder{*backend};
  feeder.feed(kHome);
  ASSERT_TRUE(feeder.confirm(reason));
  iw::AlignedSample previous = feeder.make(kHome);
  backend->observe_preparation_sample(previous);
  for (int i = 0; i < 2600; ++i) {
    const auto sample = feeder.make(kHome);
    backend->observe_preparation_sample(sample);
    backend->observe_preparation_sample(sample);     // 同一样本再来一次
    backend->observe_preparation_sample(previous);   // 更早的样本迟到
    previous = sample;
  }
  ASSERT_TRUE(backend->qualified(1, reason)) << reason;
  // 5 s、2 ms 一帧：独立样本 2501 个，重复和迟到的都没有计入。
  EXPECT_EQ(status(*backend, "bias_capture").rfind("OK samples=2501 ", 0), 0U)
    << status(*backend, "bias_capture");
}

TEST(Session, CaptureIsRejectedWhenConditionsAreNotMet)
{
  const auto run = [](const std::function<void(Feeder &)> & disturb, double noise = 0.0,
      std::int64_t step = 2 * kMillisecond) {
      Workspace workspace;
      std::string reason;
      const auto backend = workspace.create(reason);
      backend->reset_session(1);
      Feeder feeder{*backend};
      feeder.force_noise = noise;
      feeder.feed(kHome);
      EXPECT_TRUE(feeder.confirm(reason)) << reason;
      feeder.feed_for(kHome, 2.0, step);
      disturb(feeder);
      feeder.feed_for(kHome, 4.0, step);
      EXPECT_FALSE(backend->qualified(1, reason));
      EXPECT_EQ(reason, "NEEDS_NO_CONTACT_CONFIRMATION");
      EXPECT_TRUE(workspace.records().empty());
      return status(*backend, "bias_capture");
    };
  EXPECT_EQ(run([](Feeder & f) {                          // 采集中机械臂动了
      auto moved = kHome;
      moved.q[3] += 0.01;
      f.feed(moved);
    }), "REJECTED:ARM_MOVED");
  EXPECT_EQ(run([](Feeder & f) { f.feed(kHome, 150 * kMillisecond); }), "REJECTED:CAPTURE_GAP");
  EXPECT_EQ(run([](Feeder &) {}, 0.6).rfind("REJECTED:UNSTABLE ", 0), 0U);        // 读数抖动过大
  EXPECT_EQ(run([](Feeder &) {}, 0.0, 50 * kMillisecond), "REJECTED:INSUFFICIENT_SAMPLES");
}

TEST(Session, CaptureRequestNeedsFreshDataAndIsNotRepeated)
{
  Workspace workspace;
  std::string reason;
  const auto backend = workspace.create(reason);
  ASSERT_NE(backend, nullptr) << reason;
  EXPECT_FALSE(backend->request_bias_capture(reason));
  EXPECT_EQ(reason, "SESSION_NOT_ACTIVE");
  backend->reset_session(1);
  EXPECT_FALSE(backend->request_bias_capture(reason));
  EXPECT_EQ(reason, "NO_FRESH_DATA");
  Feeder feeder{*backend};
  feeder.feed(kHome);
  std::this_thread::sleep_for(std::chrono::milliseconds(260));
  EXPECT_FALSE(backend->request_bias_capture(reason));      // 最近一个样本已经过了 0.2 s
  EXPECT_EQ(reason, "STALE_DATA");
  feeder.feed(kHome);
  ASSERT_TRUE(backend->request_bias_capture(reason)) << reason;
  EXPECT_FALSE(backend->request_bias_capture(reason));
  EXPECT_EQ(reason, "CAPTURE_IN_PROGRESS");
  feeder.feed_for(kHome, 5.1);
  feeder.feed(kHome);
  EXPECT_FALSE(backend->request_bias_capture(reason));      // 本会话零偏已固定，不重新去皮
  EXPECT_EQ(reason, "BIAS_ALREADY_FROZEN_FOR_SESSION");
}

TEST(Session, NewGenerationDropsBiasAndIgnoresOldSamples)
{
  Workspace workspace;
  std::string reason;
  const auto backend = workspace.create(reason);
  ASSERT_NE(backend, nullptr) << reason;
  backend->reset_session(1);
  Feeder feeder{*backend};
  feeder.freeze_bias(kHome);
  ASSERT_TRUE(backend->qualified(1, reason));
  backend->reset_session(2);
  EXPECT_FALSE(backend->qualified(2, reason));
  EXPECT_EQ(reason, "NEEDS_NO_CONTACT_CONFIRMATION");
  EXPECT_FALSE(backend->qualified(1, reason));
  EXPECT_EQ(reason, "SESSION_GENERATION_MISMATCH");
  EXPECT_EQ(status(*backend, "last_bias_drop"), "NEW_SESSION");
  EXPECT_EQ(status(*backend, "bias_N_Nm"), "unavailable");
  const auto stale = feeder.feed(kHome);                    // 仍带着上一会话的世代
  EXPECT_FALSE(backend->evaluate(stale));
  EXPECT_FALSE(backend->request_bias_capture(reason));
  EXPECT_EQ(reason, "NO_FRESH_DATA");                       // 旧会话的样本没有被当成本会话的数据
}

TEST(Session, DataGapOrCounterJumpDropsTheFrozenBias)
{
  for (const bool counter_jump : {false, true}) {
    Workspace workspace;
    std::string reason;
    const auto backend = workspace.create(reason);
    ASSERT_NE(backend, nullptr) << reason;
    backend->reset_session(1);
    Feeder feeder{*backend};
    feeder.freeze_bias(kHome);
    ASSERT_TRUE(backend->qualified(1, reason));
    if (counter_jump) {
      feeder.counter += 200000;
      feeder.feed(kHome);
    } else {
      feeder.feed(kHome, 190 * kMillisecond);               // 不到 0.2 s：保留
      EXPECT_TRUE(backend->qualified(1, reason));
      feeder.feed(kHome, 210 * kMillisecond);               // 超过 0.2 s：丢弃
    }
    EXPECT_FALSE(backend->qualified(1, reason));
    EXPECT_EQ(reason, "NEEDS_NO_CONTACT_CONFIRMATION");
    EXPECT_EQ(status(*backend, "last_bias_drop"), counter_jump ? "COUNTER_JUMP" : "DATA_GAP");
    EXPECT_FALSE(backend->evaluate(feeder.make(kHome)));
  }
}

TEST(Session, UnwritableRecordsAreRefusedBeforeCapturing)
{
  Workspace workspace;
  std::string reason;
  const auto backend = workspace.create(reason);
  ASSERT_NE(backend, nullptr) << reason;
  write(workspace.root / "records", "not a directory");     // 记录目录建不出来
  backend->reset_session(1);
  Feeder feeder{*backend};
  feeder.feed(kHome);
  // 确认时就拒绝，不让现场静止采完 5 s 才发现记录存不下来。
  EXPECT_FALSE(feeder.confirm(reason));
  EXPECT_EQ(reason, "RECORDS_DIRECTORY_NOT_WRITABLE");
  EXPECT_EQ(status(*backend, "session_state"), "NEEDS_NO_CONTACT_CONFIRMATION");
  EXPECT_EQ(status(*backend, "bias_capture"), "none");
  // 目录修好后可以正常申请；探针文件不留在目录里。
  fs::remove(workspace.root / "records");
  feeder.feed(kHome);
  ASSERT_TRUE(feeder.confirm(reason)) << reason;
  EXPECT_TRUE(workspace.records().empty());
  feeder.feed_for(kHome, 5.1);
  EXPECT_TRUE(backend->qualified(1, reason)) << reason;
  ASSERT_EQ(workspace.records().size(), 1U);
  // 验证申请同样先查目录。
  fs::remove_all(workspace.root / "records");
  write(workspace.root / "records", "not a directory");
  feeder.feed(pose_turned_from_home(20.0));
  EXPECT_FALSE(backend->request_validation(reason));
  EXPECT_EQ(reason, "RECORDS_DIRECTORY_NOT_WRITABLE");
  EXPECT_TRUE(backend->qualified(1, reason));               // 已冻结的零偏不受影响
}

TEST(Session, UnsavedRecordMeansNoBias)
{
  Workspace workspace;
  std::string reason;
  const auto backend = workspace.create(reason);
  ASSERT_NE(backend, nullptr) << reason;
  backend->reset_session(1);
  Feeder feeder{*backend};
  feeder.feed(kHome);
  ASSERT_TRUE(feeder.confirm(reason)) << reason;
  // 采集途中记录目录坏了：采完也不给零偏。
  feeder.feed_for(kHome, 1.0);
  fs::remove_all(workspace.root / "records");
  write(workspace.root / "records", "not a directory");
  feeder.feed_for(kHome, 4.2);
  EXPECT_FALSE(backend->qualified(1, reason));
  EXPECT_EQ(status(*backend, "bias_capture"), "REJECTED:RECORD_NOT_SAVED");
}

TEST(Session, StatusShowsRateProgressBiasAgeAndDrops)
{
  Workspace workspace;
  std::string reason;
  const auto backend = workspace.create(reason);
  ASSERT_NE(backend, nullptr) << reason;
  backend->reset_session(1);
  EXPECT_EQ(status(*backend, "sample_rate_hz"), "unavailable");
  EXPECT_EQ(status(*backend, "bias_age_s"), "unavailable");
  EXPECT_EQ(status(*backend, "bias_drop_count"), "0");
  Feeder feeder{*backend};
  feeder.feed_for(kHome, 1.5);                              // 每 2 ms 一个独立样本
  EXPECT_EQ(status(*backend, "sample_rate_hz"), "500.0");
  ASSERT_TRUE(feeder.confirm(reason)) << reason;
  EXPECT_EQ(status(*backend, "bias_capture"), "IN_PROGRESS 0.0/5.0 s samples=0");
  feeder.feed_for(kHome, 2.0);
  EXPECT_EQ(status(*backend, "bias_capture"), "IN_PROGRESS 2.0/5.0 s samples=1000");
  feeder.feed_for(kHome, 3.1);
  ASSERT_TRUE(backend->qualified(1, reason)) << reason;
  EXPECT_EQ(status(*backend, "bias_capture").rfind("OK samples=", 0), 0U);
  feeder.feed_for(kHome, 3.0, 8 * kMillisecond);            // 关节反馈慢时进入后端的样本更稀
  EXPECT_EQ(status(*backend, "sample_rate_hz"), "125.0");
  const double age = std::stod(status(*backend, "bias_age_s"));
  EXPECT_NEAR(age, 3.1, 0.11);                              // 冻结在采满 5 s 的那一帧，其后又过了约 3.1 s
  // 验证进行中同样有进度。
  const auto & turned = pose_turned_from_home(20.0);
  feeder.feed(turned);
  ASSERT_TRUE(backend->request_validation(reason)) << reason;
  feeder.feed_for(turned, 1.0);
  EXPECT_EQ(status(*backend, "validation").rfind("IN_PROGRESS 1.0/5.0 s samples=500 gravity_angle_deg=", 0), 0U)
    << status(*backend, "validation");
  // 断流：零偏作废并计数；新会话再作废一次也计数，原因保留到下次冻结。
  feeder.feed(turned, 300 * kMillisecond);
  EXPECT_EQ(status(*backend, "bias_drop_count"), "1");
  EXPECT_EQ(status(*backend, "last_bias_drop"), "DATA_GAP");
  EXPECT_EQ(status(*backend, "bias_age_s"), "unavailable");
  EXPECT_EQ(status(*backend, "validation"), "INTERRUPTED:DATA_GAP");
  feeder.freeze_bias(kHome);
  EXPECT_EQ(status(*backend, "last_bias_drop"), "none");
  backend->reset_session(2);
  EXPECT_EQ(status(*backend, "bias_drop_count"), "2");
  EXPECT_EQ(status(*backend, "last_bias_drop"), "NEW_SESSION");
  EXPECT_EQ(status(*backend, "sample_rate_hz"), "unavailable");
  // 数据停了以后不再显示旧的频率。
  feeder.generation = 2;
  feeder.feed_for(kHome, 1.5);
  EXPECT_EQ(status(*backend, "sample_rate_hz"), "500.0");
  std::this_thread::sleep_for(std::chrono::milliseconds(260));
  EXPECT_EQ(status(*backend, "sample_rate_hz"), "unavailable");
}

// ---- 独立姿态验证 --------------------------------------------------------

TEST(Validation, NeedsADifferentOrientationAndReportsResiduals)
{
  Workspace workspace;
  std::string reason;
  const auto backend = workspace.create(reason);
  ASSERT_NE(backend, nullptr) << reason;
  backend->reset_session(1);
  Feeder feeder{*backend};
  EXPECT_FALSE(backend->request_validation(reason));
  EXPECT_EQ(reason, "NO_FRESH_BIASED_DATA");
  feeder.freeze_bias(kHome);
  feeder.feed(kHome);
  EXPECT_FALSE(backend->request_validation(reason));        // 姿态没变
  EXPECT_EQ(reason, "USE_A_DIFFERENT_GRAVITY_ORIENTATION");

  const auto & turned = pose_turned_from_home(30.0);
  feeder.force_noise = 0.05;
  feeder.feed_for(turned, 0.2);
  ASSERT_TRUE(backend->request_validation(reason)) << reason;
  EXPECT_FALSE(backend->request_validation(reason));
  EXPECT_EQ(reason, "VALIDATION_IN_PROGRESS");
  EXPECT_EQ(status(*backend, "session_state"), "VALIDATING");
  feeder.feed_for(turned, 5.1);
  const auto result = status(*backend, "validation");
  EXPECT_EQ(result.rfind("PASSED samples=2501 ", 0), 0U) << result;
  EXPECT_EQ(status(*backend, "session_state"), "BIAS_FROZEN_VALIDATED");
  // 报告的夹角与参考姿态算出的一致。
  const auto angle_at = result.find("gravity_angle_deg=");
  ASSERT_NE(angle_at, std::string::npos);
  EXPECT_NEAR(std::stod(result.substr(angle_at + 18)), angle_between_deg(kHome, turned), 1e-3);
  // 残余力 RMS：三轴各 0.05 N 的噪声，合力 RMS 约 0.05·√3。
  const auto rms_at = result.find("force_rms_N=");
  EXPECT_NEAR(std::stod(result.substr(rms_at + 12)), 0.05 * std::sqrt(3.0), 0.01);
  ASSERT_EQ(workspace.records().size(), 2U);                // 零偏一条，验证一条
}

TEST(Validation, ExternalForceFailsAndMotionInterrupts)
{
  Workspace workspace;
  std::string reason;
  const auto backend = workspace.create(reason);
  ASSERT_NE(backend, nullptr) << reason;
  backend->reset_session(1);
  Feeder feeder{*backend};
  feeder.freeze_bias(kHome);
  const auto & turned = pose_turned_from_home(30.0);
  feeder.external = {0.0, 3.0, 0.0, 0.0, 0.0, 0.0};          // 验证时有 3 N 外力
  feeder.feed_for(turned, 0.2);
  ASSERT_TRUE(backend->request_validation(reason)) << reason;
  feeder.feed_for(turned, 5.1);
  EXPECT_EQ(status(*backend, "validation").rfind("FAILED ", 0), 0U) << status(*backend, "validation");
  EXPECT_NE(status(*backend, "validation").find("force_rms_N=3.0000"), std::string::npos);
  EXPECT_EQ(status(*backend, "session_state"), "BIAS_FROZEN");

  feeder.external = {};
  feeder.feed(turned);
  ASSERT_TRUE(backend->request_validation(reason)) << reason;
  feeder.feed_for(turned, 2.0);
  auto moved = turned;
  moved.q[5] += 0.01;
  feeder.feed(moved);
  EXPECT_EQ(status(*backend, "validation"), "INTERRUPTED:ARM_MOVED");
  EXPECT_TRUE(backend->qualified(1, reason));               // 联调级：被打断的验证不影响已冻结的零偏
}

TEST(Validation, FormalCalibrationRequiresItBeforeOutput)
{
  Workspace workspace;
  workspace.fit_approved = true;
  workspace.engineering.clear();
  std::string reason;
  const auto backend = workspace.create(reason);
  ASSERT_NE(backend, nullptr) << reason;
  EXPECT_EQ(status(*backend, "release_level"), "formal");
  backend->reset_session(1);
  Feeder feeder{*backend};
  feeder.freeze_bias(kHome);
  EXPECT_FALSE(backend->qualified(1, reason));
  EXPECT_EQ(reason, "NEEDS_INDEPENDENT_VALIDATION");
  EXPECT_FALSE(backend->evaluate(feeder.make(kHome)));
  const auto & turned = pose_turned_from_home(30.0);
  feeder.feed_for(turned, 0.2);
  ASSERT_TRUE(backend->request_validation(reason)) << reason;
  EXPECT_FALSE(backend->qualified(1, reason));
  EXPECT_EQ(reason, "VALIDATING");
  feeder.feed_for(turned, 5.1);
  EXPECT_TRUE(backend->qualified(1, reason)) << status(*backend, "validation");
  EXPECT_TRUE(backend->evaluate(feeder.feed(turned)));
}

TEST(Validation, DualTrialEngineeringRequiresIndependentValidation)
{
  Workspace workspace;
  auto config = workspace.configuration();
  config.require_independent_validation = true;
  std::string reason;
  const auto backend = iw::create_backend(config, reason);
  ASSERT_NE(backend, nullptr) << reason;
  EXPECT_EQ(status(*backend, "release_level"), "engineering_trial");
  backend->reset_session(1);
  Feeder feeder{*backend};
  feeder.freeze_bias(kHome);
  EXPECT_FALSE(backend->qualified(1, reason));
  EXPECT_EQ(reason, "NEEDS_INDEPENDENT_VALIDATION");
  EXPECT_FALSE(backend->evaluate(feeder.make(kHome)));
  const auto & turned = pose_turned_from_home(30.0);
  feeder.feed_for(turned, 0.2);
  ASSERT_TRUE(backend->request_validation(reason)) << reason;
  feeder.feed_for(turned, 5.1);
  EXPECT_TRUE(backend->qualified(1, reason)) << status(*backend, "validation");
}

TEST(Validation, StaticDiagnosticPreviewDoesNotQualifyMotion)
{
  Workspace workspace;
  auto config = workspace.configuration();
  config.require_independent_validation = true;
  std::string reason;
  const auto backend = iw::create_backend(config, reason);
  ASSERT_NE(backend, nullptr) << reason;
  backend->reset_session(1);
  Feeder feeder{*backend};
  feeder.feed(kHome);
  EXPECT_EQ(status(*backend, "preview_valid"), "false");
  EXPECT_EQ(status(*backend, "preview_force_vector_N"), "unavailable");
  feeder.freeze_bias(kHome);
  feeder.external = {1.5, -2.0, -8.0, 0.3, -0.1, 0.05};
  for (const auto & pose : golden::kPoses) {
    const auto sample = feeder.feed(pose);
    EXPECT_FALSE(backend->qualified(1, reason));
    EXPECT_EQ(reason, "NEEDS_INDEPENDENT_VALIDATION");
    EXPECT_FALSE(backend->evaluate(sample));
    EXPECT_EQ(status(*backend, "preview_valid"), "true");
    EXPECT_EQ(status(*backend, "preview_for_motion"), "false");
    EXPECT_EQ(status(*backend, "preview_source_stamp_ns"), std::to_string(sample.stamp_ns));
    const auto force = iw::detail::parse_json(status(*backend, "preview_force_vector_N"));
    const auto torque = iw::detail::parse_json(status(*backend, "preview_torque_vector_Nm"));
    for (std::size_t i = 0; i < 3; ++i) {
      EXPECT_NEAR(force.array[i].as_number("force"), feeder.external[i], 1e-4);
      EXPECT_NEAR(torque.array[i].as_number("torque"), feeder.external[i + 3], 1e-4);
    }
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(230));
  EXPECT_EQ(status(*backend, "preview_valid"), "false");
  EXPECT_EQ(status(*backend, "preview_force_vector_N"), "unavailable");
  backend->reset_session(2);
  EXPECT_EQ(status(*backend, "preview_valid"), "false");
  EXPECT_EQ(status(*backend, "preview_torque_vector_Nm"), "unavailable");
}

TEST(Session, RetainedBiasSurvivesStreamResetAndDiscontinuity)
{
  Workspace workspace;
  auto config = workspace.configuration();
  config.retain_bias_on_stream_reset = true;
  std::string reason;
  const auto backend = iw::create_backend(config, reason);
  ASSERT_NE(backend, nullptr) << reason;
  backend->reset_session(1);
  Feeder feeder{*backend}; feeder.freeze_bias(kHome);
  const auto original = status(*backend, "bias_N_Nm");
  backend->reset_session(2);
  EXPECT_EQ(status(*backend, "bias_N_Nm"), original);
  EXPECT_EQ(status(*backend, "preview_valid"), "false");
  EXPECT_FALSE(backend->evaluate(feeder.feed(kHome)));  // old-generation data stays rejected
  feeder.generation = 2; feeder.external = {2., -3., 4., .1, -.2, .3};
  for (const bool jump : {false, true}) {
    if (jump) {feeder.counter += 200000;}
    const auto sample = feeder.feed(kHome, 300 * kMillisecond);
    const auto net = backend->evaluate(sample);
    ASSERT_TRUE(net);
    for (std::size_t i = 0; i < 6; ++i) {EXPECT_NEAR(net->sensor[i], feeder.external[i], 1e-8);}
    EXPECT_EQ(status(*backend, "bias_N_Nm"), original);
    EXPECT_EQ(status(*backend, "bias_drop_count"), "0");
  }
}

TEST(Session, RestorePinnedRecordPreservesPrecisionAndValidationRequirement)
{
  Workspace workspace;
  std::string reason;
  const auto first = workspace.create(reason);
  first->reset_session(1); Feeder initial{*first}; initial.freeze_bias(kHome);
  const auto records = workspace.records(); ASSERT_EQ(records.size(), 1U);
  auto config = workspace.configuration();
  config.retain_bias_on_stream_reset = true;
  config.startup_bias_resource = records.front().string();
  config.startup_bias_sha256 = iw::detail::sha256_hex(iw::detail::read_file(config.startup_bias_resource));
  const auto restored = iw::create_backend(config, reason);
  ASSERT_NE(restored, nullptr) << reason;
  restored->reset_session(7);
  EXPECT_EQ(status(*restored, "bias_capture"), "RESTORED_ACCEPTED_RECORD");
  Feeder feed{*restored}; feed.generation = 7; feed.external = {1.234567, -2., 3., .1234567, .2, -.3};
  const auto net = restored->evaluate(feed.feed(kHome)); ASSERT_TRUE(net);
  for (std::size_t i = 0; i < 6; ++i) {EXPECT_NEAR(net->sensor[i], feed.external[i], 1e-8);}
  config.require_independent_validation = true;
  const auto strict = iw::create_backend(config, reason); ASSERT_NE(strict, nullptr);
  strict->reset_session(8);
  EXPECT_FALSE(strict->qualified(8, reason)); EXPECT_EQ(reason, "NEEDS_INDEPENDENT_VALIDATION");
}

TEST(Session, StartupQuickUsesAtLeastPointTwoSecondsAndReportsProvenance)
{
  Workspace workspace;
  auto config = workspace.configuration();
  std::string reason;
  const auto backend = iw::create_backend(config, reason);
  ASSERT_NE(backend, nullptr) << reason;
  backend->reset_session(42);
  Feeder feeder{*backend}; feeder.generation = 42;
  feeder.feed(kHome);
  ASSERT_TRUE(backend->request_bias_capture(reason, iw::CompensationBackend::BiasCapture::StartupQuick))
    << reason;
  feeder.feed_for(kHome, 0.19);
  EXPECT_FALSE(backend->qualified(42, reason));
  EXPECT_EQ(reason, "CAPTURING_BIAS");
  feeder.feed_for(kHome, 0.02);
  ASSERT_TRUE(backend->qualified(42, reason)) << reason;
  EXPECT_EQ(status(*backend, "bias_source"), "live_no_contact_capture");
  EXPECT_EQ(status(*backend, "bias_capture_generation"), "42");
  EXPECT_GE(std::stoul(status(*backend, "bias_capture_samples")), 100U);
  EXPECT_NE(status(*backend, "bias_capture_stamp_ns"), "unavailable");
  EXPECT_NE(status(*backend, "bias_capture_std_N_Nm"), "unavailable");
}

TEST(Session, RestoreRejectsHashAndResourceIdentityMismatch)
{
  Workspace workspace;
  std::string reason;
  const auto first = workspace.create(reason);
  first->reset_session(1); Feeder initial{*first}; initial.freeze_bias(kHome);
  auto config = workspace.configuration(); config.retain_bias_on_stream_reset = true;
  config.startup_bias_resource = workspace.records().front().string();
  config.startup_bias_sha256 = std::string(64, '0');
  EXPECT_EQ(iw::create_backend(config, reason), nullptr);
  EXPECT_NE(reason.find("BIAS_RECORD_HASH_MISMATCH"), std::string::npos);
  config.startup_bias_sha256 = iw::detail::sha256_hex(iw::detail::read_file(config.startup_bias_resource));
  workspace.mass += .01; // a different calibration must not inherit this record
  write(workspace.root / "calibration.json", workspace.calibration_json());
  EXPECT_EQ(iw::create_backend(config, reason), nullptr);
  EXPECT_NE(reason.find("BIAS_RECORD_IDENTITY_MISMATCH"), std::string::npos);
}
