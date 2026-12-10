#ifndef INTEG_WRENCH_COMPENSATION__BACKEND_HPP_
#define INTEG_WRENCH_COMPENSATION__BACKEND_HPP_

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace integ_wrench_compensation
{

struct BackendConfiguration
{
  std::string sensor_name;
  std::string sensor_frame;
  std::string tcp_frame;
  std::vector<std::string> joint_names;
  std::string model_resource;
  std::string calibration_resource;
  std::string payload_resource;
  bool require_independent_validation{false};
  bool retain_bias_on_stream_reset{false};
  bool online_bias_policy{false};
  std::string startup_bias_resource;
  std::string startup_bias_sha256;
};

struct WrenchObservation
{
  std::int64_t stamp_ns{0};
  std::uint64_t generation{0};
  std::array<double, 6> measured_wrench{};  // 传感器原点/轴向，N、N·m，未软件去皮。
};

struct CounterObservation
{
  std::int64_t state_stamp_ns{0};
  std::uint64_t generation{0};
  std::uint64_t counter{0};
};

struct ActualJointObservation
{
  std::int64_t stamp_ns{0};
  std::uint64_t generation{0};
  std::vector<std::string> names;
  std::vector<double> positions;  // 由对应关节公共契约确定 rad 或 m，不能当指令状态。
  std::vector<double> velocities;  // 可缺省；需要速度的算法应拒绝缺省，不应补零。
};

struct BoundSample
{
  WrenchObservation source;
  std::uint64_t sample_counter{0};
  // 这个计数在本会话里第一次出现的周期时刻（2026-12-02 功能侧补充）。
  // 驱动每个控制周期读一次传感器；传感器还没出新样本时，原样重发上一个样本并盖上新的时间戳。
  // 这种保持样本的关节要对齐到这里，而不是重发的时刻。
  std::int64_t first_seen_stamp_ns{0};
};

// SI units, measured wrench at the sensor origin in sensor axes, F then torque.
// A future adapter must align actual joints to stamp_ns before calling the backend.
struct AlignedSample
{
  std::int64_t stamp_ns{0};
  std::uint64_t sample_counter{0};
  std::uint64_t generation{0};
  std::array<double, 6> measured_wrench{};
  std::vector<double> positions;
  std::vector<double> velocities;
};

struct CompensationIdentity
{
  std::string model_id;
  std::string calibration_id;
  std::string payload_id;
};

struct CompensatedWrench
{
  std::int64_t stamp_ns{0};
  std::uint64_t sample_counter{0};
  std::uint64_t generation{0};
  std::string sensor_frame;
  std::string tcp_frame;
  std::array<double, 6> sensor{};
  std::optional<std::array<double, 6>> tcp;
};

// No implementation is installed by the framework. No parameter enables a bypass.
// Construction validates static resources; session qualification remains a separate gate.
class CompensationBackend
{
public:
  virtual ~CompensationBackend() = default;
  virtual const CompensationIdentity & identity() const noexcept = 0;
  // W01: 当前会话的模型、装配、计量映射、标定和负载资格必须同时成立。
  virtual bool qualified(std::uint64_t generation, std::string & reason) const = 0;
  virtual void reset_session(std::uint64_t generation) = 0;
  // W08: 仅观察已绑定且对齐的初始化数据，不输出补偿结果；按世代/计数/时间幂等。
  // 数据到达或稳定不是无接触许可；无接触确认和零偏采集控制契约仍待实现。
  virtual void observe_preparation_sample(const AlignedSample & sample) = 0;
  virtual std::optional<CompensatedWrench> evaluate(const AlignedSample & sample) = 0;

  // 会话控制契约（2026-12-02 功能侧补充，包内纯 C++；ROS 入口由框架接线）。
  // 调用本入口即表示现场已确认：传感器已预热、机械臂静止、无外部接触和管线牵拉、
  // 未吸工件、装配未变。数据到达或数值稳定都不会触发采集。
  // 成功返回 true 并开始采集本轮零偏；拒绝时返回 false，reason 为原因码。
  enum class BiasCapture {Standard, StartupQuick, OnlineRefresh};
  virtual bool request_bias_capture(
    std::string & reason, BiasCapture mode = BiasCapture::Standard) = 0;
  // 换到重力方向不同的静止姿态、保持同样的无接触条件后调用，开始独立验证。
  virtual bool request_validation(std::string & reason) = 0;
  // 供诊断显示的会话状态：键名稳定，值为字符串；不能代替 qualified()。
  virtual std::vector<std::pair<std::string, std::string>> session_status() const = 0;
  virtual void cancel_bias_refresh() {}
  virtual bool preparation_active() const {return false;}
};

// “这一拍没有新样本可处理”的三种原因码：同周期的计数消息尚未到达；保持样本的首次出现时刻
// 已不在计数历史里；关节反馈还没有到样本的时刻。
// 它们是正常的等待，不是故障；processing.cpp 据此保留上一次有实质结果的结论。
inline constexpr const char * kReasonCounterNotYetArrived = "NO_COUNTER_FROM_SAME_UPDATE";
inline constexpr const char * kReasonFirstAppearanceUnknown = "SAMPLE_FIRST_APPEARANCE_NOT_IN_HISTORY";
inline constexpr const char * kReasonJointFeedbackNotYetArrived = "JOINT_FEEDBACK_NOT_YET_AT_SOURCE_TIME";

// W01..W05 / W08 的实际调用位置在 processing.cpp。
std::unique_ptr<CompensationBackend> create_backend(
  const BackendConfiguration & configuration, std::string & reason);
std::optional<BoundSample> bind_source_sample(
  const WrenchObservation & wrench, const std::vector<CounterObservation> & counters,
  std::string & reason);
std::optional<AlignedSample> align_actual_joints(
  const BoundSample & sample, const std::vector<ActualJointObservation> & joints,
  const std::vector<std::string> & required_names, std::string & reason);

}  // namespace integ_wrench_compensation

#endif  // INTEG_WRENCH_COMPENSATION__BACKEND_HPP_
