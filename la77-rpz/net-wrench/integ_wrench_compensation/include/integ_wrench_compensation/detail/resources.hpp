#ifndef INTEG_WRENCH_COMPENSATION__DETAIL__RESOURCES_HPP_
#define INTEG_WRENCH_COMPENSATION__DETAIL__RESOURCES_HPP_

// 后端内部使用的资源读取工具：内容哈希、标定/负载 JSON、URDF 关节链。
// 纯 C++17，不依赖 ROS 或第三方解析库；读取失败一律抛 std::runtime_error，由工厂转成拒绝原因。

#include <array>
#include <cstddef>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace integ_wrench_compensation
{
namespace detail
{

using Vector3 = std::array<double, 3>;
using Matrix3 = std::array<double, 9>;  // 行主序

// 整个文件的字节内容；超过 16 MiB 或无法读取时抛异常。
std::string read_file(const std::string & path);

// 小写十六进制 SHA-256。
std::string sha256_hex(const std::string & bytes);

// 与已测 Python 节点的 digest() 一致：换行统一为 \n、去掉首尾空白后求 SHA-256。
std::string model_digest(const std::string & urdf_text);

struct Json
{
  enum class Type { Null, Bool, Number, String, Array, Object };
  Type type{Type::Null};
  bool boolean{false};
  double number{0.0};
  std::string string;
  std::vector<Json> array;
  std::map<std::string, Json> object;

  // 缺键或类型不符时抛异常，异常文本包含键名。
  const Json & at(const std::string & key) const;
  const Json * find(const std::string & key) const;
  double as_number(const std::string & what) const;
  bool as_bool(const std::string & what) const;
  const std::string & as_string(const std::string & what) const;
  Vector3 as_vector3(const std::string & what) const;
};

// 严格 JSON；重复键、尾随内容、非有限数都拒绝。
Json parse_json(const std::string & text);

struct UrdfJoint
{
  std::string name;
  std::string type;
  std::string parent;
  std::string child;
  Vector3 xyz{0.0, 0.0, 0.0};
  Vector3 rpy{0.0, 0.0, 0.0};
  Vector3 axis{1.0, 0.0, 0.0};  // URDF 缺省轴
};

// 只取 <robot> 的直接子元素 <joint>；传动、ros2_control 等块里的同名元素不算。
std::vector<UrdfJoint> parse_urdf_joints(const std::string & urdf_text);

// 重力方向在传感器坐标系里的表示，与已测节点的 SensorKinematics.down() 同一算法：
// 沿 URDF 关节链把根坐标系的 (0,0,-1) 当向量传到传感器，只用旋转。
class SensorChain
{
public:
  // joint_names 为框架配置的实际关节名；链上每个转动关节都必须在其中。
  // 链上出现浮动、平面等关节，链不到根，或关节轴为零时抛异常。
  SensorChain(
    const std::vector<UrdfJoint> & joints, const std::string & sensor_frame,
    const std::vector<std::string> & joint_names);

  // positions 按 joint_names 的顺序，rad。返回单位向量。
  Vector3 down(const std::vector<double> & positions) const;

  // 链上各转动关节在 joint_names 里的下标。
  std::vector<std::size_t> joint_indices() const;
  const std::string & root_link() const { return root_; }

private:
  struct Step
  {
    Matrix3 fixed_transposed;
    std::size_t index;
    Matrix3 skew;
    Matrix3 skew_squared;
  };
  std::vector<Step> steps_;
  Matrix3 tail_transposed_{};
  std::string root_;
};

}  // namespace detail
}  // namespace integ_wrench_compensation

#endif  // INTEG_WRENCH_COMPENSATION__DETAIL__RESOURCES_HPP_
