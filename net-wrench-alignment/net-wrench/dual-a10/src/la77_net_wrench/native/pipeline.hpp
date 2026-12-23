#pragma once
#include <array>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace YAML { class Node; }

namespace la77 {
using Ns = int64_t;
template<size_t N> using Vec = std::array<double, N>;
using Six = Vec<6>;
using Seven = Vec<7>;
using Features = Vec<17>;

inline void check(bool ok, const char *reason) {
  if (!ok) throw std::runtime_error(reason);
}

struct Sample {
  Ns stamp{};
  int64_t counter{};
  Seven q{}, dq{};
  double lift{};
  Six counts{};
};
struct Output { Six raw{}, load{}, net{}; };

struct Pump {
  Ns timeout{}, last{}, since{};
  uint64_t generation{};
  int state{-1};  // -1 unknown, 0 off, 1 on
  void update(Ns stamp, int value);
  int at(Ns stamp) const;
};

struct Notch {
  struct Section { Vec<3> coeff; Six u{}, v{}; };
  std::array<Section, 16> sections{};
  size_t count{};
  double period{}, jitter{};
  int64_t step{}, last_count{};
  Ns last{};
  uint64_t generation{}, gaps{};
  std::string frequencies{"()"};
  const char *status{"DISABLED"};
  void apply(const Sample &, const Pump &, Six &);
};

struct Support {
  double distance{}, max_joint{}, radius{}, joint_radius{};
  bool supported{};
};

struct Q8;

class Pipeline {
  friend struct OfflineReplay;  // Only the offline harness uses recorded reference boundaries.
 public:
  Pipeline(const YAML::Node &config, int side, double rate);
  // When enabled, run Q8 at the sensor rate in N and Nm, before subtracting load.
  bool process(const Sample &, const Pump &, Output &, Q8 *pre = nullptr, int plc = -1);
  Vec<3> force_base(const Sample &, const Six &) const;
  void reset();
  void cancel(const char *reason);
  void set_rate(double rate);
  bool confirm(Ns now, const Pump &);
  Support assess() const;
  bool qualified(bool startup) const {
    if (kind!="physical" || tool!="A10" || anchors.empty() || !has_static) return false;
    return absolute() || (candidate() && startup && startup_reference && force_limit>0 &&
                          !collecting && !zero && ready);
  }
  double disagreement() const { return force_delta; }
  double agreement_limit() const { return force_limit; }
  bool candidate() const { return name == "D"; }
  bool local() const { return name == "short_window"; }
  bool absolute() const { return name == "profile"; }

  std::string name, sensor, frame, serial, tool, kind;
  std::array<std::string, 7> joints;
  int ring{};
  double mass{};
  bool lift{}, ready{}, collecting{};
  const char *status{};
  uint64_t processed{}, n{};
  Ns zero{};
  Notch notch;

 private:
  struct Rotation { size_t index; Vec<9> origin, outer, skew; };
  struct Basis { Features x; Six alpha; };
  struct Anchor { Features x; Seven q; };
  struct Limits {
    int64_t step{};
    Ns duration{};
    double gap{}, speed{}, radius{};
    uint64_t frames{};
    Vec<8> span{};
    Six max_std{};
  } limits;
  std::vector<Rotation> rotations;
  Vec<9> final_rotation{};
  Six units{}, bias{};
  Vec<3> first{};
  double factor{}, static_mass{}, radius{}, joint_radius{};
  std::vector<Basis> bases;
  std::vector<Anchor> anchors;
  std::array<Six, 18> harmonic{};
  std::array<Vec<3>, 9> wrist{};
  bool has_harmonic{}, has_static{}, mixed{};
  bool startup_reference{};
  Vec<3> physical_bias{};
  double force_limit{}, force_delta{};
  Features x{};
  Seven q{};
  Ns origin{}, start{}, first_t{}, last{};
  int64_t last_count{};
  uint64_t generation{};
  double period{}, grid{-1};
  Vec<8> low{}, high{};
  Six offset{}, total{}, m2{};

  void predict(const Sample &, Six &);
  void collect(const Sample &, const Pump &, const Output &);
  bool window(const Sample &, const Pump &, Output &);
  bool gap(const Sample &) const;
  bool take(Ns stamp);
};
}  // namespace la77
