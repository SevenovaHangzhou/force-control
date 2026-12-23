#include "pipeline.hpp"
#include "q8.hpp"
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <cmath>
#include <limits>

namespace la77 {
namespace {
constexpr double gravity = 9.80665;
template<size_t N> Vec<N> vec(const YAML::Node &v, size_t offset = 0) {
  check(v.IsSequence() && v.size() == N - offset, "Model vector size mismatch");
  Vec<N> a{};
  for (size_t j = offset; j < N; ++j) {
    a[j] = v[j-offset].as<double>();
    check(std::isfinite(a[j]), "Nonfinite model");
  }
  return a;
}
Vec<3> rotate(const Vec<3> &a, const Vec<9> &r) {
  Vec<3> b;
  for (int i = 0; i < 3; ++i) b[i] = a[0]*r[i] + a[1]*r[3+i] + a[2]*r[6+i];
  return b;
}
Vec<3> to_parent(const Vec<9> &r, const Vec<3> &v) {
  Vec<3> b;
  for (int i = 0; i < 3; ++i) b[i] = r[3*i]*v[0] + r[3*i+1]*v[1] + r[3*i+2]*v[2];
  return b;
}
double squared(const Features &x, const Features &y) {
  // Four independent accumulators allow vectorization without fast-math.
  Vec<4> sums{};
  for (int j = 0; j < 16; ++j) {
    double d = x[j]-y[j];
    sums[j%4] += d*d;
  }
  double d = x[16]-y[16];
  return (sums[0]+sums[1]) + (sums[2]+sums[3]) + d*d;
}
}  // namespace

Pipeline::Pipeline(const YAML::Node &cfg, int side, double rate) {
  name = cfg["strategy"].as<std::string>();
  check(absolute() || local() || candidate(), "Unknown net-wrench strategy");
  const auto a = cfg["sides"][side];
  sensor = a["sensor"].as<std::string>();
  frame = a["frame"].as<std::string>();
  serial = a["serial"].as<std::string>();
  tool = a["tool"].as<std::string>();
  kind = a["kind"].as<std::string>();
  ring = a["ring"].as<int>();
  mass = a["mass"].as<double>();
  lift = a["lift"].as<bool>();
  units = vec<6>(a["units"]);
  for (double u : units) check(u > 0, "Invalid sensor scale");
  for (int j = 0; j < 7; ++j) joints[j] = a["names"][j].as<std::string>();
  for (const auto &r : a["rotations"]) {
    auto index = r[0].as<size_t>();
    check(index < 7, "Invalid joint index");
    rotations.push_back({index, vec<9>(r[1]), vec<9>(r[2]), vec<9>(r[3])});
  }
  final_rotation = vec<9>(a["final"]);
  mixed = candidate();
  startup_reference = a["startup_reference"] ? a["startup_reference"].as<bool>() : false;
  const size_t skip = mixed ? 3 : 0;
  if (const auto h = a["harmonic"]) {
    has_harmonic = true;
    check(h.size() == 18, "Invalid harmonic model");
    for (int i = 0; i < 18; ++i) harmonic[i] = vec<6>(h[i], skip);
  }
  if (const auto s = a["static"]) {
    has_static = true;
    if (!mixed) static_mass = s["mass"].as<double>();
    first = vec<3>(s["first"]);
    bias = vec<6>(s["bias"], skip);
    factor = s["factor"].as<double>();
    auto centers = s["anchors"], alpha = s["alpha"];
    check(centers.size() == alpha.size(), "Invalid RBF model");
    for (size_t i = 0; i < centers.size(); ++i)
      bases.push_back({vec<17>(centers[i]), vec<6>(alpha[i], skip)});
  }
  check(has_static + has_harmonic == (local() ? 0 : 1) && (!has_harmonic || mixed),
        "Unexpected static model");
  check(bool(a["wrist"]) == mixed, "Unexpected wrist model");
  if (mixed) {
    const auto w = a["wrist"];
    check(w.size() == 9 && lift, "Invalid wrist model or missing lift");
    for (int i = 0; i < 9; ++i) wrist[i] = vec<3>(w[i]);
  }
  if (startup_reference) {
    const auto r = a["reference"];
    check(mixed && r && r.size() == 3, "Invalid startup D reference");
    const auto ref = vec<3>(r);
    for (int i = 0; i < 3; ++i) offset[i] = ref[i];
    if (a["physical_force_bias"] && a["force_limit_N"]) {
      physical_bias = vec<3>(a["physical_force_bias"]);
      force_limit = a["force_limit_N"].as<double>();
      check(std::isfinite(force_limit) && force_limit > 0, "Invalid D force agreement limit");
    }
  }
  if (const auto c = a["support"]) {
    check(c.size()==4 && c[0].size()>=2 && c[0].size()==c[1].size(), "Invalid support pairs");
    for (size_t i = 0; i < c[0].size(); ++i)
      anchors.push_back({vec<17>(c[0][i]), vec<7>(c[1][i])});
    radius = c[2].as<double>();
    joint_radius = c[3].as<double>();
    check(std::isfinite(radius) && radius>=0 && std::isfinite(joint_radius) && joint_radius>=0,
          "Invalid support radius");
  }
  if (!absolute()) {
    const auto l = a["limits"];
    limits.step = l["step"].as<int64_t>();
    limits.gap = l["gap"].as<double>();
    limits.speed = l["speed"].as<double>();
    if (local()) {
      limits.frames = l["frames"].as<uint64_t>();
      limits.radius = l["radius"].as<double>();
      limits.max_std = vec<6>(l["max_std"]);
    } else {
      limits.duration = l["duration"].as<Ns>();
      limits.span = vec<8>(l["span"]);
    }
  }
  if (const auto b = a["notch"]) {
    notch.period = b["period"].as<double>();
    notch.jitter = b["jitter"].as<double>();
    notch.step = b["step"].as<int64_t>();
    notch.frequencies = b["frequencies"].as<std::string>();
    for (const auto &coeff : b["coefficients"]) {
      check(notch.count < notch.sections.size(), "Too many notch filters");
      notch.sections[notch.count++].coeff = vec<3>(coeff);
    }
  }
  set_rate(rate);
  reset();
}

// Inverse of the gravity transform, using this output's exact joint sample.
Vec<3> Pipeline::force_base(const Sample &s, const Six &net) const {
  auto f = to_parent(final_rotation, {net[0], net[1], net[2]});
  for (auto it = rotations.rbegin(); it != rotations.rend(); ++it) {
    const auto &r = *it;
    // Only short_window bypasses predict() and its sin/cos cache.
    const double c = local() ? std::cos(s.q[r.index]) : x[10+r.index];
    const double sn = local() ? std::sin(s.q[r.index]) : x[3+r.index];
    const auto outer = to_parent(r.outer, f), skew = to_parent(r.skew, f);
    for (int j = 0; j < 3; ++j) f[j] = c*f[j] + (1-c)*outer[j] + sn*skew[j];
    f = to_parent(r.origin, f);
  }
  return f;
}

void Pipeline::predict(const Sample &s, Six &load) {
  q = s.q;
  for (int j = 0; j < 7; ++j) {
    x[3+j] = std::sin(q[j]);
    x[10+j] = std::cos(q[j]);
  }
  Vec<3> g{0., 0., -gravity};
  for (const auto &r : rotations) {
    g = rotate(g, r.origin);
    auto outer = rotate(g, r.outer), skew = rotate(g, r.skew);
    double c = x[10+r.index], sn = x[3+r.index];
    for (int j = 0; j < 3; ++j) g[j] = c*g[j] + (1-c)*outer[j] + sn*skew[j];
  }
  g = rotate(g, final_rotation);
  for (int i = 0; i < 3; ++i) x[i] = g[i]/gravity;
  int start_col = mixed ? 3 : 0;
  if (has_harmonic) {
    load = harmonic[0];
    for (int i = 0; i < 17; ++i)
      for (int j = start_col; j < 6; ++j) load[j] += x[i]*harmonic[i+1][j];
  } else if (has_static) {
    load = bias;
    if (!mixed) for (int j = 0; j < 3; ++j) load[j] += static_mass*g[j];
    load[3] += first[1]*g[2]-first[2]*g[1];
    load[4] += first[2]*g[0]-first[0]*g[2];
    load[5] += first[0]*g[1]-first[1]*g[0];
    for (const auto &b : bases) {
      double weight = std::exp(factor * squared(x, b.x));
      for (int j = start_col; j < 6; ++j) load[j] += weight*b.alpha[j];
    }
  }
  if (mixed) {
    constexpr int indices[] = {0,1,2,7,8,9,14,15,16};
    for (int j = 0; j < 3; ++j) load[j] = 0;
    for (int i = 0; i < 9; ++i)
      for (int j = 0; j < 3; ++j) load[j] += x[indices[i]]*wrist[i][j];
  }
}

Support Pipeline::assess() const {
  if (local()) return {0,0,0,0,true};
  if (anchors.empty() || (mixed && !qualified(true))) return {};
  bool paired = false;
  double fd = std::numeric_limits<double>::infinity(), jd = fd;
  for (const auto &a : anchors) {
    const auto f2 = squared(x, a.x);
    if (!std::isfinite(f2)) return {};
    fd = std::min(fd, f2);
    double d = 0.;
    for (int j = 0; j < 7; ++j) d = std::max(d, std::abs(q[j]-a.q[j]));
    jd = std::min(jd, d);
    paired |= f2 <= radius*radius && d <= joint_radius;
  }
  fd = std::sqrt(fd);
  // On D, require both distances to pass at the same physical anchor.
  // Model disagreement depends on posture only, never on contact force.
  const bool covered = mixed ? paired && force_delta<=force_limit
                             : fd<=radius && jd<=joint_radius;
  return {fd, jd, radius, joint_radius, covered};
}

void Pump::update(Ns stamp, int value) {
  if (!last || stamp < last || stamp-last > timeout || state != value) {
    since = stamp;
    ++generation;
  }
  last = stamp;
  state = value;
}
int Pump::at(Ns stamp) const {
  return !last || stamp < since || stamp-last > timeout ? -1 : state;
}
void Notch::apply(const Sample &s, const Pump &pump, Six &v) {
  int on = pump.at(s.stamp);
  if (on != 1) {
    last = 0;
    status = on == 0 ? "PUMP_OFF" : "PUMP_UNKNOWN";
    return;
  }
  if (generation != pump.generation) last = 0;
  if (last && (s.counter-last_count != step || std::abs(s.stamp-last-period) > jitter)) {
    ++gaps;
    last = 0;
    status = "SAMPLE_GAP";
    return;
  }
  for (size_t i = 0; i < count; ++i) {
    auto &section = sections[i];
    const auto &[gain, mid, a2] = section.coeff;
    for (int j = 0; j < 6; ++j) {
      double x = v[j];
      if (!last) {
        section.u[j] = section.v[j] = (1-gain)*x;
      } else {
        double y = gain*x + section.u[j];
        section.u[j] = mid*(x-y) + section.v[j];
        section.v[j] = gain*x - a2*y;
        v[j] = y;
      }
    }
  }
  status = last ? "ACTIVE" : "PRIMING";
  last = s.stamp;
  last_count = s.counter;
  generation = pump.generation;
}

void Pipeline::set_rate(double rate) {
  check(rate >= 0 && std::isfinite(rate) && (!rate || std::isfinite(1e9/rate)), "Invalid rate");
  period = rate ? 1e9/rate : 0.;
  grid = -1;
}
bool Pipeline::take(Ns stamp) {
  if (!period) return true;
  if (grid < 0) origin = stamp;
  double index = std::floor((stamp-origin)/period);
  if (index <= grid) return false;
  grid = index;
  return true;
}
void Pipeline::reset() {
  force_delta = std::numeric_limits<double>::infinity();
  ready = absolute() || startup_reference;
  collecting = false;
  n = zero = 0;
  status = ready ? "PROFILE" : "WAITING_FOR_UNLOADED_CONFIRMATION";
  grid = -1;
  notch.last = 0;
  notch.status = notch.count ? "IDLE" : "DISABLED";
}
bool Pipeline::confirm(Ns now, const Pump &pump) {
  if (absolute() || collecting || (local() && ready) || (notch.count && pump.at(now)<0))
    return false;
  collecting = true;
  status = ready ? "REFRESHING" : "COLLECTING";
  generation = pump.generation;
  start = now;
  n = 0;
  total.fill(0.);
  m2.fill(0.);
  return true;
}
void Pipeline::cancel(const char *reason) {
  if (local()) {
    ready = false;
    n = zero = 0;
  }
  collecting = false;  // D keeps the previous completed reference.
  status = reason;
}
bool Pipeline::gap(const Sample &s) const {
  return n ? (s.counter-last_count != limits.step || s.stamp <= last || s.stamp-last > limits.gap)
           : s.stamp-start > limits.gap;
}
void Pipeline::collect(const Sample &s, const Pump &pump, const Output &o) {
  if (s.stamp <= start) return;
  if (notch.count && (generation != pump.generation || pump.at(s.stamp)<0))
    return cancel("REFERENCE_PUMP_CHANGED");
  if (gap(s)) return cancel("REFERENCE_GAP");
  if (!n) first_t = s.stamp;
  for (int j = 0; j < 8; ++j) {
    double a = j == 7 ? s.lift : s.q[j];
    low[j] = n ? std::min(a, low[j]) : a;
    high[j] = n ? std::max(a, high[j]) : a;
    if (high[j]-low[j] > limits.span[j] || (j < 7 && std::abs(s.dq[j]) > limits.speed))
      return cancel("REFERENCE_MOVING");
  }
  ++n;
  last = s.stamp;
  last_count = s.counter;
  for (int i = 0; i < 3; ++i) total[i] += o.raw[i]-o.load[i];
  if (s.stamp-first_t >= limits.duration) {
    for (int i = 0; i < 3; ++i) offset[i] = total[i]/n;
    ready = true;
    zero = s.stamp;
    collecting = false;
    status = "READY";
  }
}
bool Pipeline::window(const Sample &s, const Pump &pump, Output &o) {
  if (!ready && s.stamp <= start) return false;
  if (gap(s)) { cancel("SAMPLE_GAP"); return false; }
  last = s.stamp;
  last_count = s.counter;
  if (!n) q = s.q;
  for (int j = 0; j < 7; ++j) {
    if (std::abs(q[j]-s.q[j]) > limits.radius) { cancel("OUTSIDE_ZERO_POSE"); return false; }
  }
  if (ready) { o.load = offset; return true; }
  if (notch.count && (generation != pump.generation || pump.at(s.stamp)<0)) {
    cancel("TARE_PUMP_CHANGED");
    return false;
  }
  for (double v : s.dq) if (std::abs(v) > limits.speed) { cancel("TARE_MOVING"); return false; }
  ++n;
  for (int i = 0; i < 6; ++i) {
    double d = o.raw[i]-total[i];
    total[i] += d/n;
    m2[i] += d*(o.raw[i]-total[i]);
    if (n == limits.frames && m2[i]/n > limits.max_std[i]*limits.max_std[i]) {
      cancel("TARE_NOISY");
      return false;
    }
  }
  if (n == limits.frames) {
    offset = total;
    ready = true;
    zero = s.stamp;
    collecting = false;
    status = "READY";
  }
  return false;
}
bool Pipeline::process(const Sample &s, const Pump &pump, Output &o, Q8 *pre, int plc) {
  ++processed;
  for (int j = 0; j < 6; ++j) o.raw[j] = s.counts[j]/units[j];
  Six measured = o.raw;
  if (pre) {
    check(mixed && tool == "A10" && !notch.count, "Incompatible Q8 prefilter");
    // Raw telemetry and the unloaded reference estimator retain original samples.
    if (!pre->run(s, o.raw, plc, measured)) {
      if (collecting) cancel("Q8_INPUT_INVALID");
      return false;
    }
  } else if (notch.count) {
    Six counts = s.counts;
    notch.apply(s, pump, counts);
    for (int j = 0; j < 6; ++j) measured[j] = counts[j]/units[j];
  }
  if (!ready && !collecting) return false;
  if (local()) {
    if (!window(s, pump, o)) return false;
  } else {
    predict(s, o.load);
    if (mixed) {
      // The completing sample still belongs to the old reference epoch.
      const bool was_ready = ready;
      const auto previous = offset;
      if (collecting) collect(s, pump, o);
      if (!was_ready) return false;
      for (int j = 0; j < 3; ++j) o.load[j] += previous[j];
      if (force_limit>0) {
        double sum=0;
        for (int j=0;j<3;++j) {
          const double diff=o.load[j] - (mass*gravity*x[j] + physical_bias[j]);
          sum+=diff*diff;
        }
        force_delta=std::sqrt(sum);
      }
    }
  }
  for (int j = 0; j < 6; ++j) {
    o.net[j] = measured[j]-o.load[j];
    check(std::isfinite(o.net[j]) && std::isfinite(o.raw[j]), "Nonfinite wrench");
  }
  return take(s.stamp);
}
}  // namespace la77
