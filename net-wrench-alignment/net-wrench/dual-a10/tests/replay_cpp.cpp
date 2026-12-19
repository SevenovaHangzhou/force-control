// Test-only binary protocol, no ROS. Inputs are local native-endian NumPy arrays.
#include "pipeline.hpp"
#include <yaml-cpp/yaml.h>
#include <chrono>
#include <iostream>
#include <limits>

namespace la77 {
struct OfflineReplay {
  static void begin(Pipeline &p, const Sample &s, Ns duration, const Pump &pump) {
    if (duration && !p.absolute()) {
      p.limits.duration = duration;
      check(p.confirm(s.stamp-1, pump), "Reference rejected");
    }
  }
};
}  // namespace la77

int main() {
  using namespace la77;
  using Clock = std::chrono::steady_clock;
  static_assert(sizeof(Sample)==23*8);
  std::ios::sync_with_stdio(false);
  std::cin.tie(nullptr);
  std::string json;
  std::getline(std::cin,json);
  auto cfg=YAML::Load(json);
  Pipeline p[2]={{cfg,0,0.},{cfg,1,0.}};
  Pump pump;
  pump.timeout=cfg["timeout"].as<Ns>();
  struct Row { Sample samples[2]; Ns duration[2]; Ns feedback; } row;
  static_assert(sizeof(Row)==49*8);
  while (std::cin.read(reinterpret_cast<char *>(&row),sizeof(row))) {
    if (row.feedback>=-1) pump.update(row.samples[0].stamp-1,row.feedback);
    for (int i=0; i<2; ++i)
      OfflineReplay::begin(p[i],row.samples[i],row.duration[i],pump);
    Output o[2];
    auto begin=Clock::now();
    bool l=row.samples[0].stamp && p[0].process(row.samples[0],pump,o[0]);
    bool r=row.samples[1].stamp && p[1].process(row.samples[1],pump,o[1]);
    auto ns=std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now()-begin).count();
    Vec<17> out{};
    for (int i=0; i<2; ++i) {
      for (int j=0; j<6; ++j)
        out[6*i+j]=(i?r:l) ? o[i].net[j] : std::numeric_limits<double>::quiet_NaN();
      out[12+i]=p[i].zero;
      out[14+i]=p[i].notch.gaps;
    }
    out[16]=ns;
    std::cout.write(reinterpret_cast<char *>(&out),sizeof(out));
  }
  return std::cin.gcount()==0 ? 0 : 1;
}
