// Offline only. One packed config line followed by (Sample, int64 PLC mode) records.
// Output per row: unfiltered net, postfilter, prefilter, predicted load, prefilter state.
#include "q8.hpp"
#include <yaml-cpp/yaml.h>
#include <iostream>
#include <limits>
#include <algorithm>

int main(int argc, char **argv) {
  using namespace la77;
  check(argc == 2, "Provide side index");
  const int side = std::stoi(argv[1]);
  check(side == 0 || side == 1, "Bad side");
  std::ios::sync_with_stdio(false);
  std::cin.tie(nullptr);
  std::string line;
  std::getline(std::cin, line);
  auto cfg = YAML::Load(line);
  Pipeline orig(cfg,side,0), pre(cfg,side,0), slow(cfg,side,50);
  Q8 postbank, prebank, slowbank;
  Pump pump;
  struct Row { Sample s; int64_t mode; } row;
  static_assert(sizeof(Row)==24*8);
  while (std::cin.read(reinterpret_cast<char*>(&row),sizeof(row))) {
    const auto &s = row.s;
    const auto mode = int(row.mode);
    Output a{}, b{}, c{};
    const auto untouched = s.counts;
    check(orig.process(s,pump,a), "Expected startup reference");
    Six post{};
    bool valid = postbank.run(s,a.net,mode,post);
    bool ok = pre.process(s,pump,b,&prebank,mode);
    bool emit = slow.process(s,pump,c,&slowbank,mode);
    check(ok==valid && (!emit || ok), "Filter validity mismatch");
    check(s.counts==untouched && b.raw==a.raw, "Raw input changed");
    if (ok) {
      check(a.load==b.load, "Compensation model changed");
      check(mode>=4 || (post==a.net && b.net==a.net), "Pump-off bypass differs");
      check(!emit || c.net==b.net, "Decimation changed the filter");
    }
    check(prebank.filtered==slowbank.filtered, "Filter skipped input");
    Vec<25> out{};
    out.fill(std::numeric_limits<double>::quiet_NaN());
    std::copy_n(a.net.begin(),6,out.begin());
    if (ok) {
      std::copy_n(post.begin(),6,out.begin()+6);
      std::copy_n(b.net.begin(),6,out.begin()+12);
    }
    std::copy_n(a.load.begin(),6,out.begin()+18);
    out[24]=!ok ? -1 : (prebank.on ? 1 : 0);
    std::cout.write(reinterpret_cast<const char*>(out.data()),sizeof(out));
  }
  return std::cin.gcount()==0 ? 0 : 1;
}
