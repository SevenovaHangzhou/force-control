// Standalone, deterministic regression for the observation branch. No ROS or hardware.
#include "q8.hpp"
#include <iostream>
#include <string_view>

int main() {
  using namespace la77;
  using namespace std::literals;
  Sample s{};
  Q8 filter;
  Six x{}, y{};
  auto step = [&](int mode) {
    s.stamp += 2000000;
    s.counter += 2;
    const auto original = x;
    bool ok = filter.run(s, x, mode, y);
    check(original == x, "Modified unfiltered input");
    return ok;
  };
  x[2] = 15.3;
  for (int k=0; k<750; ++k)
    check(step(0) && y == x, "Pump off must bypass exactly");
  check(filter.off_t > 0, "Missing stationary background");
  double before=0, after=0;
  for (int k=0; k<2000; ++k) {
    const double t = k/Q8::fs;
    x[2] = 15.3 + std::sin(2*Q8::pi*40*t) + std::sin(2*Q8::pi*80*t);
    x[3] = 0.2*std::sin(2*Q8::pi*40*t);
    check(step(4) && filter.on, "Pump-on filter inactive");
    if (k>=1500) {
      before += std::pow(x[2]-15.3,2);
      after += std::pow(y[2]-15.3,2);
    }
  }
  check(filter.updates > 0 && after < 0.02*before, "Stationary tracking failed");
  for (int k=0; k<900; ++k) {
    s.q[2] += 0.0012;
    x[2] = 15.3 + std::sin(2*Q8::pi*39*k/Q8::fs);
    check(step(k<300 ? 6 : k<600 ? 7 : 5) && filter.on, "Lost filter during valve change");
    check(filter.learning == "BOUNDED"sv, "Unexpected unrestricted learning");
  }
  const auto lines = filter.bank.hz;
  const auto samples = filter.filtered;
  x[2] += 20;
  check(step(7) && filter.learning == "FROZEN"sv, "Shock must freeze learning");
  check(filter.bank.hz == lines && filter.filtered == samples+1, "Frozen filter stopped");
  s.counter += 2;
  check(!step(7) && !filter.on && filter.gaps==1, "Missed counter discontinuity");
  check(step(7) && filter.on, "No recovery after gap");
  check(!step(-1) && !filter.on, "Unknown PLC state must invalidate output");
  check(step(0) && y == x, "No recovery after invalid input");
  std::cout << "PASS Q8 tracking, valve transitions, shock, gap, invalid PLC and bypass\n";
}
