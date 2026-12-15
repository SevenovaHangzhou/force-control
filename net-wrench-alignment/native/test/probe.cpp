#include "force_native/bridge.hpp"
#include <chrono>
#include <iostream>
#include <iomanip>
#include <vector>
#include <algorithm>

using namespace force_native;
int main(int argc,char** argv) {
  if (argc!=2) return 2;
  auto cfg=YAML::LoadFile(argv[1]);
  Model model(cfg);
  Bridge bridge(model,cfg);
  std::cout<<std::setprecision(17);
  Sample s;
  Demand d;
  d.stamp=s.stamp=1000000000;
  std::vector<double> times;
  while (std::cin>>d.linear) {
    for (double & x:d.angular) std::cin>>x;
    for (double & x:s.q) std::cin>>x;
    for (double & x:s.raw) std::cin>>x;
    const auto start=std::chrono::steady_clock::now();
    const auto frame=model.evaluate(s);
    try {
      bridge.project(frame,d,s.stamp);
    } catch (const std::runtime_error & e) {
      if (std::string(e.what())!="SINGULARITY") throw;
      std::cout<<"SINGULARITY\n";
      continue;
    }
    const auto & r=bridge.msg;
    const auto stop=std::chrono::steady_clock::now();
    times.push_back(std::chrono::duration<double,std::micro>(stop-start).count());
    auto show=[](const auto & v){for (auto x:v) std::cout<<x<<" ";};
    show(frame.net); show(r.q1); show(r.qdot1); show(r.anchor_xyz); show(r.target_xyz);
    show(r.delta_xyz); show(r.delta_rpy); show(r.linear_velocity); show(r.angular_velocity);
    show(r.net_wrench); show(r.requested_twist); show(r.anchor_quaternion); show(r.target_quaternion);
    std::cout<<"\n";
  }
  if (times.empty()) return 3;
  std::sort(times.begin(),times.end());
  std::cerr<<times[times.size()/2]<<" "<<times[times.size()*99/100]<<"\n";
}
