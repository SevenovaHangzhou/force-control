// ROS-free test of the actual acquisition pipeline. All numbers are fixtures.
#include "pipeline.hpp"
#include <yaml-cpp/yaml.h>
#include <cassert>
#include <cmath>
#include <iostream>
using namespace la77;

int main() {
  auto cfg=YAML::Load(R"(
strategy: D
sides:
- sensor: left_ft
  frame: left_ft_sensor_link
  tool: A10
  serial: "2640142"
  ring: 8
  mass: 3
  units: [10000,10000,10000,10000,10000,10000]
  names: [j1,j2,j3,j4,j5,j6,j7]
  kind: physical
  lift: true
  rotations: []
  final: [1,0,0,0,1,0,0,0,1]
  startup_reference: true
  reference: [1,0,0]
  physical_force_bias: [1,0,0]
  force_limit_N: 3
  wrist: [[29.41995,0,0],[0,29.41995,0],[0,0,29.41995],[10,0,0],[0,0,0],[0,0,0],[0,0,0],[0,0,0],[0,0,0]]
  static: {first: [0,0,0.25], bias: [0,0,0], anchors: [], alpha: [], factor: -0.5}
  limits: {step: 2, gap: 200000000, speed: 0.02, duration: 2000000000, span: [1,1,1,1,1,1,1,1]}
  support:
    - [[0,0,-1,0,0,0,0,0,0,0,1,1,1,1,1,1,1],[0,0,-1,1,0,0,0,0,0,0,0,1,1,1,1,1,1]]
    - [[0,0,0,0,0,0,0],[1.57079633,0,0,0,0,0,0]]
    - 0.6
    - 0.6
)");
  auto a=cfg["sides"][0];
  Sample s;
  s.stamp=1000000;
  s.counts={10000,0,-3*9.80665*10000,0,0,0};
  Output o;
  Pump pump;
  Pipeline d(cfg,0,0);
  assert(!d.assess().supported);
  assert(d.qualified(true) && !d.qualified(false));
  assert(d.process(s,pump,o) && d.assess().supported);
  for(double v:o.net) assert(std::abs(v)<1e-9);
  s.counts[0]+=150000;
  assert(d.process(s,pump,o) && d.assess().supported && std::abs(o.net[0]-15)<1e-9);
  s.q[4]=.4;
  assert(d.process(s,pump,o) && !d.assess().supported && d.disagreement()>3);
  s.q[4]=0; s.q[0]=6.283185307;
  assert(d.process(s,pump,o) && !d.assess().supported);
  s.q[0]=0;
  d.reset();
  assert(!d.assess().supported);
  assert(d.process(s,pump,o) && d.assess().supported);
  d.collecting=true;
  assert(!d.qualified(true) && !d.assess().supported);
  a.remove("physical_force_bias");
  assert(!Pipeline(cfg,0,0).qualified(true));
  a.remove("wrist");
  a["startup_reference"]=false;
  a["static"]["mass"]=3;
  a["static"]["bias"]=YAML::Load("[1,0,0,0,0,0]");
  cfg["strategy"]="profile";
  Pipeline p(cfg,0,0);
  assert(p.qualified(true) && p.qualified(false));
  assert(p.process(s,pump,o) && p.assess().supported && std::abs(o.net[0]-15)<1e-9);
  std::cout<<"PASS D + physical, reference, 15 N contact, disagreement, winding, reset, refresh\n";
}
