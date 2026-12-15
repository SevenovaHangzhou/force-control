#pragma once
#include "model.hpp"
#include <admittance_trial_interfaces/msg/cartesian_suggestion.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <map>
#include <string_view>

namespace force_native {
using Suggestion = admittance_trial_interfaces::msg::CartesianSuggestion;
using Status = diagnostic_msgs::msg::DiagnosticStatus;

struct Demand {
  int64_t stamp{}, session{};
  double linear{}, tension{-1};
  V3 angular=V3::Zero();
};

class Bridge {
 public:
  const Model & model;
  std::string side, mode;
  int64_t ttl, sync, horizon, age;
  double linear_cap, angular_cap, tension_cap;
  Suggestion msg;

  Bridge(const Model & m, const YAML::Node & cfg) : model(m) {
    side = cfg["side"].as<std::string>();
    mode = cfg["mode"].as<std::string>();
    ttl = std::llround(cfg["ttl_ms"].as<double>()*1e6);
    sync = std::llround(cfg["pose_sync_ms"].as<double>()*1e6);
    age = std::llround(m.age*1e9);
    horizon = std::llround(m.horizon*1e9);
    linear_cap = cfg["max_speed"].as<double>();
    angular_cap = cfg["max_omega"].as<double>();
    tension_cap = cfg["tension"].as<double>();
    require(ttl>=age && age>0 && sync>0 && horizon>0 &&
            std::isfinite(linear_cap) && linear_cap>0 && std::isfinite(angular_cap) && angular_cap>0,
            "BAD_BRIDGE_LIMITS");
    msg.arm=side; msg.frame_id=cfg["frame"].as<std::string>();
    msg.tcp_frame=cfg["tcp_frame"].as<std::string>();
    msg.model_id=cfg["model_id"].as<std::string>();
    msg.config_id=cfg["config_id"].as<std::string>();
    msg.calibration_id=cfg["calibration_id"].as<std::string>();
    msg.payload_id=cfg["payload_id"].as<std::string>();
    msg.joint_names=cfg["names"].as<std::vector<std::string>>();
    require(msg.joint_names.size()==7,"BAD_JOINT_ORDER");
    msg.q0.resize(7); msg.q1.resize(7); msg.qdot1.resize(7);
  }

  Demand demand(const Status & status, int64_t now) const;
  const Suggestion & project(const Frame & f, const Demand & d, int64_t now);
};
}  // namespace force_native
