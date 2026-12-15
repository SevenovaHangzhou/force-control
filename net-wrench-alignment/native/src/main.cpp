#include "force_native/bridge.hpp"
#include "force_native/ring.hpp"
#include <integ_surface_alignment/node.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <openssl/sha.h>
#include <rclcpp/rclcpp.hpp>
#include <deque>
#include <iomanip>
#include <iostream>
#include <sstream>

namespace force_native {
using namespace std::chrono_literals;
using Diag = diagnostic_msgs::msg::DiagnosticArray;
using Flag = std_msgs::msg::Bool;
using Text = std_msgs::msg::String;
using Switch = std_srvs::srv::SetBool;
using Wrench = geometry_msgs::msg::WrenchStamped;
using Cup = geometry_msgs::msg::PoseStamped;
using Node = rclcpp::Node;
using Alignment = integ_surface_alignment::SurfaceAlignmentNode;
using Clock = std::chrono::steady_clock;

std::string digest(const std::string & text) {
  const auto start=text.find_first_not_of(" \t\r\n");
  if (start==std::string::npos) return {};
  const auto size=text.find_last_not_of(" \t\r\n")-start+1;
  unsigned char hash[SHA256_DIGEST_LENGTH];
  SHA256(reinterpret_cast<const unsigned char*>(text.data()+start),size,hash);
  std::ostringstream out;
  for (auto c : hash) out << std::hex << std::setw(2) << std::setfill('0') << int(c);
  return out.str();
}

void add(Status & s, const std::string & name, const std::string & value) {
  auto & kv=s.values.emplace_back();
  kv.key=name; kv.value=value;
}

struct Arm {
  Model model;
  Bridge bridge;
  const std::string side, serial, frame;
  bool enabled{}, valid{}, supported{}, graph_ok{}, model_ok{};
  int64_t last_stamp{}, session{}, enabled_at{}, last_sent{}, last_diag{}, last_graph{}, quality_ttl{};
  uint64_t samples{}, emitted{}, generation{};
  double max_age_ms{}, max_compute_ms{};
  uint64_t expired{};
  std::string reason="STARTUP";
  std::vector<Frame> frames;
  size_t next{};
  std::optional<Demand> latest;
  std::shared_ptr<Alignment> alignment;
  Node::SharedPtr adapter;
  rclcpp::Publisher<Wrench>::SharedPtr wrench;
  rclcpp::Publisher<Cup>::SharedPtr pose;
  rclcpp::Publisher<Flag>::SharedPtr source_valid, valid_pub, coverage;
  rclcpp::Publisher<Suggestion>::SharedPtr output;
  rclcpp::Publisher<Text>::SharedPtr state;
  rclcpp::Subscription<Diag>::SharedPtr status;
  rclcpp::Service<Switch>::SharedPtr input;
  explicit Arm(Node & n, const YAML::Node & cfg, bool align) :
    model(cfg), bridge(model,cfg), side(bridge.side), serial(cfg["serial"].as<std::string>()),
    frame(cfg["sensor_frame"].as<std::string>()), frames(256) {
    quality_ttl=std::llround(cfg["quality_timeout_s"].as<double>()*1e9);
    require(quality_ttl>0 && quality_ttl<=1500000000,"INVALID_QUALITY_TTL");
    const auto prefix="~/"+side+"/";
    auto qos=rclcpp::SensorDataQoS().keep_last(8);
    wrench=n.create_publisher<Wrench>(prefix+"external_wrench",qos);
    source_valid=n.create_publisher<Flag>(prefix+"source_valid",1);
    valid_pub=n.create_publisher<Flag>(prefix+"valid",1);
    coverage=n.create_publisher<Flag>(prefix+"coverage_supported",1);
    if (!align) return;
    const std::string ns="/rpz_direct/"+side;
    rclcpp::NodeOptions options;
    options.use_intra_process_comms(true).use_global_arguments(false);
    adapter=std::make_shared<Node>("rpz_dual_"+side+"_adapter",options);
    pose=n.create_publisher<Cup>("/rpz/"+side+"/actual_cup_pose",qos);
    options.arguments({"--ros-args","-r","__node:=alignment","-r","__ns:="+ns,
                       "--params-file",cfg["params_file"].as<std::string>(),
                       "-p","forward.hold_on_search_limit:=true"});
    alignment=std::make_shared<Alignment>(options);
    output=adapter->create_publisher<Suggestion>("~/"+side+"/suggestion",1);
    state=adapter->create_publisher<Text>("~/status",1);
    status=adapter->create_subscription<Diag>(ns+"/alignment/status",1,
      [this,ns](Diag::ConstSharedPtr m) {
        const auto now=wall_ns();
        try {
          require(m->status.size()==1 && m->status[0].name==ns+"/alignment/alignment","STATUS_IDENTITY");
          const auto stamp=rclcpp::Time(m->header.stamp).nanoseconds();
          require(stamp<=now && now-stamp<bridge.ttl,"STATUS_EXPIRED");
          auto & row=m->status[0];
          if (row.message=="WAIT_NEW_SAMPLE") return;
          latest=bridge.demand(row,now);
          if (!enabled) return;
          require(session==latest->session,"SESSION_CHANGED");
          if (latest->stamp<=last_sent || latest->stamp<enabled_at) return;
          send(*latest);
        } catch (const std::exception & e) {
          latest.reset();
          if (enabled) close(e.what());
        }
      });
    input=adapter->create_service<Switch>("~/set_input_enabled",
      [this](const Switch::Request::SharedPtr req, Switch::Response::SharedPtr rep) {
        if (!req->data) { close("INPUT_DISABLED"); rep->success=true; rep->message=reason; return; }
        const auto now=wall_ns();
        if (!ready(now) || !latest || latest->stamp>now || now-latest->stamp>=bridge.age) {
          rep->message="FRESH_QUALIFIED_NET_INPUT_REQUIRED"; return;
        }
        if (!enabled) {
          enabled=true; session=latest->session; enabled_at=now; last_sent=0; ++generation;
          bridge.msg.session_id=side+"-"+std::to_string(now)+"-"+std::to_string(generation);
          bridge.msg.sequence=0; reason="WAITING_FOR_FRESH_PAIR";
        }
        rep->success=true; rep->message="ENABLED";
      });
  }

  bool ready(int64_t now) const {
    return valid && supported && graph_ok && model_ok && last_stamp<=now && now-last_stamp<=30000000 &&
           last_graph<=now && now-last_graph<=350000000 && last_diag<=now && now-last_diag<=quality_ttl;
  }

  void close(const std::string & why) {
    if (enabled) {
      enabled=false; ++generation;
      Suggestion invalid;
      invalid.arm=side; invalid.valid=false; invalid.reason=why; invalid.session_id=bridge.msg.session_id;
      output->publish(invalid);
    }
    reason=why; latest.reset();
  }

  void send(const Demand & d) {
    const auto start=Clock::now();
    const auto now=wall_ns();
    require(ready(now) && now-d.stamp<=30000000, "NET_INPUT_EXPIRED");
    const Frame * found=nullptr;
    for (size_t i=1; i<=frames.size(); ++i) {
      const auto & f=frames[(next+frames.size()-i)%frames.size()];
      if (f.stamp==d.stamp) { found=&f; break; }
      if (f.stamp<d.stamp) break;
    }
    require(found && model.covered(*found),"NO_MATCHED_COVERED_FRAME");
    const auto & msg=bridge.project(*found,d,now);
    const auto at=wall_ns();
    max_compute_ms=std::max(max_compute_ms,std::chrono::duration<double,std::milli>(Clock::now()-start).count());
    max_age_ms=std::max(max_age_ms,(at-d.stamp)*1e-6);
    if (!ready(at) || at<msg.source_ns || at>=msg.valid_until_ns) {
      ++expired; throw std::runtime_error("BRIDGE_EXPIRED");
    }
    output->publish(msg);
    ++emitted; last_sent=d.stamp; reason="VALID";
  }

  void ingest(const Sample & sample, int64_t max_age) {
    auto & f=frames[next];
    f=model.evaluate(sample);
    const auto now=wall_ns();
    require(f.stamp<=now && now-f.stamp<=max_age,"NET_SAMPLE_EXPIRED");
    next=(next+1)%frames.size();
    last_stamp=f.stamp; ++samples;
    auto w=std::make_unique<Wrench>();
    w->header.stamp=rclcpp::Time(f.stamp); w->header.frame_id=frame;
    auto & force=w->wrench.force; auto & t=w->wrench.torque;
    force.x=f.net[0]; force.y=f.net[1]; force.z=f.net[2];
    t.x=f.net[3]; t.y=f.net[4]; t.z=f.net[5];
    if (pose) {
      auto p=std::make_unique<Cup>();
      p->header.stamp=w->header.stamp; p->header.frame_id=bridge.msg.frame_id;
      const auto xyz=f.cup_pose.translation();
      p->pose.position.x=xyz.x(); p->pose.position.y=xyz.y(); p->pose.position.z=xyz.z();
      const auto q=Eigen::Quaterniond(f.cup_pose.linear()).normalized();
      auto & o=p->pose.orientation;
      o.x=q.x(); o.y=q.y(); o.z=q.z(); o.w=q.w();
      pose->publish(std::move(p));
    }
    wrench->publish(std::move(w));
  }

  void flags(int64_t now, bool healthy) {
    valid=healthy && last_stamp>0 && now>=last_stamp && now-last_stamp<=30000000;
    supported=valid && model.covered(frames[(next+frames.size()-1)%frames.size()]);
    Flag msg;
    msg.data=valid; valid_pub->publish(msg); source_valid->publish(msg);
    msg.data=supported; coverage->publish(msg);
    if (enabled && !ready(now)) close("QUALIFICATION_LOST");
    if (state) {
      Text t;
      std::ostringstream json;
      json<<"{\"input_enabled\":"<<(enabled?"true":"false")<<",\"computed\":{\""<<side<<"\":"<<emitted
          <<"},\"publish_timing\":{\""<<side<<"\":{\"max_age_ms\":"<<max_age_ms
          <<",\"max_compute_ms\":"<<max_compute_ms<<",\"expired\":"<<expired<<"}}}";
      t.data=json.str(); state->publish(t);
    }
  }
};

class Process {
  Node::SharedPtr net;
  std::array<std::unique_ptr<Arm>,2> arms;
  rclcpp::Publisher<Diag>::SharedPtr diagnostics;
  rclcpp::Subscription<Text>::SharedPtr live_model;
  rclcpp::TimerBase::SharedPtr poll_timer, health_timer, diag_timer;
  std::unique_ptr<Ring> ring;
  int64_t zero_ns{}, period{}, previous{}, max_work{}, max_gap{}, max_age{};
  uint64_t missed{}, overruns{}, max_batch{};
  std::string error;
  Clock::time_point start{Clock::now()};
  std::clock_t cpu{std::clock()};

  bool session_ok(int64_t now) const {
    return error.empty() && now>=zero_ns && now-zero_ns<5400000000000LL;
  }
  void fail(const std::string & why) {
    if (!error.empty()) return;
    error=why;
    poll_timer->cancel();
    for (auto & a:arms) {
      a->close(why);
      a->flags(wall_ns(),false);
    }
    report();
    RCLCPP_ERROR(net->get_logger(),"Native force chain stopped: %s",error.c_str());
  }
  void poll() {
    const auto begin=Clock::now();
    const auto ns=std::chrono::duration_cast<std::chrono::nanoseconds>(begin.time_since_epoch()).count();
    if (previous) {
      const auto gap=ns-previous;
      max_gap=std::max(max_gap,gap);
      if (gap>=2*period) missed+=gap/period-1;
    }
    previous=ns;
    try {
      require(session_ok(wall_ns()),"SESSION_ZERO_EXPIRED");
      const auto cycles=ring->cycles;
      ring->poll([this](size_t i,const Sample & s) {
        arms[i]->ingest(s,ring->max_age);
        max_age=std::max(max_age,wall_ns()-s.stamp);
      });
      max_batch=std::max(max_batch,ring->cycles-cycles);
      const auto now=wall_ns();
      for (auto & a:arms) {
        if (a->enabled && (!a->ready(now) || now-std::max(a->last_sent,a->enabled_at)>=a->bridge.age))
          a->close("INPUT_TIMEOUT");
      }
      const auto elapsed=std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now()-begin).count();
      max_work=std::max(max_work,elapsed);
      overruns+=elapsed>period;
    } catch (const std::exception & e) { fail(e.what()); }
  }
  void health() {
    const auto now=wall_ns();
    for (auto & a:arms) a->flags(now,session_ok(now));
  }
  void report() {
    const auto now=wall_ns();
    Diag msg;
    msg.header.stamp=rclcpp::Time(now);
    const auto cpu_now=std::clock();
    const auto end=Clock::now();
    const auto cpu_pct=100.*(cpu_now-cpu)/CLOCKS_PER_SEC/
      std::max(1e-9,std::chrono::duration<double>(end-start).count());
    start=end; cpu=cpu_now;
    for (auto & a:arms) {
      auto & s=msg.status.emplace_back();
      s.name="/la77_net_wrench/"+a->side; s.hardware_id=a->serial;
      const bool valid=session_ok(now) && a->valid && a->last_stamp<=now && now-a->last_stamp<=30000000;
      const bool supported=valid && a->supported;
      s.level=!error.empty()?Status::ERROR:(supported?Status::OK:Status::WARN);
      s.message=error.empty()?(supported?"A10 static compensation":"Waiting for valid covered samples"):error;
      add(s,"source_valid",valid?"True":"False"); add(s,"coverage_supported",supported?"True":"False");
      add(s,"automatic_tare","False"); add(s,"static_only","True"); add(s,"force_error_guaranteed","False");
      add(s,"model_kind","physical"); add(s,"tool_version","A10"); add(s,"bias_owner","r6");
      add(s,"mass_kg",std::to_string(a->model.mass_kg()));
      add(s,"calibration_id",a->bridge.msg.calibration_id);
      add(s,"runtime_model_sha256",a->bridge.msg.model_id);
      add(s,"session_zero",std::to_string(zero_ns));
      add(s,"writer_pid",std::to_string(ring->pid));
      add(s,"published",std::to_string(a->samples)); add(s,"ring_gaps",std::to_string(ring->gaps));
      add(s,"source_cycles",std::to_string(ring->cycles));
      add(s,"max_poll_us",std::to_string(max_work/1000.)); add(s,"max_poll_gap_us",std::to_string(max_gap/1000.));
      add(s,"max_poll_cycles",std::to_string(max_batch)); add(s,"max_net_age_ms",std::to_string(max_age/1.e6));
      add(s,"poll_overruns",std::to_string(overruns)); add(s,"missed_poll_periods",std::to_string(missed));
      add(s,"process_cpu_pct",std::to_string(cpu_pct));
      add(s,"bridge_reason",a->reason);
      a->last_diag=supported ? now : 0;
    }
    diagnostics->publish(msg);
    max_work=max_gap=max_age=max_batch=0;
  }
 public:
  Process(const YAML::Node & cfg, rclcpp::executors::SingleThreadedExecutor & exec) {
    const auto selected=cfg["arm"].as<std::string>();
    require(selected=="both" || selected=="left" || selected=="right" || selected=="net","BAD_ARM");
    zero_ns=cfg["zero_ns"].as<int64_t>(); period=cfg["poll_ns"].as<int64_t>();
    require(period>0 && session_ok(wall_ns()),"INVALID_SESSION_OR_PERIOD");
    rclcpp::NodeOptions options;
    options.use_intra_process_comms(true).use_global_arguments(false);
    net=std::make_shared<Node>("la77_net_wrench",options);
    exec.add_node(net);
    diagnostics=net->create_publisher<Diag>("~/diagnostics",4);
    for (size_t i=0;i<arms.size();++i) {
      const std::string side=i?"right":"left";
      auto & a=arms[i];
      a=std::make_unique<Arm>(*net,cfg["arms"][i], selected==side || selected=="both");
      require(a->side==side && a->serial==(i?"2640145":"2640142"),"WRIST_IDENTITY");
      if (a->adapter) {
        exec.add_node(a->adapter);
        exec.add_node(a->alignment->get_node_base_interface());
      }
    }
    // The live model is latched. Keep this external subscription on DDS.
    rclcpp::SubscriptionOptions sub;
    sub.use_intra_process_comm=rclcpp::IntraProcessSetting::Disable;
    live_model=net->create_subscription<Text>("/robot_description",rclcpp::QoS(1).transient_local(),
      [this](Text::ConstSharedPtr xml) {
        const auto id=digest(xml->data);
        for (auto & a:arms) {
          a->model_ok=id==a->bridge.msg.model_id;
          if (!a->model_ok) { fail("RUNTIME_MODEL_MISMATCH"); return; }
        }
      },sub);
    ring=std::make_unique<Ring>(cfg["ring"]);
    poll_timer=net->create_wall_timer(std::chrono::nanoseconds(period),[this]{poll();});
    health_timer=net->create_wall_timer(100ms,[this] {
      const auto now=wall_ns();
      const bool single=net->count_publishers("/la77_net_wrench/diagnostics")==1;
      for (auto & a:arms) {
        const auto prefix="/la77_net_wrench/"+a->side+"/";
        a->graph_ok=single && net->count_publishers(prefix+"external_wrench")==1 &&
          net->count_publishers(prefix+"source_valid")==1 && net->count_publishers(prefix+"coverage_supported")==1;
        if (a->adapter) {
          a->graph_ok=a->graph_ok && net->count_publishers("/rpz/"+a->side+"/actual_cup_pose")==1 &&
            net->count_publishers("/rpz_direct/"+a->side+"/alignment/status")==1;
        }
        a->last_graph=now;
      }
      health();
    });
    diag_timer=net->create_wall_timer(1s,[this]{report();});
  }
};
}  // namespace force_native

int main(int argc, char ** argv) {
  try {
    if (argc!=2) throw std::runtime_error("Run via prepare.py with validated model and input");
    auto cfg=YAML::LoadFile("/proc/self/fd/"+std::to_string(std::stoi(argv[1])));
    ::close(std::stoi(argv[1]));
    rclcpp::init(0,nullptr);
    rclcpp::executors::SingleThreadedExecutor executor;
    force_native::Process process(cfg,executor);
    executor.spin();
    if (rclcpp::ok()) rclcpp::shutdown();
    return 0;
  } catch (const std::exception & e) {
    std::cerr<<"force_native: "<<e.what()<<'\n';
    if (rclcpp::ok()) rclcpp::shutdown();
    return 1;
  }
}
