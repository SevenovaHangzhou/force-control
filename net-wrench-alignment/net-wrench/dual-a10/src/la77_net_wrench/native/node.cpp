#include "source.hpp"
#include "q8.hpp"
#include <rt_control_interfaces/msg/plc_io_state.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <la77_wrench_interfaces/srv/acquire_stream.hpp>
#include <la77_wrench_interfaces/srv/confirm_unloaded.hpp>
#include <la77_wrench_interfaces/srv/stream_lease.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <yaml-cpp/yaml.h>
#include <sys/random.h>
#include <csignal>
#include <atomic>
#include <future>
#include <cmath>
#include <map>

namespace la77 {
using namespace std::chrono_literals;
using namespace la77_wrench_interfaces::srv;
using Wrench = geometry_msgs::msg::WrenchStamped;
using Force = geometry_msgs::msg::Vector3Stamped;
using Bool = std_msgs::msg::Bool;
using Diagnostics = diagnostic_msgs::msg::DiagnosticArray;
using Status = diagnostic_msgs::msg::DiagnosticStatus;
using ParamsResult = rcl_interfaces::msg::SetParametersResult;
YAML::Node prepare(std::array<std::string,5>, const SourceConfig *, const std::atomic_bool &, bool);

namespace {
static_assert(std::atomic_bool::is_always_lock_free);
std::atomic_bool stop{false};
void quit(int) { stop = 1; }
Ns mono() { return clock_ns(CLOCK_MONOTONIC); }
Ns seconds(double x) {
  check(std::isfinite(x) && x >= 1e-9 && x < double(INT64_MAX)/1e9, "Invalid time parameter");
  return std::llround(x*1e9);
}
const char *sides[] = {"left","right"};
int mask(const std::string &s) {
  return s=="left" ? 1 : s=="right" ? 2 : s=="both" ? 3 : 0;
}
std::string token() {
  unsigned char b[16];
  check(getrandom(b,sizeof(b),0)==sizeof(b), "Lease token unavailable");
  std::string out;
  const char hex[] = "0123456789abcdef";
  for (auto byte : b) { out += hex[byte >> 4]; out += hex[byte & 15]; }
  return out;
}
Bool flag(bool b) { Bool v; v.data=b; return v; }
const char *boolean(bool b) { return b ? "True" : "False"; }
struct Lease { std::string client; int mask; Ns expiry; };
struct Arm {
  Q8 q8;
  bool observe_q8{};
  uint64_t q8_sent{}, q8_rejected{};
  rclcpp::Publisher<Wrench>::SharedPtr q8out;
  std::unique_ptr<Pipeline> pipe;
  std::string owner;
  int leases{};
  Ns since{}, stamp{}, max_age{};
  bool valid{};
  uint64_t published{};
  rclcpp::Publisher<Wrench>::SharedPtr net, raw, load;
  rclcpp::Publisher<Force>::SharedPtr base_pub;
  Force base_force;
  bool base_requested{};
  rclcpp::Publisher<Bool>::SharedPtr valid_pub, source_pub, coverage_pub;
  Wrench message;
  Support support{};
  void send(const rclcpp::Publisher<Wrench>::SharedPtr &pub, const Six &v) {
    auto &w = message.wrench;
    w.force.x=v[0]; w.force.y=v[1]; w.force.z=v[2];
    w.torque.x=v[3]; w.torque.y=v[4]; w.torque.z=v[5];
    pub->publish(message);
  }
  void clear() {
    owner.clear();
    stamp = 0;
    valid = false;
    support = {};
    q8.reset();
    pipe->reset();
  }
};
}  // namespace

class Node final : public rclcpp::Node {
  std::array<Arm,2> arms;
  SourceConfig source_cfg;
  bool startup{}, prefilter{};
  std::array<std::string,5> paths;
  SourceConfig measuring;
  std::atomic_bool cancel_zero{false};
  std::future<YAML::Node> zero_job;
  std::string state{"READY"}, detail, template_id;
  Ns retry_at{}, session_stamp{}, session_deadline{};
  static constexpr Ns zero_ttl=5400000000000LL;
  static constexpr Ns fresh_limit=30000000;
  Ns zero_stamp(const Arm &a) const {
    return a.pipe->zero ? a.pipe->zero : session_stamp;
  }
  bool zero_valid(const Arm &a, Ns now) const {
    const Ns z=zero_stamp(a);
    return state=="READY" && fault.empty() && a.pipe->ready && z>0 && z<=now &&
           now-z<zero_ttl && (!startup || mono()<session_deadline);
  }
  bool fresh(const Arm &a, Ns now) const {
    return source && a.stamp>0 && now>=a.stamp && now-a.stamp<=fresh_limit &&
           now-a.stamp<=source_cfg.max_age;
  }
  bool matched(const Arm &a,int i) const {
    const auto &p=*a.pipe;
    return p.tool=="A10" && p.serial==(i?"2640145":"2640142") &&
           p.frame==std::string(sides[i])+"_ft_sensor_link" && runtime.size()==64 &&
           !calibration.empty() && p.mass>0 && std::isfinite(p.mass);
  }
  void bind_zero() {
    session_stamp=0;
    if (session.empty()) { check(!startup,"Missing startup zero timestamp"); return; }
    check(session.find_first_not_of("0123456789")==std::string::npos,"Invalid zero time");
    session_stamp=std::stoll(session);
    const Ns now=clock_ns();
    check(session_stamp>0 && session_stamp<=now,"Future or missing zero time");
    session_deadline=mono()+std::max<Ns>(0,zero_ttl-(now-session_stamp));
  }
  uint64_t zero_attempts{}, zero_sessions{};
  std::unique_ptr<Source> source;
  std::map<std::string,Lease> leases;
  Ns expiry{INT64_MAX}, ttl{}, period{}, previous{}, max_poll{}, max_gap{};
  Ns cpu{}, interval{};
  uint64_t missed{}, overruns{};
  size_t max_cycles{};
  double rate{};
  Pump pump;
  using Plc=rt_control_interfaces::msg::PlcIoState;
  rclcpp::Subscription<Plc>::SharedPtr plc;
  struct Feedback {Ns t{};int mode{-1};} current,prior;
  int mode_at(Ns t)const{
    const auto &p=(t>=current.t)?current:prior;
    return p.t && t>=p.t && t-p.t<500000000?p.mode:-1;
  }
  std::string runtime, calibration, algorithm, session, fault;
  rclcpp::TimerBase::SharedPtr timer, health, diagnostic, watch;
  rclcpp::Subscription<Bool>::SharedPtr feedback;
  rclcpp::Publisher<Diagnostics>::SharedPtr diag;
  rclcpp::Service<AcquireStream>::SharedPtr acquire;
  rclcpp::Service<StreamLease>::SharedPtr renew, release;
  rclcpp::Service<ConfirmUnloaded>::SharedPtr confirm;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr callback;

 public:
  Node() : rclcpp::Node("la77_net_wrench") {
    const auto root = ament_index_cpp::get_package_share_directory("la77_net_wrench")+"/config/";
    auto str = [&](const char *key, const std::string &v="") {
      return declare_parameter<std::string>(key,v);
    };
    source_cfg.directory = str("shm_directory","/dev/shm");
    source_cfg.segment = str("shm_segment");
    const char *env = std::getenv("ROS_DOMAIN_ID");
    source_cfg.domain = declare_parameter<int64_t>("source_domain",env ? std::stoll(env) : 0);
    source_cfg.slaves = declare_parameter<int64_t>("expected_slaves",27);
    source_cfg.max_age = seconds(declare_parameter<double>("source_max_age_s",.2));
    period = seconds(declare_parameter<double>("poll_period_s",.001));
    rate = declare_parameter<double>("publish_rate_hz",0.);
    auto ttl_ms = declare_parameter<int64_t>("lease_ttl_ms",10000);
    check(ttl_ms>0 && ttl_ms<=UINT32_MAX && source_cfg.slaves>0, "Invalid TTL or slave count");
    ttl = ttl_ms*1000000;
    bool aux = declare_parameter<bool>("publish_auxiliary",false);
    check(str("compute_backend","native")=="native", "Use net_wrench_python for NumPy");
    startup = declare_parameter<bool>("startup_zero",false);
    paths = {str("bundle_path",root+"compensation.json"),str("model_path",root+"model.urdf"),
             str("runtime_urdf_path"),str("coverage_path",root+"coverage.json"),str("stream_config")};
    const auto cfg = prepare(paths, startup ? &source_cfg : nullptr, stop, startup);
    if (startup) template_id = cfg["template_id"].as<std::string>();
    runtime = cfg["runtime"].as<std::string>();
    calibration = cfg["calibration"].as<std::string>();
    algorithm = cfg["algorithm_id"].as<std::string>();
    if (!startup) session = cfg["session"].as<std::string>();
    pump.timeout = cfg["timeout"].as<Ns>();
    const bool enable_q8=declare_parameter<bool>("q8_observer",true);
    prefilter = declare_parameter<bool>("q8_precompensate", false);
    if (enable_q8 || prefilter) plc=create_subscription<Plc>("/plc/io_state",rclcpp::QoS(4).best_effort(),
      [this](Plc::ConstSharedPtr p){
        const Ns t=rclcpp::Time(p->header.stamp).nanoseconds(),now=clock_ns();
        if(t<=0 || t>now || now-t>=500000000 || t<current.t ||
           !p->connected || !p->data_fresh || !p->pump_output_valid ||
           !p->left_valve_output_valid || !p->right_valve_output_valid ||
           count_publishers(plc->get_topic_name())!=1){
          prior=current=Feedback{};
          for (auto &a : arms) {
            a.q8.reset();
            if (prefilter) a.valid = false;
          }
          return;
        }
        prior=current; current={t,4*int(p->vacuum_pump_on)+2*int(p->left_solenoid_on)+int(p->right_solenoid_on)};
      });
    std::string topic = cfg["pump_topic"].as<std::string>();
    if (!topic.empty()) {
      feedback = create_subscription<Bool>(topic,1,[this](Bool::ConstSharedPtr v) {
        pump.update(clock_ns(), count_publishers(feedback->get_topic_name())==1 ? int(v->data) : -1);
      });
    }
    for (int i=0; i<2; ++i) {
      Arm &a = arms[i];
      a.pipe = std::make_unique<Pipeline>(cfg,i,rate);
      if (prefilter)
        check(startup && a.pipe->candidate() && !a.pipe->notch.count && a.pipe->tool=="A10",
              "Q8 precompensation requires startup_zero, D, A10 and no fixed notch");
      a.message.header.frame_id = a.pipe->frame;
      std::string base = std::string("~/")+sides[i]+"/";
      auto qos = rclcpp::QoS(8).best_effort();
      if(enable_q8 && !a.pipe->notch.count && a.pipe->tool=="A10")
        a.q8out=create_publisher<Wrench>(base+"external_wrench_q8",qos);
      a.net = create_publisher<Wrench>(base+"external_wrench",qos);
      a.base_pub = create_publisher<Force>(base+"force_base",qos);
      a.base_force.header.frame_id = "base_footprint";
      if (aux) {
        a.raw = create_publisher<Wrench>(base+"raw_wrench",qos);
        a.load = create_publisher<Wrench>(base+"predicted_load",qos);
      }
      a.valid_pub = create_publisher<Bool>(base+"valid",1);
      a.source_pub = create_publisher<Bool>(base+"source_valid",1);
      a.coverage_pub = create_publisher<Bool>(base+"coverage_supported",1);
    }
    diag = create_publisher<Diagnostics>("~/diagnostics",4);
    timer = create_wall_timer(std::chrono::nanoseconds(period),[this]{poll();});
    timer->cancel();
    health = create_wall_timer(100ms,[this]{expire(); validity();});
    diagnostic = create_wall_timer(1s,[this]{diagnose();});
    if (startup) {
      state = "WAIT_RUNTIME_LOG";
      watch = create_wall_timer(500ms, [this]{ supervise(); });
    } else { bind_zero(); enable_acquire(); }
    auto manage = [this](bool remove) {
      return [this,remove](StreamLease::Request::SharedPtr req, StreamLease::Response::SharedPtr out) {
        expire();
        auto it=leases.find(req->lease_id);
        if (it==leases.end()) { out->reason="LEASE_UNKNOWN_OR_EXPIRED"; return; }
        if (remove) leases.erase(it);
        else { it->second.expiry=mono()+ttl; out->ttl_ms=ttl/1000000; }
        reconcile();
        out->accepted=true;
        out->reason=remove ? "RELEASED" : "RENEWED";
      };
    };
    renew=create_service<StreamLease>("~/renew",manage(false));
    release=create_service<StreamLease>("~/release",manage(true));
    confirm=create_service<ConfirmUnloaded>("~/confirm_unloaded",
      [this](ConfirmUnloaded::Request::SharedPtr req, ConfirmUnloaded::Response::SharedPtr out) {
        expire();
        auto it=leases.find(req->lease_id);
        int m=mask(req->side);
        if (it==leases.end() || (m!=1 && m!=2) || !(it->second.mask&m) || !req->unloaded_and_static) {
          out->reason="ACTIVE_SIDE_AND_UNLOADED_CONFIRMATION_REQUIRED";
          return;
        }
        auto &a=arms[m-1];
        if (startup) out->reason="REQUIRES_DUAL_SESSION_REVIEW";
        else if (a.pipe->absolute()) out->reason="STRATEGY_HAS_NO_TARE";
        else if (!a.pipe->confirm(clock_ns(),pump)) out->reason="ALREADY_READY_OR_COLLECTING_OR_PUMP_UNKNOWN";
        else {
          a.owner=req->lease_id;
          out->accepted=true;
          out->reason="COLLECTING";
        }
      });
    callback=add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter> &params) {
      ParamsResult r;
      double next=rate;
      for (const auto &p : params) {
        if (p.get_name()!="publish_rate_hz" || p.get_type()!=rclcpp::ParameterType::PARAMETER_DOUBLE) {
          r.reason="Startup parameters only except publish_rate_hz";
          return r;
        }
        next=p.as_double();
        if (next<0 || !std::isfinite(next) || (next && !std::isfinite(1e9/next))) {
          r.reason="Use a finite nonnegative rate";
          return r;
        }
      }
      if (rate!=next) for (auto &a : arms) a.pipe->set_rate(next);
      rate=next;
      r.successful=true;
      return r;
    });
    interval=mono();
    cpu=clock_ns(CLOCK_PROCESS_CPUTIME_ID);
    RCLCPP_INFO(get_logger(),"C++ dual wrist, strategy=%s, %s",arms[0].pipe->name.c_str(),
                startup ? "WAIT_RUNTIME_LOG" : "waiting for leases");
  }
  ~Node() override {
    cancel_zero = true;
    if (zero_job.valid()) zero_job.wait();
  }
  void shutdown_stream() {
    timer->cancel();
    source.reset();
    previous=0;
    for (auto &a: arms) a.clear();
    leases.clear();
    reconcile();
    validity();
  }
 private:
  void pause(const std::string &next, const std::string &reason) {
    if (acquire || source) {
      acquire.reset();
      shutdown_stream();
    }
    if (state != next || detail != reason)
      RCLCPP_WARN(get_logger(),"%s: %s",next.c_str(),reason.c_str());
    state=next;
    detail=reason;
  }
  void ready() {
    // The verified startup session owns the reader. Read leases are advisory.
    auto reader=Source::open(source_cfg,*arms[0].pipe,*arms[1].pipe);
    enable_acquire();
    for(auto &a:arms) { a.clear(); a.since=clock_ns(); }
    source=std::move(reader);
    state="READY";
    timer->reset();
    detail.clear();
    RCLCPP_INFO(get_logger(),"Dual A10 resident stream, no read lease required");
  }
  // Only the 2 Hz supervisor touches discovery and calibration. Never block the
  // executor waiting for the 8 s window or carry a lease across a source change.
  void supervise() {
    if (stop) return;
    SourceConfig current;
    try {
      current=Source::probe(source_cfg,*arms[0].pipe,*arms[1].pipe);
    } catch (const std::exception &e) {
      cancel_zero=true;
      pause("WAIT_RUNTIME_LOG",e.what());
      return;
    }
    if (zero_job.valid()) {
      if (!current.same_writer(measuring)) cancel_zero=true;
      if (zero_job.wait_for(0s)!=std::future_status::ready) return;
      try {
        auto result=zero_job.get();
        const auto bound=result["startup_source"];
        SourceConfig verified=current;
        verified.segment=bound["segment"].as<std::string>();
        verified.zero_pid=bound["writer_pid"].as<int64_t>();
        verified.zero_inode=bound["inode"].as<uint64_t>();
        verified.zero_created_ns=bound["created_ns"].as<int64_t>();
        check(!cancel_zero && current.same_writer(verified), "Writer changed while zeroing");
        check(result["template_id"].as<std::string>()==template_id,
              "Calibration or startup configuration changed; restart required");
        std::array<std::unique_ptr<Pipeline>,2> fresh;
        for (int i=0;i<2;++i) fresh[i]=std::make_unique<Pipeline>(result,i,rate);
        session=result["session"].as<std::string>();
        bind_zero();
        source_cfg=current;
        for (int i=0;i<2;++i) arms[i].pipe=std::move(fresh[i]);
        ++zero_sessions;
        ready();
      } catch (const std::exception &e) {
        retry_at=mono()+2000000000LL;
        pause("ZERO_RETRY",e.what());
      }
      return;
    }
    if (current.same_writer(source_cfg)) {
      if (!acquire) {
        try { ready(); }
        catch (const std::exception &e) { pause("WAIT_RUNTIME_LOG",e.what()); }
      }
      return;
    }
    if (mono()<retry_at) return;
    pause("ZEROING","collecting and checking both wrists");
    source_cfg.zero_pid=0;
    session.clear();
    session_stamp=session_deadline=0;
    measuring=current;
    cancel_zero=false;
    ++zero_attempts;
    zero_job=std::async(std::launch::async,[this] {
      return prepare(paths,&measuring,cancel_zero,false);
    });
  }
  void enable_acquire() {
    if (acquire) return;
    acquire = create_service<AcquireStream>("~/acquire",
      [this](AcquireStream::Request::SharedPtr req, AcquireStream::Response::SharedPtr out) {
        expire();
        if (!fault.empty() || state!="READY") { out->reason=fault.empty()?state:fault; return; }
        try {
          int m = mask(req->side);
          check(m && req->client_id.find_first_not_of(" \t\r\n\v\f")!=std::string::npos &&
                req->client_id.size()<=64, "INVALID_CLIENT_OR_SIDE");
          std::string key;
          for (const auto &[id,entry] : leases) {
            if (entry.client != req->client_id) continue;
            check(m==entry.mask, "CLIENT_SIDE_CONFLICT");
            key=id;
          }
          if (key.empty()) {
            check(leases.size()<64, "TOO_MANY_LEASES");
            key = token();
            check(!leases.count(key), "Lease token collision");
          }
          if (!source) {
            try { source = Source::open(source_cfg,*arms[0].pipe,*arms[1].pipe); }
            catch (const std::exception &e) {
              out->reason=std::string("SOURCE_UNAVAILABLE: ")+e.what();
              return;
            }
            timer->reset();
          }
          leases[key] = {req->client_id,m,mono()+ttl};
          reconcile();
          out->lease_id=key;
          out->accepted=true;
          out->reason="ACQUIRED";
          out->ttl_ms=ttl/1000000;
          out->strategy=arms[0].pipe->name;
          out->publish_rate_hz=rate;
        } catch (const std::exception &e) { out->reason=e.what(); }
      });
  }
  void reconcile() {
    expiry=INT64_MAX;
    int count[2]{};
    for (const auto &p : leases) {
      expiry=std::min(expiry,p.second.expiry);
      for (int i=0; i<2; ++i) count[i] += bool(p.second.mask & (1<<i));
    }
    bool changed=false;
    for (int i=0; i<2; ++i) {
      auto &a=arms[i];
      if (!a.owner.empty() && !leases.count(a.owner)) {
        if (a.pipe->collecting) a.pipe->cancel("CONFIRMING_CLIENT_GONE");
        a.owner.clear();
      }
      if (!startup && bool(a.leases)!=bool(count[i])) {
        changed=true;
        a.clear();
        a.since=clock_ns();
      }
      a.leases=count[i];
    }
    if (!startup && leases.empty()) {
      timer->cancel();
      source.reset();
      previous=0;
    }
    if (changed) validity();
  }
  void expire() {
    auto now=mono();
    if (now<expiry) return;
    for (auto it=leases.begin(); it!=leases.end();) {
      if (now>=it->second.expiry) it=leases.erase(it);
      else ++it;
    }
    reconcile();
  }
  void poll() {
    expire();
    if (!source) return;
    Ns begin=mono();
    if (previous) {
      Ns gap=begin-previous;
      max_gap=std::max(max_gap,gap);
      if (gap/period>=2) missed+=gap/period-1;
    }
    previous=begin;
    try {
      max_cycles=std::max(max_cycles,source->read());
      for (int i=0; i<2; ++i) {
        auto &a=arms[i];
        if (!startup && !a.leases) continue;
        if (!source->healthy(i,clock_ns())) {
          if (a.stamp) {
            a.clear();
            a.source_pub->publish(flag(false));
            a.coverage_pub->publish(flag(false));
          }
          continue;
        }
        for (size_t j=0; j<source->size[i]; ++j) {
          if (mono()>=expiry) {
            expire();
            if (!source) return;
            if (!startup && !a.leases) break;
          }
          const auto &s=source->samples[i][j];
          if (s.stamp<a.since) continue;
          Output o;
          a.stamp=s.stamp;
          // The prefilter consumes every independent sample, even at low output rates.
          const Ns sample_age = clock_ns() - s.stamp;
          const int mode = prefilter && sample_age >= 0 && sample_age <= 30000000
                             ? mode_at(s.stamp) : -1;
          bool publish=a.pipe->process(s,pump,o,prefilter ? &a.q8 : nullptr,mode);
          a.valid=a.pipe->ready && (!prefilter || a.q8.last == s.stamp);
          if (prefilter && !a.valid && a.q8.last == 0) ++a.q8_rejected;
          if (startup) {
            const Ns now=clock_ns();
            a.valid=a.valid && zero_valid(a,now) && fresh(a,now) && matched(a,i);
          }
          // Withdraw coverage on the first unsupported sample, even between
          // diagnostics and when the output rate is lower than the input rate.
          if (a.support.supported && (!a.valid || !a.pipe->assess().supported)) {
            a.support={};
            a.coverage_pub->publish(flag(false));
          }
          if (!publish || (startup && !a.valid)) continue;
          Ns age=clock_ns()-s.stamp;
          check(age>=0 && age<=source_cfg.max_age, "NET_SAMPLE_EXPIRED");
          if (mono()>=expiry) {
            expire();
            if (!source) return;
            if (!startup && !a.leases) break;
          }
          a.max_age=std::max(a.max_age,age);
          a.message.header.stamp=rclcpp::Time(s.stamp);
          a.send(a.net,o.net);
          if (a.base_requested) {
            const auto f = a.pipe->force_base(s,o.net);
            a.base_force.header.stamp = a.message.header.stamp;
            auto &v = a.base_force.vector;
            v.x = f[0]; v.y = f[1]; v.z = f[2];
            a.base_pub->publish(a.base_force);
          }
          if (a.raw) { a.send(a.raw,o.raw); a.send(a.load,o.load); }
          ++a.published;
          if (prefilter) {
            // This optional topic mirrors the primary result. Never run two banks.
            if (a.observe_q8) { a.send(a.q8out,o.net); ++a.q8_sent; }
          } else if(a.q8out && a.valid && (rate==0 || rate==500) && age<=30000000){
            Six filtered{};
            if(a.q8.run(s,o.net,mode_at(s.stamp),filtered) && a.observe_q8){
              a.send(a.q8out,filtered); ++a.q8_sent;
            }
          }else if(a.q8.last)a.q8.reset();
        }
      }
      auto elapsed=mono()-begin;
      max_poll=std::max(max_poll,elapsed);
      overruns+=elapsed>period;
    } catch (const std::exception &e) {
      if (startup) {
        pause("WAIT_RUNTIME_LOG",e.what());
        return;
      }
      fault=e.what();
      shutdown_stream();
      diagnose();
      RCLCPP_ERROR(get_logger(),"Wrench stopped: %s",fault.c_str());
    }
  }
  void validity() {
    for (auto &a : arms) {
      a.observe_q8=a.q8out && a.q8out->get_subscription_count()>0;
      if (a.q8.last && clock_ns()-a.q8.last>30000000) {
        a.q8.reset();
        if (prefilter) a.valid = false;
      }
      a.base_requested = a.base_pub->get_subscription_count() > 0;
      if (startup && (!zero_valid(a,clock_ns()) || !fresh(a,clock_ns()))) a.valid=false;
      a.support=a.valid ? a.pipe->assess() : Support{};
      a.valid_pub->publish(flag(a.valid));
      a.source_pub->publish(flag(a.valid));
      a.coverage_pub->publish(flag(a.valid && a.support.supported));
    }
  }
  void diagnose() {
    Ns t=mono(), c=clock_ns(CLOCK_PROCESS_CPUTIME_ID);
    double pct=100.*(c-cpu)/std::max<Ns>(1,t-interval);
    cpu=c;
    interval=t;
    Diagnostics msg;
    msg.header.stamp=now();
    for (int i=0; i<2; ++i) {
      auto &a=arms[i];
      auto &p=*a.pipe;
      Status d;
      d.name=std::string(get_fully_qualified_name())+"/"+sides[i];
      d.hardware_id=p.serial;
      const Ns now_ns=clock_ns();
      const bool zero_ok=zero_valid(a,now_ns), recent=fresh(a,now_ns), tool_ok=matched(a,i);
      const bool data_ok=a.valid && recent && zero_ok && tool_ok && !p.collecting;
      const Support pose=data_ok ? p.assess() : Support{};
      const bool covered=data_ok && pose.supported;
      const bool approved=tool_ok && p.qualified(startup);
      const bool ok=covered && approved;
      d.level=!fault.empty() ? Status::ERROR : ok ? Status::OK : Status::WARN;
      if (!fault.empty()) d.message=fault;
      else if (state!="READY") d.message=state;
      else if (!startup && !a.leases) d.message="IDLE";
      else if (startup && !zero_ok) d.message="ZERO_EXPIRED_OR_INVALID";
      else if (!tool_ok) d.message="TOOL_MISMATCH";
      else if (!p.ready) d.message=p.status;
      else if (!a.valid) d.message="WAITING_FOR_SAMPLES";
      else if (!recent) d.message="STALE_SAMPLE";
      else if (!approved) d.message="ALGORITHM_NOT_QUALIFIED";
      else if (p.candidate() && p.disagreement()>p.agreement_limit()) d.message="D_MODEL_DISAGREEMENT";
      else d.message=ok ? "STREAMING" : "COVERAGE_PENDING_OR_OUTSIDE";
      auto add=[&](const char *k,const std::string &v) {
        diagnostic_msgs::msg::KeyValue kv;
        kv.key=k;
        kv.value=v;
        d.values.push_back(std::move(kv));
      };
      auto number=[&](const char *k,auto v) { add(k,std::to_string(v)); };
      add("backend","rclcpp");
      number("published",a.published);
      number("processed",p.processed);
      number("ring_gaps",source ? source->gaps : 0);
      number("process_cpu_pct",pct);
      number("max_poll_us",max_poll/1000.);
      number("max_poll_cycles",max_cycles);
      number("max_poll_gap_us",max_gap/1000.);
      number("missed_poll_periods",missed);
      number("poll_overruns",overruns);
      number("max_net_age_ms",a.max_age/1e6);
      number("writer_pid",source ? source->pid : 0);
      number("source_cycles",source ? source->cycles : 0);
      add("contract_version","la77.net.v1");
      add("publication_mode",startup ? "resident" : "on_demand");
      add("source_valid",boolean(startup ? data_ok : a.valid));
      add("net_valid",boolean(data_ok));
      add("zero_valid",boolean(zero_ok));
      add("data_fresh",boolean(recent));
      add("tool_model_matched",boolean(tool_ok));
      add("pose_verified",boolean(covered));
      add("algorithm_qualified",boolean(approved));
      add("closed_loop_eligible",boolean(ok));
      number("zero_ttl_ns",zero_ttl);
      number("max_sample_age_ns",fresh_limit);
      add("static_only","True");
      add("automatic_tare",boolean(startup));
      add("startup_zero",boolean(startup));
      add("startup_state",state);
      add("startup_detail",detail);
      number("zero_attempts",zero_attempts);
      number("zero_sessions",zero_sessions);
      add("coverage_supported",boolean(covered));
      add("force_error_guaranteed","False");
      number("active_leases",a.leases);
      add("strategy",p.name);
      add("algorithm_id",algorithm);
      add("zero_mode",startup ? "startup_reviewed" : "external_session");
      number("publish_rate_hz",rate);
      add("tare_state",state=="READY" ? std::string(p.status) : state);
      number("tare_frames",p.n);
      add("q8_observer",boolean(bool(a.q8out)));
      add("q8_precompensate",boolean(prefilter));
      number("q8_rejected",a.q8_rejected);
      add("q8_learning",a.q8.learning);
      add("q8_execution",a.q8.execution);
      number("q8_quality",Q8::quality);
      number("q8_plc_mode",mode_at(clock_ns()));
      number("q8_gaps",a.q8.gaps);
      number("q8_filtered",a.q8.filtered);
      number("q8_published",a.q8_sent);
      number("q8_updates",a.q8.updates);
      number("q8_background_scans",a.q8.background_scans);
      number("q8_full_scans",a.q8.full_scans);
      number("q8_bounded_scans",a.q8.bounded_scans);
      number("q8_hz1",a.q8.bank.hz[0]);
      number("q8_hz2",a.q8.bank.hz[1]);
      number("q8_hz3",a.q8.bank.hz[2]);
      add("q8_third_state",a.q8.third);
      number("q8_third_anchor_hz",a.q8.anchor3);
      number("q8_third_history_hits",a.q8.hits);
      number("q8_third_confirmed_scans",a.q8.locks);
      number("q8_third_local_scans",a.q8.follows);
      number("q8_third_rejected_scans",a.q8.rejects);
      number("q8_frozen_frames",a.q8.freezes);
      add("notch_state",p.notch.status);
      number("notch_gaps",p.notch.gaps);
      add("notch_frequencies_hz",p.notch.frequencies);
      int on=pump.at(clock_ns());
      add("pump_on",!feedback ? "UNCONFIGURED" : on<0 ? "None" : boolean(on));
      add("bias_owner",p.candidate() ? "D_force_reference" : p.local() ? "short_window" : "r6");
      add("runtime_model_sha256",runtime);
      add("model_kind",p.candidate() ? p.name : p.kind);
      add("tool_version",p.tool);
      add("calibration_id",calibration);
      std::string zero=zero_stamp(a) ? std::to_string(zero_stamp(a)) : "";
      add("session_zero",p.name=="profile" ? session : zero);
      add("observation_only",boolean(!approved));
      number("mass_kg",p.mass);
      if (p.candidate()) {
        add("reference_stamp_ns",zero);
        if (std::isfinite(p.disagreement())) number("model_disagreement_N",p.disagreement());
        number("model_agreement_limit_N",p.agreement_limit());
      }
      if (a.valid) {
        number("source_stamp_ns",a.stamp);
        if (approved && data_ok) {
          number("feature_distance",pose.distance);
          number("joint_max_distance_rad",pose.max_joint);
          number("feature_radius",pose.radius);
          number("joint_radius_rad",pose.joint_radius);
        }
      }
      msg.status.push_back(std::move(d));
      a.max_age=0;
    }
    diag->publish(msg);
    max_poll=max_gap=max_cycles=0;
  }
};
}  // namespace la77

int main(int argc, char **argv) {
  rclcpp::init(argc,argv,rclcpp::InitOptions(),rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT,la77::quit);
  std::signal(SIGTERM,la77::quit);
  try {
    auto node=std::make_shared<la77::Node>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    while (!la77::stop && rclcpp::ok()) executor.spin_once(std::chrono::milliseconds(100));
    if (rclcpp::ok()) node->shutdown_stream();
  } catch (const std::exception &e) {
    std::fprintf(stderr,"la77_net_wrench: %s\n",e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
