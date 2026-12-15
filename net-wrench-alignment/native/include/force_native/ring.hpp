#pragma once
#include "force_native/model.hpp"
#include <sys/mman.h>
#include <sys/stat.h>
#include <signal.h>
#include <unistd.h>
#include <cstring>
#include <cerrno>
#include <chrono>
#include <optional>

namespace force_native {
inline int64_t wall_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
}

// Runtime-LOG v1, read-only. The slot sequence is acquired both before and
// after reading selected doubles. A torn sample faults the entire poll.
class Ring {
  struct Columns {
    std::array<size_t,7> q;
    std::array<size_t,6> raw;
    size_t counter, status, al;
    std::optional<uint32_t> last;
  };
  struct Row { std::array<std::optional<Sample>,2> wrists; };
  std::array<Columns,2> arms_{};
  std::array<Row,256> rows_{};
  size_t size_{}, header_{}, slots_{}, stride_{};
  const uint8_t * mem_{};
  std::vector<size_t> offsets_;
  std::vector<double> selected_;
  int64_t last_time_{};
  uint64_t cursor_{};
  double slaves_{};
  template<typename T> T value(size_t pos) const {
    T x;
    std::memcpy(&x,mem_ + pos,sizeof x);
    return x;
  }
  uint64_t seq(size_t pos) const {
    return __atomic_load_n(reinterpret_cast<const uint64_t*>(mem_ + pos), __ATOMIC_ACQUIRE);
  }
 public:
  int pid{};
  int64_t max_age{};
  uint64_t gaps{}, cycles{};
  Ring(const Ring &) = delete;
  Ring & operator=(const Ring &) = delete;
  explicit Ring(const YAML::Node & cfg) {
    const int fd = cfg["fd"].as<int>();
    struct stat st{};
    require(::fstat(fd, &st)==0 && st.st_size>=320, "RING_FD");
    size_ = st.st_size;
    auto mapped = ::mmap(nullptr, size_, PROT_READ, MAP_SHARED, fd, 0);
    require(mapped!=MAP_FAILED, "RING_MMAP");
    mem_ = static_cast<const uint8_t*>(mapped);
    try {
      header_=value<uint32_t>(12); slots_=value<uint32_t>(16); stride_=value<uint32_t>(20);
      pid=cfg["writer_pid"].as<int>();
      slaves_=cfg["expected_slaves"].as<double>();
      max_age=cfg["age_ns"].as<int64_t>();
      auto fields=value<uint32_t>(24);
      require(std::memcmp(mem_,"RTLOGSHM",8)==0 && value<uint32_t>(8)==1 && pid>0 &&
              value<int64_t>(32)==pid && value<int64_t>(40)==cfg["created_ns"].as<int64_t>() &&
              value<int64_t>(48)==cfg["created_mono"].as<int64_t>() && slots_>=2 &&
              header_>=320+64ULL*fields && header_<=size_ && stride_>=24+8ULL*fields &&
              header_%8==0 && stride_%8==0 && slots_<=(size_-header_)/stride_ &&
              max_age>0 && slaves_>0, "RING_HEADER");
      for (auto entry: cfg["fields"]) {
        const auto index=entry[0].as<size_t>();
        const auto at=320+index*64;
        require(index<fields && entry[1].as<std::string>()==
                 std::string(reinterpret_cast<const char*>(mem_+at),strnlen(reinterpret_cast<const char*>(mem_+at),56)) &&
                value<uint32_t>(at+56)==24+8*index && mem_[at+60]==1, "RING_SCHEMA");
        offsets_.push_back(24+8*index);
      }
      require(offsets_.size()>=3, "RING_EMPTY");
      selected_.resize(offsets_.size());
      for (size_t i=0; i<2; ++i) {
        auto c=cfg["arms"][i];
        auto & a=arms_[i];
        a.q=c["q"].as<std::array<size_t,7>>();
        a.raw=c["raw"].as<std::array<size_t,6>>();
        a.counter=c["counter"].as<size_t>(); a.status=c["status"].as<size_t>(); a.al=c["al"].as<size_t>();
        for (auto j : a.q) offsets_.at(j);
        for (auto j : a.raw) offsets_.at(j);
        for (auto j : {a.counter,a.status,a.al}) offsets_.at(j);
      }
      cursor_=seq(64);
    } catch (...) { ::munmap(mapped,size_); throw; }
  }
  ~Ring() { ::munmap(const_cast<uint8_t*>(mem_),size_); }

  template<class Emit> void poll(Emit emit) {
    require((::kill(pid,0)==0 || errno==EPERM) &&
            __atomic_load_n(reinterpret_cast<const uint32_t*>(mem_+28),__ATOMIC_ACQUIRE)==1,
            "WRITER_STOPPED");
    const auto head=seq(64);
    const auto count=head-cursor_;
    if (head<cursor_ || count>=slots_ || count>rows_.size()) {
      ++gaps;
      throw std::runtime_error("RING_GAP_OR_BACKLOG");
    }
    const int64_t now=wall_ns();
    if (!count && last_time_ && now-last_time_>max_age) throw std::runtime_error("SOURCE_STALLED");
    for (size_t i=0; i<count; ++i) {
      const uint64_t id=cursor_+i+1;
      const size_t base=header_+(id%slots_)*stride_;
      if (seq(base)!=id) { ++gaps; throw std::runtime_error("RING_GAP"); }
      const auto stamp=value<int64_t>(base+8);
      for (size_t j=0;j<offsets_.size();++j) selected_[j]=value<double>(base+offsets_[j]);
      __atomic_thread_fence(__ATOMIC_ACQUIRE);
      if (seq(base)!=id) { ++gaps; throw std::runtime_error("TORN_SLOT"); }
      require(stamp>last_time_ && stamp<=now && now-stamp<=max_age,"SOURCE_TIME");
      last_time_=stamp;
      for (auto x:selected_) require(std::isfinite(x),"NONFINITE_ROW");
      const auto & v=selected_;
      require(v[0]==1 && v[1]==slaves_ && v[2]>=0 && v[2]<=max_age*1e-6,"BUS_INVALID");
      for (size_t side=0;side<2;++side) {
        auto & a=arms_[side];
        auto & entry=rows_[i].wrists[side];
        entry.reset();
        const double counter=v[a.counter];
        require(v[a.status]==0 && v[a.al]==8 && counter>=0 && counter<=UINT32_MAX &&
                counter==std::floor(counter),"WRIST_STATUS");
        const auto n=static_cast<uint32_t>(counter);
        if (a.last && n==*a.last) continue;
        require(!a.last || n>*a.last,"COUNTER_REGRESSION");
        a.last=n;
        auto & sample=entry.emplace();
        sample.counter=n; sample.stamp=stamp;
        for (size_t k=0;k<a.q.size();++k) sample.q[k]=v[a.q[k]];
        for (size_t k=0;k<a.raw.size();++k) sample.raw[k]=v[a.raw[k]];
      }
    }
    cursor_=head; cycles+=count;
    for (size_t i=0;i<count;++i)
      for (size_t j=0;j<2;++j)
        if (rows_[i].wrists[j]) emit(j,*rows_[i].wrists[j]);
  }
};
}  // namespace force_native
