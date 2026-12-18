#include "source.hpp"
#include <fcntl.h>
#include <signal.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <sstream>
#include <unordered_map>

namespace la77 {
namespace {
template<class T> T load(const char *p) {
  T v;
  std::memcpy(&v,p,sizeof(T));
  return v;
}
template<class T> T acquire(const char *p) {
  return __atomic_load_n(reinterpret_cast<const T *>(p), __ATOMIC_ACQUIRE);
}
}
Source::~Source() {
  if (data) munmap(const_cast<char *>(data), length);
}
std::unique_ptr<Source> Source::open(const SourceConfig &cfg, const Pipeline &l, const Pipeline &r) {
  std::unique_ptr<Source> result;
  auto try_file = [&](const std::string &path) {
    auto candidate = std::make_unique<Source>();
    candidate->config = cfg;
    try { candidate->bind(path, l, r); }
    catch (const std::runtime_error &) {
      if (!cfg.segment.empty()) throw;
      return;
    }
    check(!result, "Multiple matching Runtime-LOG sources");
    result = std::move(candidate);
  };
  if (!cfg.segment.empty()) try_file(cfg.segment);
  else for (const auto &e : std::filesystem::directory_iterator(cfg.directory))
    if (e.path().filename().string().rfind("runtime-log.", 0) == 0) try_file(e.path());
  check(bool(result), "No matching active Runtime-LOG source");
  return result;
}
SourceConfig Source::probe(SourceConfig cfg, const Pipeline &l, const Pipeline &r) {
  cfg.segment.clear();
  cfg.zero_pid = 0;
  auto current = open(cfg, l, r);
  auto seq = current->cursor;
  check(seq > 0, "Waiting for first Runtime-LOG cycle");
  auto row = current->data + current->header + (seq % current->slots) * current->stride;
  auto t = load<Ns>(row+8);
  auto now = clock_ns();
  check(acquire<uint64_t>(row) == seq && t > 0 && now >= t && now-t <= cfg.max_age,
        "Runtime-LOG head is stale");
  return current->config;
}
bool Source::active() const {
  return acquire<uint32_t>(data+28) == 1 && load<int64_t>(data+32) == pid &&
         load<int64_t>(data+48) == config.zero_created_ns &&
         (::kill(pid, 0) == 0 || errno == EPERM);
}
void Source::bind(const std::string &path, const Pipeline &l, const Pipeline &r) {
  int fd = ::open(path.c_str(), O_RDONLY|O_CLOEXEC|O_NONBLOCK);
  check(fd >= 0, "Cannot open Runtime-LOG");
  struct stat st{};
  if (fstat(fd, &st) || !S_ISREG(st.st_mode) || st.st_size < 320) {
    close(fd);
    throw std::runtime_error("Invalid Runtime-LOG file");
  }
  length = st.st_size;
  void *p = mmap(nullptr, length, PROT_READ, MAP_SHARED, fd, 0);
  close(fd);
  check(p != MAP_FAILED, "Cannot map Runtime-LOG");
  data = static_cast<const char *>(p);
  check(!std::memcmp(data,"RTLOGSHM",8) && load<uint32_t>(data+8)==1, "Invalid Runtime-LOG v1");
  header = load<uint32_t>(data+12);
  slots = load<uint32_t>(data+16);
  stride = load<uint32_t>(data+20);
  size_t fields = load<uint32_t>(data+24);
  check(slots && header%8==0 && stride%8==0 && header >= 320+64*fields &&
        stride >= 24+8*fields && length >= header+size_t(slots)*stride, "Invalid ring layout");
  pid = load<int64_t>(data+32);
  if (config.zero_pid) {
    check(pid == config.zero_pid && st.st_ino == config.zero_inode &&
          load<int64_t>(data+48) == config.zero_created_ns, "Runtime-LOG writer changed since startup zero");
  }
  config.segment = path;
  config.zero_pid = pid;
  config.zero_inode = st.st_ino;
  config.zero_created_ns = load<int64_t>(data+48);
  check(pid > 0 && pid <= INT32_MAX && active(), "Inactive Runtime-LOG");
  std::istringstream info(std::string(data+192, strnlen(data+192,128)));
  std::string word;
  bool found = false;
  while (info >> word) found |= word == "ROS_DOMAIN_ID="+std::to_string(config.domain);
  check(found, "Runtime-LOG domain mismatch");
  std::unordered_map<std::string,uint32_t> columns;
  for (size_t i=0; i<fields; ++i) {
    const char *field = data+320+64*i;
    auto offset = load<uint32_t>(field+56);
    check(offset == 24+i*8 && field[60] == 1, "Invalid ring column");
    auto &col = columns[std::string(field,strnlen(field,56))];
    col = col ? UINT32_MAX : offset;
  }
  auto column = [&](const std::string &name) {
    auto offset = columns[name];
    if (!offset || offset == UINT32_MAX) throw std::runtime_error("Missing or duplicate "+name);
    return offset;
  };
  link = column("ethercat_master/link_up");
  slaves = column("ethercat_master/slaves_responding");
  age = column("ethercat_domain/process_data_age_ms");
  for (int i=0; i<2; ++i) {
    const auto &a = i ? r : l;
    auto &idx = index[i];
    if (a.lift) idx.lift = column("updown/position");
    for (int j=0; j<7; ++j) {
      idx.q[j] = column(a.joints[j]+"/position");
      idx.dq[j] = column(a.joints[j]+"/velocity");
    }
    for (int j=0; j<6; ++j)
      idx.counts[j] = column(a.sensor+"/channel_"+std::to_string(j+1)+"_raw");
    idx.al = column("ethercat_slave_"+std::to_string(a.ring)+"/al_state");
    idx.counter = column(a.sensor+"/sample_counter_raw");
    idx.status = column(a.sensor+"/status_code_raw");
  }
  cursor = acquire<uint64_t>(data+64);
}
size_t Source::read() {
  check(active(), "Runtime-LOG producer stopped");
  const auto head = acquire<uint64_t>(data+64);
  const auto now = clock_ns();
  if (head < cursor || head-cursor > slots) {
    ++gaps;
    throw std::runtime_error("Ring overrun or head regression");
  }
  const size_t rows = std::min<uint64_t>(head-cursor, 256);
  size.fill(0);
  for (size_t k = 0; k < rows; ++k) {
    ++cursor;
    const auto *slot = data+header+(cursor%slots)*stride;
    auto verify = [&]() {
      if (acquire<uint64_t>(slot) != cursor) {
        ++gaps;
        throw std::runtime_error("Ring slot overwritten");
      }
    };
    verify();
    auto value = [&](uint32_t off) {
      double v = load<double>(slot+off);
      check(std::isfinite(v), "Nonfinite process data");
      return v;
    };
    auto t = load<Ns>(slot+8);
    check(t > stamp && now >= t && now-t <= config.max_age, "Invalid source time or stale sample");
    stamp = t;
    check(value(link)==1 && value(slaves)==config.slaves && value(age)>=0 &&
          value(age) <= config.max_age/1e6, "Invalid EtherCAT state");
    for (int i=0; i<2; ++i) {
      const auto &idx = index[i];
      double c = value(idx.counter);
      check(value(idx.al)==8 && value(idx.status)==0 && c>=0 && c<=UINT32_MAX &&
            c==std::floor(c) && c>=count[i], i ? "Invalid right wrist" : "Invalid left wrist");
      Sample &s = samples[i][size[i]];
      s.stamp = t;
      s.counter = static_cast<int64_t>(c);
      for (int j=0; j<7; ++j) {
        s.q[j] = value(idx.q[j]);
        s.dq[j] = value(idx.dq[j]);
      }
      if (idx.lift) s.lift = value(idx.lift);
      for (int j=0; j<6; ++j) s.counts[j] = value(idx.counts[j]);
      if (s.counter != count[i]) {
        count[i] = s.counter;
        latest[i] = t;
        ++size[i];
      }
    }
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    verify();
  }
  cycles += rows;
  check(!stamp || (now >= stamp && now-stamp <= config.max_age), "Runtime-LOG stopped advancing");
  return rows;
}
}  // namespace la77
