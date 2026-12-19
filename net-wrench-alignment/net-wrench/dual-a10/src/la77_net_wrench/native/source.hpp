#pragma once
#include "pipeline.hpp"
#include <memory>
#include <ctime>

namespace la77 {
inline Ns clock_ns(clockid_t id = CLOCK_REALTIME) {
  timespec t{};
  clock_gettime(id, &t);
  return t.tv_sec*1000000000LL+t.tv_nsec;
}
struct SourceConfig {
  std::string directory, segment;
  int64_t domain{}, slaves{};
  Ns max_age{};
  int64_t zero_pid{}, zero_created_ns{};
  uint64_t zero_inode{};
  bool same_writer(const SourceConfig &other) const {
    return zero_pid > 0 && zero_pid == other.zero_pid && zero_inode == other.zero_inode &&
           zero_created_ns == other.zero_created_ns && segment == other.segment;
  }
};

// Owned exclusively by the single-threaded executor. Validate the entire
// batch, even duplicate counts and the wrist that currently has no lease.
class Source {
 public:
  static std::unique_ptr<Source> open(const SourceConfig &, const Pipeline &, const Pipeline &);
  // Low-rate discovery only. Never call this from the sample-processing loop.
  static SourceConfig probe(SourceConfig, const Pipeline &, const Pipeline &);
  ~Source();
  size_t read();
  bool healthy(int i, Ns now) const {
    return latest[i] && now >= latest[i] && now-latest[i] <= config.max_age;
  }
  std::array<std::array<Sample, 256>, 2> samples{};
  std::array<size_t, 2> size{};
  int64_t pid{};
  uint64_t cycles{}, gaps{};
 private:
  struct Indices {
    std::array<uint32_t, 7> q, dq;
    std::array<uint32_t, 6> counts;
    uint32_t lift{}, counter{}, status{}, al{};
  } index[2];
  SourceConfig config;
  const char *data{};
  size_t length{};
  uint32_t header{}, slots{}, stride{}, link{}, slaves{}, age{};
  uint64_t cursor{};
  Ns stamp{}, latest[2]{};
  int64_t count[2]{-1, -1};
  bool active() const;
  void bind(const std::string &, const Pipeline &, const Pipeline &);
};
}  // namespace la77
