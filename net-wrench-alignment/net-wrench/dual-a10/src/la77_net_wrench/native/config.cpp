#include "source.hpp"
#include <atomic>
#include <csignal>
#include <poll.h>
#include <yaml-cpp/yaml.h>
#include <fcntl.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

namespace la77 {
// The one-shot validator optionally measures the A10 session zero before
// packing coefficients. No shell interpolation or resident interpreter.
YAML::Node prepare(std::array<std::string,5> paths, const SourceConfig *zero,
                   const std::atomic_bool &stop, bool validate_only) {
  std::string python = "/usr/bin/python3", module = "la77_net_wrench.prepare_cpp";
  std::string no_cache = "-B", run = "-m", phase = "validate";
  auto dir = zero ? zero->directory : "";
  auto domain = std::to_string(zero ? zero->domain : 0);
  auto slaves = std::to_string(zero ? zero->slaves : 0);
  auto age = std::to_string(zero ? zero->max_age : 0);
  char *args[] = {python.data(), no_cache.data(), run.data(), module.data(),
                  paths[0].data(), paths[1].data(), paths[2].data(), paths[3].data(),
                  paths[4].data(), zero ? dir.data() : nullptr, domain.data(),
                  slaves.data(), age.data(), validate_only ? phase.data() : nullptr, nullptr};
  int pipe_fd[2];
  check(pipe2(pipe_fd, O_CLOEXEC)==0, "Cannot open validation pipe");
  posix_spawn_file_actions_t actions;
  pid_t child{};
  int rc = posix_spawn_file_actions_init(&actions);
  if (!rc) {
    rc = posix_spawn_file_actions_adddup2(&actions, pipe_fd[1], STDOUT_FILENO);
    if (!rc) rc = posix_spawn(&child, python.c_str(), &actions, nullptr, args, environ);
    posix_spawn_file_actions_destroy(&actions);
  }
  close(pipe_fd[1]);
  std::string buffer;
  if (!rc) {
    char block[8192];
    for (;;) {
      if (stop) {
        kill(child, SIGTERM);
        rc = EINTR;
        break;
      }
      pollfd fd{pipe_fd[0], POLLIN, 0};
      int available = ::poll(&fd, 1, 100);
      if (!available || (available < 0 && errno == EINTR)) continue;
      if (available < 0) { rc = errno; break; }
      ssize_t n = read(pipe_fd[0], block, sizeof(block));
      if (n < 0 && errno == EINTR) continue;
      if (n <= 0) { rc = n < 0; break; }
      buffer.append(block, n);
    }
  }
  close(pipe_fd[0]);
  int status = 0;
  if (child > 0) {
    while (waitpid(child, &status, 0) < 0) {
      if (errno != EINTR) { rc = 1; break; }
    }
  }
  check(!rc && WIFEXITED(status) && WEXITSTATUS(status)==0, "Model validation or initialization failed");
  return YAML::Load(buffer);
}
}  // namespace la77
