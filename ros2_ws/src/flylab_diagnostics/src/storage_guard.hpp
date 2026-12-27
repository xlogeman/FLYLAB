#pragma once
#include <spawn.h>
#include <sys/wait.h>
#include <filesystem>
#include <vector>
#include <string>
#include <cerrno>
#include <stdexcept>

// Run scans outside the ROS executor. Never overlap scans for one recorder.
class StorageGuard {
  pid_t pid_ = -1;
  std::vector<std::string> args_;
  void launch() {
    std::vector<char*> argv;
    for (auto &arg : args_) argv.push_back(arg.data());
    argv.push_back(nullptr);
    pid_t child;
    if (posix_spawnp(&child, "python3", nullptr, nullptr, argv.data(), environ))
      throw std::runtime_error("Cannot start storage guard");
    pid_ = child;
  }
  bool collect(bool block) {
    int status = 0;
    pid_t result;
    do {
      result = waitpid(pid_, &status, block ? 0 : WNOHANG);
    } while (result < 0 && errno == EINTR);
    if (!result) return true;
    pid_ = -1;
    return result > 0 && WIFEXITED(status) && WEXITSTATUS(status) == 0;
  }
public:
  void start(const std::string &root, int total, int reserve, int host,
             const std::string &drive, int days, int raw_days) {
    auto script = std::filesystem::read_symlink("/proc/self/exe").parent_path() / "storage_guard.py";
    args_ = {"python3", script.string(), root, std::to_string(total), std::to_string(reserve),
             std::to_string(host), drive, std::to_string(days), std::to_string(raw_days)};
    launch();
    if (!collect(true)) throw std::runtime_error("Storage preflight failed");
  }
  bool check() {
    if (pid_ > 0 && !collect(false)) return false;
    if (pid_ < 0) launch();
    return true;
  }
  ~StorageGuard() { if (pid_ > 0) collect(true); }
};
