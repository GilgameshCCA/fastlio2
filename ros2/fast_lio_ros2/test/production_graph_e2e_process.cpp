#include "production_graph_e2e_process.hpp"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <csignal>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

extern char** environ;

namespace fast_lio {
namespace ros2 {
namespace test {
namespace graph_e2e {
namespace {

using namespace std::chrono_literals;

constexpr auto kTimeout = 10s;

// Throws one concise process-boundary failure.
void require(bool condition, const std::string& message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

}  // namespace

// Creates one process-unique directory below the system temporary root.
TemporaryRoot::TemporaryRoot() {
  static std::atomic<std::uint64_t> next_id{0};
  path_ = std::filesystem::temp_directory_path() /
      ("fast_lio_graph_e2e_" + std::to_string(::getpid()) + "_" +
       std::to_string(next_id.fetch_add(1)));
  std::filesystem::create_directories(path_);
}

// Removes only the directory created by this object.
TemporaryRoot::~TemporaryRoot() {
  std::error_code error;
  std::filesystem::remove_all(path_, error);
}

// Returns the absolute child runtime-output root.
const std::filesystem::path& TemporaryRoot::path() const noexcept {
  return path_;
}

// Starts the exact executable with an installed YAML and test overrides.
ChildProcess::ChildProcess(
    const std::filesystem::path& executable,
    const std::filesystem::path& config,
    const std::filesystem::path& output_root) {
  require(std::filesystem::is_regular_file(executable),
          "installed node executable is missing");
  require(std::filesystem::is_regular_file(config),
          "installed node config is missing");
  std::vector<std::string> arguments{
      executable.string(),
      "--ros-args", "--params-file", config.string(),
      "-p", "common/output_directory:=" + output_root.string(),
      "-p", "pcd_save/pcd_save_en:=false",
      "-p", "publish/path_en:=false",
      "-p", "max_iteration:=4",
      "-p", "filter_size_surf:=0.25",
      "-p", "mapping/det_range:=300.0",
      "-p", "mapping/fov_degree:=180.0",
      "-p", "preprocess/blind:=0.01",
      "-p", "point_filter_num:=1",
      "-p", "mapping/extrinsic_est_en:=true",
      "-p", "mapping/extrinsic_T:=[0.0,0.0,0.0]",
      "-p", "mapping/extrinsic_R:=[1.0,0.0,0.0,0.0,1.0,0.0,0.0,0.0,1.0]"};
  std::vector<char*> argv;
  argv.reserve(arguments.size() + 1U);
  for (auto& argument : arguments) {
    argv.push_back(argument.data());
  }
  argv.push_back(nullptr);
  const int result = ::posix_spawn(
      &pid_, executable.c_str(), nullptr, nullptr, argv.data(), environ);
  require(result == 0, "installed node process could not be started");
}

// Kills and reaps a child left running by an exceptional test path.
ChildProcess::~ChildProcess() {
  if (pid_ <= 0 || exited_) {
    return;
  }
  ::kill(pid_, SIGKILL);
  ::waitpid(pid_, nullptr, 0);
}

// Returns false once the child has exited and records its status.
bool ChildProcess::running() {
  if (exited_) {
    return false;
  }
  int status = 0;
  const pid_t result = ::waitpid(pid_, &status, WNOHANG);
  if (result == 0) {
    return true;
  }
  require(result == pid_, "installed node waitpid failed");
  recordStatus(status);
  return false;
}

// Sends SIGINT, waits for bounded clean shutdown, and returns the exit code.
int ChildProcess::interruptAndWait() {
  if (!running()) {
    return exit_code_;
  }
  require(::kill(pid_, SIGINT) == 0, "installed node SIGINT failed");
  const auto deadline = std::chrono::steady_clock::now() + kTimeout;
  while (std::chrono::steady_clock::now() < deadline) {
    if (!running()) {
      return exit_code_;
    }
    std::this_thread::sleep_for(10ms);
  }
  throw std::runtime_error("installed node did not stop after SIGINT");
}

// Converts one reaped POSIX status into the public test exit code.
void ChildProcess::recordStatus(int status) {
  exited_ = true;
  if (WIFEXITED(status)) {
    exit_code_ = WEXITSTATUS(status);
    return;
  }
  exit_code_ = WIFSIGNALED(status) ? 128 + WTERMSIG(status) : -1;
}

}  // namespace graph_e2e
}  // namespace test
}  // namespace ros2
}  // namespace fast_lio
