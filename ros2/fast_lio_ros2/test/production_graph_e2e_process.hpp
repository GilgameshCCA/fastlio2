#ifndef FAST_LIO_ROS2_PRODUCTION_GRAPH_E2E_PROCESS_HPP
#define FAST_LIO_ROS2_PRODUCTION_GRAPH_E2E_PROCESS_HPP

#include <filesystem>

#include <sys/types.h>

namespace fast_lio {
namespace ros2 {
namespace test {
namespace graph_e2e {

/**
 * Process/filesystem boundary for the installed graph test.
 *
 * TemporaryRoot owns one exact runtime directory. ChildProcess owns one exact
 * installed-node PID and provides bounded SIGINT shutdown. These test helpers
 * do not inspect ROS messages, core state, or production source-private types.
 */

/** Exact temporary output root removed after the installed child exits. */
class TemporaryRoot {
 public:
  // Creates one process-unique directory below the system temporary root.
  TemporaryRoot();

  // Removes only the directory created by this object.
  ~TemporaryRoot();

  TemporaryRoot(const TemporaryRoot&) = delete;
  TemporaryRoot& operator=(const TemporaryRoot&) = delete;

  // Returns the absolute child runtime-output root.
  const std::filesystem::path& path() const noexcept;

 private:
  std::filesystem::path path_;
};

/** Recoverable child-process owner for the installed production executable. */
class ChildProcess {
 public:
  // Starts the exact executable with an installed YAML and test overrides.
  ChildProcess(
      const std::filesystem::path& executable,
      const std::filesystem::path& config,
      const std::filesystem::path& output_root);

  // Kills and reaps a child left running by an exceptional test path.
  ~ChildProcess();

  ChildProcess(const ChildProcess&) = delete;
  ChildProcess& operator=(const ChildProcess&) = delete;

  // Returns false once the child has exited and records its status.
  bool running();

  // Sends SIGINT, waits for bounded clean shutdown, and returns the exit code.
  int interruptAndWait();

 private:
  // Converts one reaped POSIX status into the public test exit code.
  void recordStatus(int status);

  pid_t pid_ = -1;
  bool exited_ = false;
  int exit_code_ = -1;
};

}  // namespace graph_e2e
}  // namespace test
}  // namespace ros2
}  // namespace fast_lio

#endif  // FAST_LIO_ROS2_PRODUCTION_GRAPH_E2E_PROCESS_HPP
