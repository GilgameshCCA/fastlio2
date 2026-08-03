#ifndef FAST_LIO_ROS2_RUNTIME_OUTPUT_HPP
#define FAST_LIO_ROS2_RUNTIME_OUTPUT_HPP

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>

#include <builtin_interfaces/msg/time.hpp>
#include <nav_msgs/msg/path.hpp>

#include "fast_lio/core/fast_lio_result.hpp"

namespace fast_lio {
namespace ros2 {

struct FrameMessages;

/**
 * Single-consumer bounded Path, PCD, state, and timing output.
 *
 * RuntimeOutput is constructed before OutputWorker starts and is thereafter
 * called only by that one output thread. prepareResult() has no external side
 * effect; each later method commits exactly one frozen sink-local effect. For
 * example, the caller prepares a retained result, commits bit 0, then invokes
 * commitPath(), appendPcd(), and the enabled stream writers in ResultSink
 * order. SessionInterrupted must flush PCD/files before closeSession().
 *
 * The module owns no thread, mutex, publisher, result lease, core object, or
 * process-lifetime row history. Callers must not invoke it concurrently, retain
 * prepared Path references across the next prepareResult(), bypass the output
 * worker's ordered sink sequence, or discard a nonempty PCD segment on a
 * session reset.
 */

/** Text or binary mode requested from the narrow file boundary. */
enum class RuntimeFileMode {
  kText,
  kBinary,
};

/** One open file used only by the serial runtime output owner. */
class RuntimeFile {
 public:
  // Allows destruction through the injected file boundary.
  virtual ~RuntimeFile() = default;

  // Writes exactly size bytes and reports whether all bytes were accepted.
  virtual bool write(const void* data, std::size_t size) noexcept = 0;

  // Flushes buffered bytes to the underlying file boundary.
  virtual bool flush() noexcept = 0;
};

/** Factory boundary used for native files and deterministic fault tests. */
class RuntimeFileFactory {
 public:
  // Allows destruction through a shared injected factory.
  virtual ~RuntimeFileFactory() = default;

  // Opens/truncates one file or returns null without retrying.
  virtual std::unique_ptr<RuntimeFile> open(
      const std::filesystem::path& path,
      RuntimeFileMode mode) noexcept = 0;
};

/** Closed module outcomes mapped by the concrete OutputSink. */
enum class RuntimeOutputStatus {
  kSuccess,
  kInvalidConfiguration,
  kDirectoryCreateFailed,
  kFileOpenFailed,
  kFileWriteFailed,
  kFileFlushFailed,
  kInvalidSession,
  kInvalidResult,
  kPreparationFailed,
  kPcdFramePointLimit,
  kPcdWriteFailed,
};

/** Construction-time output policy copied from the adapter configuration. */
struct RuntimeOutputOptions {
  std::string output_directory;
  bool path_enabled = true;
  bool scan_enabled = true;
  bool body_scan_enabled = true;
  bool position_log_enabled = false;
  bool pcd_enabled = false;
  int pcd_interval = 50;
  builtin_interfaces::msg::Time path_header_stamp;
};

/**
 * Side-effect-free values and gates frozen for the current result.
 *
 * path, when non-null, is borrowed from RuntimeOutput and remains valid only
 * until the next prepareResult(), resetSession(), or owner destruction.
 * Callers may publish its value synchronously but must not retain the pointer.
 */
struct RuntimePreparedResult {
  std::uint16_t enabled_sink_mask = 0;
  const nav_msgs::msg::Path* path = nullptr;
};

/** Fixed copied state used by tests, summaries, and later logging. */
struct RuntimeOutputSnapshot {
  std::uint64_t process_retained_result_count = 0;
  std::uint64_t session_retained_result_count = 0;
  std::optional<std::uint64_t> last_delivery_sequence;
  std::size_t path_pose_count = 0;
  std::size_t path_pose_capacity = 0;
  std::size_t prepared_path_pose_capacity = 0;
  std::size_t pcd_segment_frame_count = 0;
  std::size_t pcd_segment_point_count = 0;
  std::uint64_t pcd_written_segment_count = 0;
  std::uint64_t pre_state_row_count = 0;
  std::uint64_t post_state_row_count = 0;
  std::uint64_t position_row_count = 0;
  std::uint64_t timing_row_count = 0;
  double session_average_total_seconds = 0.0;
  bool session_active = false;
};

/** Serial bounded state owner used behind the production output sink. */
class RuntimeOutput {
 public:
  static constexpr std::size_t kMaximumPathPoses = 1000;
  static constexpr std::size_t kMaximumPcdFrames = 100;
  static constexpr std::size_t kMaximumPcdPoints = 1000000;

  // Creates directories/files or returns null with the first exact failure.
  static std::unique_ptr<RuntimeOutput> create(
      RuntimeOutputOptions options,
      std::shared_ptr<RuntimeFileFactory> files,
      RuntimeOutputStatus& status) noexcept;

  // Flushes nothing implicitly; lifecycle sinks own checked finalization.
  ~RuntimeOutput();

  RuntimeOutput(const RuntimeOutput&) = delete;
  RuntimeOutput& operator=(const RuntimeOutput&) = delete;
  RuntimeOutput(RuntimeOutput&&) = delete;
  RuntimeOutput& operator=(RuntimeOutput&&) = delete;

  // Clears bounded session state after the prior segment has been flushed.
  RuntimeOutputStatus resetSession(std::uint64_t session_id) noexcept;

  // Marks the matching session closed without discarding pending PCD data.
  RuntimeOutputStatus closeSession(std::uint64_t session_id) noexcept;

  // Freezes gates, rows, and a candidate Path without an external side effect.
  RuntimeOutputStatus prepareResult(
      const core::FrameResult& result,
      const FrameMessages& messages,
      std::uint64_t delivery_sequence) noexcept;

  // Returns the current prepared gates and Path until the next preparation.
  const RuntimePreparedResult& preparedResult() const noexcept;

  // Advances retained clocks/averages after successful odometry publication.
  RuntimeOutputStatus commitRetainedResult() noexcept;

  // Commits the already published bounded Path candidate.
  RuntimeOutputStatus commitPath() noexcept;

  // Appends one dense result and writes any reached bounded PCD segment.
  RuntimeOutputStatus appendPcd(
      const core::FrameResult& result) noexcept;

  // Writes the prepared legacy pre-update state row once.
  RuntimeOutputStatus writePreState() noexcept;

  // Writes the prepared optional post-update state row once.
  RuntimeOutputStatus writePostState() noexcept;

  // Writes the prepared optional SO3 position/state row once.
  RuntimeOutputStatus writePosition() noexcept;

  // Writes the prepared optional streaming timing row once.
  RuntimeOutputStatus writeTiming() noexcept;

  // Writes and clears the current nonempty finite PCD segment.
  RuntimeOutputStatus flushPcdSegment() noexcept;

  // Flushes every opened runtime text file in deterministic order.
  RuntimeOutputStatus flushRuntimeFiles() noexcept;

  // Copies bounded counters without exposing mutable module state.
  RuntimeOutputSnapshot snapshot() const noexcept;

 private:
  class Impl;

  // Takes the fully initialized hidden state after successful creation.
  explicit RuntimeOutput(std::unique_ptr<Impl> impl) noexcept;

  std::unique_ptr<Impl> impl_;
};

// Resolves the frozen configured/ROS_HOME/current-working root precedence.
std::filesystem::path resolveRuntimeOutputRoot(
    const std::string& configured,
    const std::optional<std::string>& ros_home,
    const std::filesystem::path& current_working_directory);

// Returns the production truncating std::ofstream file boundary.
std::shared_ptr<RuntimeFileFactory> makeNativeRuntimeFileFactory();

}  // namespace ros2
}  // namespace fast_lio

#endif  // FAST_LIO_ROS2_RUNTIME_OUTPUT_HPP
