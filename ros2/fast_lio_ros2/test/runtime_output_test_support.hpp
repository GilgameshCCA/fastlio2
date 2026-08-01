#ifndef FAST_LIO_ROS2_RUNTIME_OUTPUT_TEST_SUPPORT_HPP
#define FAST_LIO_ROS2_RUNTIME_OUTPUT_TEST_SUPPORT_HPP

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include "runtime_output.hpp"
#include "result_adapter.hpp"
#include "output_worker.hpp"

namespace fast_lio {
namespace ros2 {
namespace test {

/**
 * Deterministic in-memory file boundary for RuntimeOutput tests.
 *
 * Tests may arm the next open, write, or flush operation. Small text payloads
 * are retained by path; binary PCD payloads are counted without retaining an
 * unbounded duplicate. This helper owns no runtime thread and must not be used
 * by production code.
 */
class MemoryFileFactory final : public RuntimeFileFactory {
 public:
  // Causes the next open operation to return failure once.
  void failNextOpen();

  // Causes the next write operation to return failure once.
  void failNextWrite();

  // Causes the next flush operation to return failure once.
  void failNextFlush();

  // Opens one in-memory file unless the next-open fault is armed.
  std::unique_ptr<RuntimeFile> open(
      const std::filesystem::path& path,
      RuntimeFileMode mode) noexcept override;

  // Returns all bytes written to one text file.
  const std::string& text(const std::filesystem::path& path) const;

  // Returns the total payload bytes accepted for one file.
  std::size_t byteCount(const std::filesystem::path& path) const;

  // Returns opened paths in deterministic call order.
  const std::vector<std::filesystem::path>& openedPaths() const;

 private:
  class File;
  friend class File;

  bool fail_next_open_ = false;
  bool fail_next_write_ = false;
  bool fail_next_flush_ = false;
  std::vector<std::filesystem::path> opened_paths_;
  std::unordered_map<std::string, std::string> text_files_;
  std::unordered_map<std::string, std::size_t> byte_counts_;
};

/** Temporary root removed only after its owning test completes. */
class TemporaryOutputRoot {
 public:
  // Creates one unique directory under the system temporary directory.
  TemporaryOutputRoot();

  // Removes the exact temporary directory created by this object.
  ~TemporaryOutputRoot();

  TemporaryOutputRoot(const TemporaryOutputRoot&) = delete;
  TemporaryOutputRoot& operator=(const TemporaryOutputRoot&) = delete;

  // Returns the absolute test output root.
  const std::filesystem::path& path() const noexcept;

 private:
  std::filesystem::path path_;
};

/** Test-only concrete sink that delegates real file/Path/PCD stages. */
class RuntimeOutputWorkerSink final : public OutputSink {
 public:
  // Takes sole runtime-output ownership and one pure message selection.
  RuntimeOutputWorkerSink(
      std::unique_ptr<RuntimeOutput> output,
      ResultMessageSelection selection = {});

  // Converts messages/rows and freezes real runtime gates before bit zero.
  ResultPreparation prepareResult(
      const QueuedFrameResult& result) noexcept override;

  // Delegates each runtime-owned result stage in frozen bit order.
  SinkOutcome consumeResultSink(
      ResultSink sink,
      const QueuedFrameResult& result) noexcept override;

  // Delegates session reset/flush/close stages and no-ops log stages.
  SinkOutcome consumeControlEventSink(
      ControlEventSink sink,
      const QueuedControlEvent& event) noexcept override;

  // Treats producer logging as a successful task-4.3 placeholder.
  SinkOutcome consumeAdapterFault(
      const QueuedAdapterFault& fault) noexcept override;

  // Treats diagnostic logging as a successful task-4.3 placeholder.
  SinkOutcome consumeInputDiagnostics(
      const InputDiagnosticsSnapshot& diagnostics) noexcept override;

  // Treats cancellation logging as a successful task-4.3 placeholder.
  SinkOutcome consumeCancellation(
      CancellationReason reason) noexcept override;

  // Delegates checked PCD/file final flushes and no-ops shutdown logging.
  SinkOutcome consumeLifecycleSink(LifecycleSink sink) noexcept override;

  // Copies the underlying runtime counters after worker join.
  RuntimeOutputSnapshot runtimeSnapshot() const noexcept;

 private:
  // Maps one closed runtime status to conservative sink evidence.
  static SinkOutcome sinkOutcome(RuntimeOutputStatus status) noexcept;

  std::unique_ptr<RuntimeOutput> output_;
  ResultMessageSelection selection_;
};

// Returns one finite identity-state result backed by caller-owned points.
core::FrameResult makeRuntimeResult(
    std::uint64_t session_id,
    double begin_time,
    const std::vector<core::PointCloudView::Point>& points);

// Converts the supplied result into mandatory odometry/TF test values.
FrameMessages makeRuntimeMessages(const core::FrameResult& result);

// Creates one runtime output using the deterministic memory file boundary.
std::unique_ptr<RuntimeOutput> makeRuntimeOutput(
    const std::filesystem::path& root,
    const std::shared_ptr<MemoryFileFactory>& files,
    bool path_enabled,
    bool position_log_enabled,
    bool pcd_enabled,
    int pcd_interval);

}  // namespace test
}  // namespace ros2
}  // namespace fast_lio

#endif  // FAST_LIO_ROS2_RUNTIME_OUTPUT_TEST_SUPPORT_HPP
