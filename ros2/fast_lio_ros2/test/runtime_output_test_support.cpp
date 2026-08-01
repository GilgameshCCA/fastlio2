#include "runtime_output_test_support.hpp"

#include <atomic>
#include <stdexcept>
#include <system_error>
#include <utility>
#include <variant>

namespace fast_lio {
namespace ros2 {
namespace test {

class MemoryFileFactory::File final : public RuntimeFile {
 public:
  // Retains the factory/path needed for deterministic operations.
  File(
      MemoryFileFactory& owner,
      std::filesystem::path path,
      RuntimeFileMode mode)
      : owner_(owner), path_(std::move(path)), mode_(mode) {}

  // Accepts bytes unless the factory's next-write fault is armed.
  bool write(const void* data, std::size_t size) noexcept override {
    if (owner_.fail_next_write_) {
      owner_.fail_next_write_ = false;
      return false;
    }
    const std::string key = path_.string();
    owner_.byte_counts_[key] += size;
    if (mode_ == RuntimeFileMode::kText) {
      owner_.text_files_[key].append(
          static_cast<const char*>(data), size);
    }
    return true;
  }

  // Completes unless the factory's next-flush fault is armed.
  bool flush() noexcept override {
    if (!owner_.fail_next_flush_) {
      return true;
    }
    owner_.fail_next_flush_ = false;
    return false;
  }

 private:
  MemoryFileFactory& owner_;
  std::filesystem::path path_;
  RuntimeFileMode mode_;
};

// Causes the next open operation to return failure once.
void MemoryFileFactory::failNextOpen() {
  fail_next_open_ = true;
}

// Causes the next write operation to return failure once.
void MemoryFileFactory::failNextWrite() {
  fail_next_write_ = true;
}

// Causes the next flush operation to return failure once.
void MemoryFileFactory::failNextFlush() {
  fail_next_flush_ = true;
}

// Opens one in-memory file unless the next-open fault is armed.
std::unique_ptr<RuntimeFile> MemoryFileFactory::open(
    const std::filesystem::path& path,
    RuntimeFileMode mode) noexcept {
  opened_paths_.push_back(path);
  if (fail_next_open_) {
    fail_next_open_ = false;
    return nullptr;
  }
  text_files_[path.string()].clear();
  byte_counts_[path.string()] = 0U;
  return std::make_unique<File>(*this, path, mode);
}

// Returns all bytes written to one text file.
const std::string& MemoryFileFactory::text(
    const std::filesystem::path& path) const {
  return text_files_.at(path.string());
}

// Returns the total payload bytes accepted for one file.
std::size_t MemoryFileFactory::byteCount(
    const std::filesystem::path& path) const {
  return byte_counts_.at(path.string());
}

// Returns opened paths in deterministic call order.
const std::vector<std::filesystem::path>&
MemoryFileFactory::openedPaths() const {
  return opened_paths_;
}

// Creates one unique directory under the system temporary directory.
TemporaryOutputRoot::TemporaryOutputRoot() {
  static std::atomic<std::uint64_t> next_id{0};
  path_ = std::filesystem::temp_directory_path() /
      ("fast_lio_runtime_output_" +
       std::to_string(next_id.fetch_add(1)));
  std::filesystem::create_directories(path_);
  path_ = std::filesystem::absolute(path_);
}

// Removes the exact temporary directory created by this object.
TemporaryOutputRoot::~TemporaryOutputRoot() {
  std::error_code error;
  std::filesystem::remove_all(path_, error);
}

// Returns the absolute test output root.
const std::filesystem::path& TemporaryOutputRoot::path() const noexcept {
  return path_;
}

// Takes sole runtime-output ownership and one pure message selection.
RuntimeOutputWorkerSink::RuntimeOutputWorkerSink(
    std::unique_ptr<RuntimeOutput> output,
    ResultMessageSelection selection)
    : output_(std::move(output)), selection_(selection) {}

// Converts messages/rows and freezes real runtime gates before bit zero.
ResultPreparation RuntimeOutputWorkerSink::prepareResult(
    const QueuedFrameResult& result) noexcept {
  try {
    if (!result.lease) {
      return {{SinkStatus::kFailure, false}, 0U};
    }
    FrameMessageConversion converted =
        convertFrameResultMessages(*result.lease, selection_);
    if (!converted.value) {
      return {{SinkStatus::kFailure, false}, 0U};
    }
    const RuntimeOutputStatus status = output_->prepareResult(
        *result.lease, *converted.value, result.delivery_sequence);
    if (status != RuntimeOutputStatus::kSuccess) {
      return {sinkOutcome(status), 0U};
    }
    return {
        {}, output_->preparedResult().enabled_sink_mask};
  } catch (...) {
    return {{SinkStatus::kFailure, false}, 0U};
  }
}

// Delegates each runtime-owned result stage in frozen bit order.
SinkOutcome RuntimeOutputWorkerSink::consumeResultSink(
    ResultSink sink,
    const QueuedFrameResult& result) noexcept {
  try {
    switch (sink) {
      case ResultSink::kOdometryPublish:
        return sinkOutcome(output_->commitRetainedResult());
      case ResultSink::kTfPublish:
      case ResultSink::kCloudRegisteredPublish:
      case ResultSink::kCloudRegisteredBodyPublish:
      case ResultSink::kFrameLog:
        return {};
      case ResultSink::kPathPublishCommit:
        return sinkOutcome(output_->commitPath());
      case ResultSink::kPcdAppendOrSegmentWriteCommit:
        return sinkOutcome(output_->appendPcd(*result.lease));
      case ResultSink::kPreStateWrite:
        return sinkOutcome(output_->writePreState());
      case ResultSink::kPostStateWrite:
        return sinkOutcome(output_->writePostState());
      case ResultSink::kPositionWrite:
        return sinkOutcome(output_->writePosition());
      case ResultSink::kTimingWrite:
        return sinkOutcome(output_->writeTiming());
    }
  } catch (...) {
    return {SinkStatus::kFailure, true};
  }
  return {SinkStatus::kFailure, false};
}

// Delegates session reset/flush/close stages and no-ops log stages.
SinkOutcome RuntimeOutputWorkerSink::consumeControlEventSink(
    ControlEventSink sink,
    const QueuedControlEvent& event) noexcept {
  try {
    switch (sink) {
      case ControlEventSink::kSessionStateResetCommit:
        return sinkOutcome(output_->resetSession(
            std::get<core::SessionStarted>(event.event).session_id));
      case ControlEventSink::kPcdSegmentFlush:
        return sinkOutcome(output_->flushPcdSegment());
      case ControlEventSink::kRuntimeFilesFlush:
        return sinkOutcome(output_->flushRuntimeFiles());
      case ControlEventSink::kSessionStateCloseCommit:
        return sinkOutcome(output_->closeSession(
            std::get<core::SessionInterrupted>(event.event).old_session_id));
      case ControlEventSink::kSessionStartedLog:
      case ControlEventSink::kSessionSummaryLog:
      case ControlEventSink::kImuInitializationLog:
      case ControlEventSink::kTerminalFaultLog:
        return {};
    }
  } catch (...) {
    return {SinkStatus::kFailure, true};
  }
  return {SinkStatus::kFailure, false};
}

// Treats producer logging as a successful task-4.3 placeholder.
SinkOutcome RuntimeOutputWorkerSink::consumeAdapterFault(
    const QueuedAdapterFault& fault) noexcept {
  (void)fault;
  return {};
}

// Treats diagnostic logging as a successful task-4.3 placeholder.
SinkOutcome RuntimeOutputWorkerSink::consumeInputDiagnostics(
    const InputDiagnosticsSnapshot& diagnostics) noexcept {
  (void)diagnostics;
  return {};
}

// Treats cancellation logging as a successful task-4.3 placeholder.
SinkOutcome RuntimeOutputWorkerSink::consumeCancellation(
    CancellationReason reason) noexcept {
  (void)reason;
  return {};
}

// Delegates checked PCD/file final flushes and no-ops shutdown logging.
SinkOutcome RuntimeOutputWorkerSink::consumeLifecycleSink(
    LifecycleSink sink) noexcept {
  switch (sink) {
    case LifecycleSink::kPcdFinalFlush:
      return sinkOutcome(output_->flushPcdSegment());
    case LifecycleSink::kRuntimeFilesFinalFlush:
      return sinkOutcome(output_->flushRuntimeFiles());
    case LifecycleSink::kShutdownLog:
      return {};
  }
  return {SinkStatus::kFailure, false};
}

// Copies the underlying runtime counters after worker join.
RuntimeOutputSnapshot RuntimeOutputWorkerSink::runtimeSnapshot() const noexcept {
  return output_->snapshot();
}

// Maps one closed runtime status to conservative sink evidence.
SinkOutcome RuntimeOutputWorkerSink::sinkOutcome(
    RuntimeOutputStatus status) noexcept {
  if (status == RuntimeOutputStatus::kSuccess) {
    return {};
  }
  const bool incomplete =
      status == RuntimeOutputStatus::kFileWriteFailed ||
      status == RuntimeOutputStatus::kFileFlushFailed ||
      status == RuntimeOutputStatus::kPcdWriteFailed;
  return {SinkStatus::kFailure, incomplete};
}

// Returns one finite identity-state result backed by caller-owned points.
core::FrameResult makeRuntimeResult(
    std::uint64_t session_id,
    double begin_time,
    const std::vector<core::PointCloudView::Point>& points) {
  core::FrameResult result;
  result.session_id = session_id;
  result.lidar_begin_time_seconds = begin_time;
  result.lidar_end_time_seconds = begin_time + 0.01;
  result.session_relative_lidar_begin_time_seconds = begin_time - 10.0;
  result.pre_update_state.rotation = {
      1.0, 0.0, 0.0,
      0.0, 1.0, 0.0,
      0.0, 0.0, 1.0};
  result.post_update_state.rotation =
      result.pre_update_state.rotation;
  result.pre_update_state.orientation_quaternion = {0.0, 0.0, 0.0, 1.0};
  result.post_update_state.orientation_quaternion = {0.0, 0.0, 0.0, 1.0};
  result.pre_update_state.extrinsic_orientation_quaternion =
      {0.0, 0.0, 0.0, 1.0};
  result.post_update_state.extrinsic_orientation_quaternion =
      {0.0, 0.0, 0.0, 1.0};
  result.post_update_state.position = {
      begin_time, begin_time + 1.0, begin_time + 2.0};
  result.statistics.undistorted_point_count = points.size();
  result.undistorted_world.data = points.empty() ? nullptr : points.data();
  result.undistorted_world.size = points.size();
  result.undistorted_world.metadata.width =
      static_cast<std::uint32_t>(points.size());
  result.undistorted_world.metadata.height = points.empty() ? 0U : 1U;
  result.undistorted_world.metadata.is_dense = true;
  return result;
}

// Converts the supplied result into mandatory odometry/TF test values.
FrameMessages makeRuntimeMessages(const core::FrameResult& result) {
  FrameMessageConversion converted =
      convertFrameResultMessages(result, {});
  if (!converted.value) {
    throw std::runtime_error("runtime test message conversion failed");
  }
  return std::move(*converted.value);
}

// Creates one runtime output using the deterministic memory file boundary.
std::unique_ptr<RuntimeOutput> makeRuntimeOutput(
    const std::filesystem::path& root,
    const std::shared_ptr<MemoryFileFactory>& files,
    bool path_enabled,
    bool position_log_enabled,
    bool pcd_enabled,
    int pcd_interval) {
  RuntimeOutputOptions options;
  options.output_directory = root.string();
  options.path_enabled = path_enabled;
  options.position_log_enabled = position_log_enabled;
  options.pcd_enabled = pcd_enabled;
  options.pcd_interval = pcd_interval;
  options.path_header_stamp.sec = 7;
  RuntimeOutputStatus status = RuntimeOutputStatus::kInvalidConfiguration;
  std::unique_ptr<RuntimeOutput> output =
      RuntimeOutput::create(options, files, status);
  if (!output || status != RuntimeOutputStatus::kSuccess) {
    throw std::runtime_error("runtime output test creation failed");
  }
  return output;
}

}  // namespace test
}  // namespace ros2
}  // namespace fast_lio
