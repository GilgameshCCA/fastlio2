#ifndef FAST_LIO_CORE_FAST_LIO_CORE_TEST_ACCESS_HPP
#define FAST_LIO_CORE_FAST_LIO_CORE_TEST_ACCESS_HPP

#include <cstddef>
#include <cstdint>
#include <optional>

#include "fast_lio/core/fast_lio_core.hpp"
#include "result_pool_test_access.hpp"

namespace fast_lio {
namespace core {
namespace testing {

/**
 * Source-only read and lease access to a testable FastLioCore instance.
 *
 * The access class can observe the pool, acquire an ordinary public lease,
 * and prebuild a deterministic private map while the worker is idle. It
 * cannot mutate a result slot, lifecycle state, session ID, or free list.
 */
class FastLioCoreTestAccess {
 public:
  // Acquires one ordinary lease from the committed pool, or returns empty.
  static FrameResultLease acquireResultLease(FastLioCore& core);

  // Copies pool observations, or returns no value before/after pool ownership.
  static std::optional<ResultPoolTestSnapshot> resultPoolSnapshot(
      const FastLioCore& core);

  // Builds a deterministic full physical map while the test worker is idle.
  static void rebuildCurrentMap(
      FastLioCore& core,
      std::size_t point_count);
};

/**
 * Startup resource boundary failed by the next testable start() attempt.
 *
 * These controls exist only in fast_lio_core_testable. They are neither
 * installed nor linked into the production shared library.
 */
enum class StartupFailurePoint {
  kResultPoolConstruction,
  kSessionConstruction,
  kThreadCreation,
  kReplacementSessionConstruction,
};

/**
 * Worker fault boundary armed once by task-3.4 tests.
 */
enum class WorkerFailurePoint {
  kMappingPreflightInvalidInput,
  kLateMapCommit,
  kMapCapacity,
  kInternalInvariant,
};

/**
 * Deterministic blocking points in the currently implemented lifecycle path.
 */
enum class LifecycleBlockPoint {
  kResultPoolConstruction,
  kSessionConstruction,
  kBeforeInitialEventBatch,
  kRawLidarExtracted,
  kPreprocessing,
  kGroupReadyBeforeMapping,
  kMapping,
  kSessionReplacementConstruction,
  kSessionReplacementCommittedBeforeOldRelease,
  kAfterStartupCommitBeforeReturn,
};

/**
 * Worker-stage observations copied from the testable core.
 */
struct CoreWorkerTestSnapshot {
  std::uint64_t raw_lidar_extracted = 0;
  std::uint64_t raw_lidar_canceled = 0;
  std::uint64_t preprocessing_started = 0;
  std::uint64_t preprocessing_completed = 0;
  std::uint64_t preprocessing_commit_discarded = 0;
  std::uint64_t ready_groups = 0;
  std::uint64_t anchored_groups = 0;
  std::uint64_t groups_canceled_before_mapping = 0;
  std::uint64_t mapping_started = 0;
  std::uint64_t mapping_completed = 0;
  std::uint64_t session_replacements_started = 0;
  std::uint64_t session_replacements_committed = 0;
  std::uint64_t same_id_session_rebuilds = 0;
  std::uint64_t lidar_bootstraps_applied = 0;
  std::uint64_t imu_bootstraps_applied = 0;
  std::uint64_t self_sync_bootstraps_applied = 0;
  std::uint64_t session_owners_constructed = 0;
  std::uint64_t session_owners_destroyed = 0;
  std::uint64_t live_session_owners = 0;
  std::uint64_t maximum_session_owners = 0;
  std::uint64_t maximum_old_session_release_microseconds = 0;
};

// Clears every pending failure, block, and observation in the testable core.
void resetCoreTestHooks();

// Makes the next startup fail once at the selected resource boundary.
void failNextStartupAt(StartupFailurePoint point);

// Makes the next eligible worker stage fail once at the selected boundary.
void failNextWorkerAt(WorkerFailurePoint point);

// Arms one lifecycle boundary to stop until releaseCoreTestBlock() is called.
void blockNextLifecyclePoint(LifecycleBlockPoint point);

// Waits with a bounded timeout until the armed boundary has been reached.
void waitForCoreTestBlock();

// Releases the currently reached lifecycle boundary.
void releaseCoreTestBlock();

// Waits until the worker enters its condition-variable idle wait.
void waitForWorkerIdle();

// Returns how many times the worker entered its idle condition wait.
std::uint64_t workerIdleWaitCount();

// Returns copied worker-stage counters from the testable core.
CoreWorkerTestSnapshot coreWorkerTestSnapshot();

}  // namespace testing
}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_CORE_FAST_LIO_CORE_TEST_ACCESS_HPP
