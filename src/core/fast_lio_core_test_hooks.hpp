#ifndef FAST_LIO_CORE_FAST_LIO_CORE_TEST_HOOKS_HPP
#define FAST_LIO_CORE_FAST_LIO_CORE_TEST_HOOKS_HPP

#ifndef FAST_LIO_CORE_TESTING
#error "fast_lio_core_test_hooks.hpp is available only to test builds"
#endif

#include "fast_lio_core_test_access.hpp"

namespace fast_lio {
namespace core {
namespace testing {

/**
 * Internal worker observation selected by the production-shaped test target.
 *
 * This source-tree-only enum avoids exposing mutable hook storage to runtime
 * code. It is neither installed nor part of the FastLioCore API.
 */
enum class CoreWorkerObservation {
  kRawLidarExtracted,
  kRawLidarCanceled,
  kPreprocessingStarted,
  kPreprocessingCompleted,
  kPreprocessingCommitDiscarded,
  kReadyGroup,
  kAnchoredGroup,
  kGroupCanceledBeforeMapping,
  kMappingStarted,
  kMappingCompleted,
  kSessionReplacementStarted,
  kSessionReplacementCommitted,
  kSameIdSessionRebuild,
  kLidarBootstrapApplied,
  kImuBootstrapApplied,
  kSelfSyncBootstrapApplied,
};

// Consumes and returns whether one selected resource failure is armed.
bool consumeStartupFailure(StartupFailurePoint point);

// Consumes and returns whether one selected worker fault is armed.
bool consumeWorkerFailure(WorkerFailurePoint point);

// Blocks one selected lifecycle boundary until its test releases it.
void enterLifecycleBlock(LifecycleBlockPoint point);

// Records that the worker reached its condition-variable idle wait.
void recordWorkerIdleWait();

// Increments one selected worker observation atomically.
void recordWorkerObservation(CoreWorkerObservation observation);

// Records one partially or fully constructed test-session owner.
void recordSessionOwnerConstructed();

// Records destruction after every session-owned module has been released.
void recordSessionOwnerDestroyed();

// Starts timing the committed old-session reset performed by the worker.
void beginOldSessionReleaseMeasurement();

}  // namespace testing
}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_CORE_FAST_LIO_CORE_TEST_HOOKS_HPP
