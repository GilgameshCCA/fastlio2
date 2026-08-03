#include "fast_lio_core_lifecycle_test_support.hpp"
#include "fast_lio_core_session_test_support.hpp"
#include "fast_lio_core_test_access.hpp"
#include "phase6_core_session_memory_metrics.hpp"

#include "fast_lio/core/fast_lio_core.hpp"
#include "mapping_math.hpp"

#include <ikd-Tree/ikd_Tree.h>

#include <array>
#include <chrono>
#include <cstddef>
#include <exception>
#include <future>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>

void verifyPhase6RepeatedSessionEnvelope();

namespace {

using fast_lio::core::CoreLifecycle;
using fast_lio::core::FastLioCore;
using fast_lio::core::FastLioCoreConfig;
using fast_lio::core::InputDiscontinuityReason;
using fast_lio::core::InputStatus;
using fast_lio::core::StartStatus;
using fast_lio::core::kMaximumPublishedMapNodes;
using fast_lio::core::kMinimumPublishedMapNodes;
using fast_lio::core::mapping::Point;
using fast_lio::core::test::ProcessMemoryObservation;
using fast_lio::core::test::anchorSession;
using fast_lio::core::test::EventRecorder;
using fast_lio::core::test::makeValidCoreConfig;
using fast_lio::core::test::observeProcessMemory;
using fast_lio::core::test::registerRequiredCallbacks;
using fast_lio::core::test::startSessionCore;
using fast_lio::core::testing::CoreWorkerTestSnapshot;
using fast_lio::core::testing::FastLioCoreTestAccess;
using fast_lio::core::testing::LifecycleBlockPoint;
using fast_lio::core::testing::StartupFailurePoint;
using fast_lio::core::testing::blockNextLifecyclePoint;
using fast_lio::core::testing::coreWorkerTestSnapshot;
using fast_lio::core::testing::failNextStartupAt;
using fast_lio::core::testing::releaseCoreTestBlock;
using fast_lio::core::testing::resetCoreTestHooks;
using fast_lio::core::testing::waitForCoreTestBlock;
using fast_lio::core::testing::waitForWorkerIdle;

constexpr std::size_t kMaximumSessionTreeOwnerBytes = 24U * 1024U * 1024U;
constexpr std::size_t kSessionCycles = 100U;
constexpr std::size_t kManifestSessionCount = 100U;
constexpr std::size_t kEnvelopeRepetitions = 3U;
constexpr std::uint64_t kOldSessionReleaseHardLimitMicroseconds = 500000U;
constexpr auto kSessionWaitLimit = std::chrono::seconds(5);

// Stops the red test with one stable diagnostic when a contract is absent.
void require(const bool condition, const char* message) {
  if (!condition) {
    throw message;
  }
}

// Waits for an exact live-owner count and minimum destruction prefix.
CoreWorkerTestSnapshot waitForOwners(
    const std::uint64_t live,
    const std::uint64_t destroyed) {
  const auto deadline = std::chrono::steady_clock::now() + kSessionWaitLimit;
  while (true) {
    const CoreWorkerTestSnapshot snapshot = coreWorkerTestSnapshot();
    if (snapshot.live_session_owners == live &&
        snapshot.session_owners_destroyed >= destroyed) {
      return snapshot;
    }
    require(
        std::chrono::steady_clock::now() < deadline,
        "session owner release timed out");
    std::this_thread::yield();
  }
}

// Requires at most two owners and the D6 old-owner release hard limit.
void requireReplacementEnvelope(
    const CoreWorkerTestSnapshot& snapshot,
    const char* message) {
  require(
      snapshot.maximum_session_owners <= 2U &&
          snapshot.maximum_old_session_release_microseconds <=
              kOldSessionReleaseHardLimitMicroseconds,
      message);
}

// Returns whether integrated construction rejects one map-node limit.
bool rejectsMapNodeLimit(const std::size_t limit) {
  FastLioCoreConfig config = makeValidCoreConfig();
  config.mapping.maximum_published_map_nodes = limit;
  try {
    FastLioCore core(config);
  } catch (const std::invalid_argument&) {
    return true;
  }
  return false;
}

// Verifies both ends of the frozen public map-node acceptance range.
void verifyMapNodeLimitValidation() {
  require(
      rejectsMapNodeLimit(kMinimumPublishedMapNodes - 1U) &&
          rejectsMapNodeLimit(kMaximumPublishedMapNodes + 1U),
      "integrated core accepted an out-of-range map-node limit");
}

// Runs repeated complete session-owner lifecycles without retaining callbacks.
void verifySessionLifecycleLoop() {
  resetCoreTestHooks();
  const ProcessMemoryObservation before = observeProcessMemory();
  for (std::size_t cycle = 0; cycle < kSessionCycles; ++cycle) {
    FastLioCore core(makeValidCoreConfig());
    registerRequiredCallbacks(core, [](const auto&) {});
    require(core.start().status == StartStatus::kSuccess,
            "session loop start failed");
    core.stop();
    require(core.state().lifecycle == CoreLifecycle::kStopped,
            "session loop stop did not release the active lifecycle");
  }
  const CoreWorkerTestSnapshot snapshot = coreWorkerTestSnapshot();
  const ProcessMemoryObservation after = observeProcessMemory();
  std::cout << "empty_session_loop_rss_delta_kib="
            << static_cast<std::int64_t>(after.rss_kib) -
                   static_cast<std::int64_t>(before.rss_kib)
            << " rss_anon_delta_kib="
            << static_cast<std::int64_t>(after.rss_anon_kib) -
                   static_cast<std::int64_t>(before.rss_anon_kib)
            << " active_heap_delta_kib="
            << static_cast<std::int64_t>(after.active_heap_kib) -
                   static_cast<std::int64_t>(before.active_heap_kib)
            << " pss_delta_kib="
            << (before.pss_kib.has_value() && after.pss_kib.has_value()
                    ? static_cast<std::int64_t>(*after.pss_kib) -
                          static_cast<std::int64_t>(*before.pss_kib)
                    : -1)
            << '\n';
  require(
      snapshot.session_owners_constructed == kSessionCycles &&
          snapshot.session_owners_destroyed == kSessionCycles &&
          snapshot.live_session_owners == 0U &&
          snapshot.maximum_session_owners == 1U,
      "complete lifecycle loop leaked or overlapped session owners");
}

// Runs one exact 100-session same-ID or monotonically incrementing sequence.
void verifyManifestSessionSequence(const bool increment_ids) {
  resetCoreTestHooks();
  EventRecorder events;
  FastLioCore core(makeValidCoreConfig());
  startSessionCore(core, events);
  for (std::size_t session = 1U;
       session < kManifestSessionCount;
       ++session) {
    if (increment_ids) {
      anchorSession(core);
    }
    require(
        core.notifyInputDiscontinuity(
                InputDiscontinuityReason::kExternalInputLoss).status ==
            InputStatus::kAccepted,
        "manifest session replacement trigger was rejected");
    const CoreWorkerTestSnapshot replaced = waitForOwners(1U, session);
    requireReplacementEnvelope(
        replaced,
        "manifest session replacement exceeded the owner envelope");
  }
  const CoreWorkerTestSnapshot completed = coreWorkerTestSnapshot();
  require(
      core.state().session_id ==
              (increment_ids ? kManifestSessionCount : 1U) &&
          completed.session_owners_constructed == kManifestSessionCount &&
          completed.session_owners_destroyed == kManifestSessionCount - 1U &&
          completed.live_session_owners == 1U &&
          completed.maximum_session_owners <= 2U,
      "manifest session identity or owner counts differ");
  core.stop();
  require(
      waitForOwners(0U, kManifestSessionCount).live_session_owners == 0U,
      "manifest session stop retained an owner");
}

// Verifies one empty pre-anchor rebuild preserves ID/events with two owners.
void verifySameIdEmptyReplacement() {
  resetCoreTestHooks();
  EventRecorder events;
  FastLioCore core(makeValidCoreConfig());
  startSessionCore(core, events);
  require(
      core.notifyInputDiscontinuity(
              InputDiscontinuityReason::kExternalInputLoss).status ==
          InputStatus::kAccepted,
      "same-ID replacement trigger was rejected");
  const auto deadline = std::chrono::steady_clock::now() + kSessionWaitLimit;
  while (coreWorkerTestSnapshot().same_id_session_rebuilds == 0U) {
    require(std::chrono::steady_clock::now() < deadline,
            "same-ID replacement timed out");
    std::this_thread::yield();
  }
  const CoreWorkerTestSnapshot replaced = waitForOwners(1U, 1U);
  require(
      core.state().session_id == 1U && events.count() == 1U,
      "same-ID replacement changed public ID or events");
  requireReplacementEnvelope(
      replaced,
      "same-ID replacement exceeded the owner envelope");
  core.stop();
  require(waitForOwners(0U, 2U).live_session_owners == 0U,
          "same-ID stop retained a session owner");
}

// Verifies a minimum-limit full old map releases only after cold commit.
void verifyFullMapColdSwitch() {
  resetCoreTestHooks();
  EventRecorder events;
  FastLioCoreConfig config = makeValidCoreConfig();
  config.mapping.maximum_published_map_nodes =
      kMinimumPublishedMapNodes;
  FastLioCore core(config);
  startSessionCore(core, events);
  waitForWorkerIdle();
  FastLioCoreTestAccess::rebuildCurrentMap(
      core,
      kMinimumPublishedMapNodes);
  anchorSession(core);
  require(
      core.notifyInputDiscontinuity(
              InputDiscontinuityReason::kExternalInputLoss).status ==
          InputStatus::kAccepted,
      "full-map cold-switch trigger was rejected");
  events.waitForCount(3U);
  const CoreWorkerTestSnapshot replaced = waitForOwners(1U, 1U);
  require(
      core.state().session_id == 2U &&
          replaced.session_replacements_committed == 1U &&
          replaced.session_owners_constructed == 2U,
      "full-map candidate did not commit atomically");
  requireReplacementEnvelope(
      replaced,
      "full-map old owner exceeded the release envelope");
  std::cout << "full_map_release_us="
            << replaced.maximum_old_session_release_microseconds << '\n';
  core.stop();
  require(waitForOwners(0U, 2U).live_session_owners == 0U,
          "full-map stop retained a session owner");
}

// Samples released RSS across the exact full-map cold-replacement workload.
void verifyFullMapRetentionLoop() {
  resetCoreTestHooks();
  EventRecorder events;
  FastLioCoreConfig config = makeValidCoreConfig();
  config.mapping.maximum_published_map_nodes = kMinimumPublishedMapNodes;
  FastLioCore core(config);
  startSessionCore(core, events);
  std::array<std::uint64_t, 10U> released_rss{};
  for (std::size_t replacement = 0U;
       replacement < kManifestSessionCount;
       ++replacement) {
    FastLioCoreTestAccess::rebuildCurrentMap(
        core, kMinimumPublishedMapNodes);
    require(
        core.notifyInputDiscontinuity(
                InputDiscontinuityReason::kExternalInputLoss).status ==
            InputStatus::kAccepted,
        "full-map retention replacement trigger was rejected");
    waitForOwners(1U, replacement + 1U);
    if ((replacement + 1U) % 10U == 0U) {
      released_rss[(replacement + 1U) / 10U - 1U] =
          observeProcessMemory().rss_kib;
    }
  }
  std::cout << "full_map_retention_released_rss_kib=";
  for (const std::uint64_t rss : released_rss) {
    std::cout << rss << ',';
  }
  std::cout << '\n';
  core.stop();
  require(waitForOwners(0U, kManifestSessionCount + 1U)
              .live_session_owners == 0U,
          "full-map retention stop retained a session owner");
}

// Verifies candidate construction failure preserves the committed session.
void verifyCandidateConstructionFailure() {
  resetCoreTestHooks();
  EventRecorder events;
  FastLioCore core(makeValidCoreConfig());
  startSessionCore(core, events);
  anchorSession(core);
  failNextStartupAt(
      StartupFailurePoint::kReplacementSessionConstruction);
  require(
      core.notifyInputDiscontinuity(
              InputDiscontinuityReason::kExternalInputLoss).status ==
          InputStatus::kAccepted,
      "failing candidate trigger was rejected");
  const auto deadline = std::chrono::steady_clock::now() + kSessionWaitLimit;
  while (core.state().lifecycle != CoreLifecycle::kTerminal) {
    require(std::chrono::steady_clock::now() < deadline,
            "candidate construction failure did not terminate");
    std::this_thread::yield();
  }
  const CoreWorkerTestSnapshot failed = coreWorkerTestSnapshot();
  require(
      core.state().session_id == 1U &&
          failed.live_session_owners == 1U &&
          failed.maximum_session_owners == 1U &&
          failed.session_replacements_committed == 0U,
      "failed candidate changed or overlapped the committed session");
  core.stop();
  require(waitForOwners(0U, 1U).live_session_owners == 0U,
          "failed-candidate stop retained a session owner");
}

// Verifies stop wins after candidate construction without leaking either owner.
void verifyStopCrossingReplacement() {
  resetCoreTestHooks();
  EventRecorder events;
  FastLioCore core(makeValidCoreConfig());
  startSessionCore(core, events);
  anchorSession(core);
  blockNextLifecyclePoint(
      LifecycleBlockPoint::kSessionReplacementConstruction);
  require(
      core.notifyInputDiscontinuity(
              InputDiscontinuityReason::kExternalInputLoss).status ==
          InputStatus::kAccepted,
      "stop-crossing replacement trigger was rejected");
  waitForCoreTestBlock();
  std::future<void> stopped = std::async(
      std::launch::async,
      [&core] { core.stop(); });
  releaseCoreTestBlock();
  require(
      stopped.wait_for(kSessionWaitLimit) == std::future_status::ready,
      "stop-crossing replacement did not finish");
  stopped.get();
  const CoreWorkerTestSnapshot snapshot = waitForOwners(0U, 2U);
  require(
      core.state().lifecycle == CoreLifecycle::kStopped &&
          snapshot.maximum_session_owners == 2U,
      "stop-crossing replacement leaked or committed an owner");
  requireReplacementEnvelope(
      snapshot,
      "stop-crossing replacement exceeded the owner envelope");
}

// Returns the requested gtest-compatible filter value, or an empty string.
std::string parseFilter(const int argc, char** argv) {
  constexpr char prefix[] = "--gtest_filter=";
  for (int index = 1; index < argc; ++index) {
    const std::string argument(argv[index]);
    if (argument.rfind(prefix, 0U) == 0U) {
      return argument.substr(sizeof(prefix) - 1U);
    }
  }
  return {};
}

// Runs all applicable CTest scenarios or one exact diagnostic scenario.
void runSelected(const std::string& filter) {
  if (filter == "CoreSessionMemoryTest.RepeatedReplacementEnvelope") {
    verifyPhase6RepeatedSessionEnvelope();
  }
  if (filter.empty() ||
      filter == "CoreSessionMemoryTest.ManifestSessionSequences") {
    verifyMapNodeLimitValidation();
    for (std::size_t repetition = 0U;
         repetition < kEnvelopeRepetitions;
         ++repetition) {
      verifyManifestSessionSequence(false);
      verifyManifestSessionSequence(true);
    }
  }
  if (filter.empty()) {
    verifySameIdEmptyReplacement();
    verifyFullMapColdSwitch();
    verifyCandidateConstructionFailure();
  }
  if (filter == "CoreSessionMemoryTest.FullMapRetentionLoop") {
    verifyFullMapRetentionLoop();
  }
  if (filter.empty() ||
      filter == "CoreSessionMemoryTest.ReplacementDuringStop") {
    verifyStopCrossingReplacement();
  }
  if (filter.empty() ||
      filter == "CoreSessionMemoryTest.CompleteLifecycleLoop") {
    verifySessionLifecycleLoop();
  }
  require(
      filter.empty() ||
          filter == "CoreSessionMemoryTest.ManifestSessionSequences" ||
          filter == "CoreSessionMemoryTest.FullMapRetentionLoop" ||
          filter == "CoreSessionMemoryTest.ReplacementDuringStop" ||
          filter == "CoreSessionMemoryTest.RepeatedReplacementEnvelope" ||
          filter == "CoreSessionMemoryTest.CompleteLifecycleLoop",
      "unknown --gtest_filter value");
}

}  // namespace

// Runs the selected phase-six session ownership and storage checks.
int main(int argc, char** argv) {
  try {
    const std::size_t tree_owner_bytes =
        sizeof(KD_TREE<Point>) + KD_TREE<Point>::kRebuildLogStorageBytes;
    std::cout << "tree_owner_bytes=" << tree_owner_bytes
              << " owner_limit_bytes=" << kMaximumSessionTreeOwnerBytes
              << " cycles=" << kSessionCycles << '\n';
    require(tree_owner_bytes <= kMaximumSessionTreeOwnerBytes,
            "per-session fixed ikd owner exceeds the bounded-log budget");
    runSelected(parseFilter(argc, argv));
  } catch (const char* message) {
    std::cerr << "phase6_core_session_memory_test: " << message << '\n';
    return 1;
  } catch (const std::exception& error) {
    std::cerr << "phase6_core_session_memory_test: " << error.what() << '\n';
    return 1;
  }
  return 0;
}
