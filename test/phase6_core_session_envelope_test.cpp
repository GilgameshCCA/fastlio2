#include "fast_lio_core_lifecycle_test_support.hpp"
#include "fast_lio_core_session_test_support.hpp"
#include "fast_lio_core_test_access.hpp"
#include "phase6_core_session_memory_metrics.hpp"

#include "fast_lio/core/fast_lio_core.hpp"

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <optional>
#include <thread>
#include <vector>

namespace {

using namespace fast_lio::core;
using namespace fast_lio::core::test;
using namespace fast_lio::core::testing;

constexpr std::size_t kReplacementCount = 100U;
constexpr std::size_t kWarmupReplacementCount = 10U;
constexpr std::size_t kProcessRollingWindowSize = 150U;
constexpr std::size_t kProcessRollingWindowStep = 25U;
constexpr std::size_t kProcessTrendWindowSize = 150U;
constexpr std::uint64_t kDefaultRssP99LimitKib = 131072U;
constexpr std::uint64_t kDefaultPssP99LimitKib = 122880U;
constexpr std::uint64_t kDefaultRssAbsoluteLimitKib = 147456U;
constexpr std::uint64_t kDefaultPssAbsoluteLimitKib = 139264U;
constexpr double kSlopeUpperLimitKibPerMinute = 64.0;
constexpr double kFirstLastP99DeltaLimitKib = 4096.0;
constexpr auto kWarmupReplacementPeriod = std::chrono::seconds(6);
constexpr auto kEvaluationWindowDuration = std::chrono::seconds(30);
constexpr auto kWaitLimit = std::chrono::seconds(5);
constexpr std::array<std::size_t, 20U> kReplacementsPerWindow{
    5U, 4U, 5U, 4U, 5U, 4U, 5U, 4U, 5U, 4U,
    5U, 4U, 5U, 4U, 5U, 4U, 5U, 4U, 5U, 4U};

/**
 * One complete before/committed-peak/released replacement record.
 */
struct ReplacementObservation {
  std::size_t requested_old_map_nodes = 0;
  CoreState before_state;
  CoreState committed_state;
  CoreState released_state;
  ProcessMemoryObservation before;
  ProcessMemoryObservation committed_peak;
  ProcessMemoryObservation released;
};

/** RSS and optional PSS summaries for one consistently sampled stage. */
struct StageMemoryEnvelope {
  MetricEnvelope rss;
  std::optional<MetricEnvelope> pss;
};

// Reduces one stage to the medians of its actual fixed 30-second windows.
std::vector<ProcessMemoryObservation> stageWindowMedians(
    const std::vector<ProcessMemoryObservation>& samples,
    const std::chrono::steady_clock::time_point evaluation_origin,
    const bool incrementing_id) {
  require(samples.size() == kReplacementCount,
          "session stage sample count differs");
  std::vector<ProcessMemoryObservation> windows;
  windows.reserve(kReplacementsPerWindow.size());
  std::size_t begin = kWarmupReplacementCount;
  for (std::size_t window = 0U;
       window < kReplacementsPerWindow.size();
       ++window) {
    const std::size_t count = kReplacementsPerWindow[window];
    std::vector<double> active_heap;
    std::vector<double> rss;
    std::vector<double> rss_anon;
    std::vector<double> pss;
    std::vector<double> anonymous;
    active_heap.reserve(count);
    rss.reserve(count);
    rss_anon.reserve(count);
    pss.reserve(count);
    anonymous.reserve(count);
    bool pss_complete = true;
    bool anonymous_complete = true;
    for (std::size_t index = begin; index < begin + count; ++index) {
      if ((index % 2U == 1U) != incrementing_id) {
        continue;
      }
      const ProcessMemoryObservation& sample = samples[index];
      active_heap.push_back(static_cast<double>(sample.active_heap_kib));
      rss.push_back(static_cast<double>(sample.rss_kib));
      rss_anon.push_back(static_cast<double>(sample.rss_anon_kib));
      if (sample.pss_kib.has_value()) {
        pss.push_back(static_cast<double>(*sample.pss_kib));
      } else {
        pss_complete = false;
      }
      if (sample.anonymous_kib.has_value()) {
        anonymous.push_back(static_cast<double>(*sample.anonymous_kib));
      } else {
        anonymous_complete = false;
      }
    }
    require(!rss.empty(),
            "session policy has no sample in one evaluation window");
    windows.push_back({
        evaluation_origin +
            kEvaluationWindowDuration * window +
            kEvaluationWindowDuration / 2,
        static_cast<std::uint64_t>(medianMetric(std::move(active_heap))),
        static_cast<std::uint64_t>(medianMetric(std::move(rss))),
        static_cast<std::uint64_t>(medianMetric(std::move(rss_anon))),
        pss_complete
            ? std::optional<std::uint64_t>{static_cast<std::uint64_t>(
                  medianMetric(std::move(pss)))}
            : std::nullopt,
        anonymous_complete
            ? std::optional<std::uint64_t>{static_cast<std::uint64_t>(
                  medianMetric(std::move(anonymous)))}
            : std::nullopt});
    begin += count;
  }
  require(begin == samples.size(),
          "session stage windows did not consume the evaluation prefix");
  return windows;
}

// Waits for one newly committed replacement and final old-owner release.
CoreWorkerTestSnapshot waitForReplacementRelease(
    const std::uint64_t committed,
    const std::uint64_t destroyed) {
  const auto deadline = std::chrono::steady_clock::now() + kWaitLimit;
  while (true) {
    const CoreWorkerTestSnapshot snapshot = coreWorkerTestSnapshot();
    if (snapshot.session_replacements_committed >= committed &&
        snapshot.session_owners_destroyed >= destroyed &&
        snapshot.live_session_owners == 1U) {
      return snapshot;
    }
    require(std::chrono::steady_clock::now() < deadline,
            "session envelope replacement release timed out");
    std::this_thread::yield();
  }
}

// Waits for the worker to return to a new idle cycle.
void waitForLaterWorkerIdle(const std::uint64_t prior_idle_count) {
  const auto deadline = std::chrono::steady_clock::now() + kWaitLimit;
  while (workerIdleWaitCount() <= prior_idle_count) {
    require(std::chrono::steady_clock::now() < deadline,
            "session envelope worker idle wait timed out");
    std::this_thread::yield();
  }
}

// Verifies the public map-memory equations for one committed session.
void requireMapMemoryBounded(const MapMemoryStatistics& memory) {
  require(
      memory.live_nodes ==
              memory.published_nodes +
                  memory.rebuild_candidate_nodes +
                  memory.detached_old_pending_delete_nodes &&
          memory.live_nodes <= memory.live_nodes_high_water &&
          memory.live_nodes_high_water <= memory.live_nodes_limit &&
          memory.rebuild_log_operations <=
              memory.rebuild_log_operations_high_water &&
          memory.rebuild_log_operations_high_water <=
              memory.rebuild_log_operations_limit,
      "session envelope map-memory equation or bound differs");
}

// Summarizes one replacement stage without mixing its different duty states.
StageMemoryEnvelope summarizeStageMemory(
    const std::vector<ProcessMemoryObservation>& samples,
    const std::size_t warmup_sample_count,
    const std::size_t rolling_window_size,
    const std::size_t rolling_window_step,
    const std::size_t trend_window_size) {
  std::vector<double> rss_values;
  std::vector<double> pss_values;
  rss_values.reserve(samples.size());
  pss_values.reserve(samples.size());
  bool pss_complete = true;
  for (const ProcessMemoryObservation& sample : samples) {
    rss_values.push_back(static_cast<double>(sample.rss_kib));
    if (sample.pss_kib.has_value()) {
      pss_values.push_back(static_cast<double>(*sample.pss_kib));
    } else {
      pss_complete = false;
    }
  }
  StageMemoryEnvelope result{
      summarizeMetric(
          samples,
          rss_values,
          warmup_sample_count,
          rolling_window_size,
          rolling_window_step,
          trend_window_size),
      std::nullopt};
  if (pss_complete) {
    result.pss = summarizeMetric(
        samples,
        pss_values,
        warmup_sample_count,
        rolling_window_size,
        rolling_window_step,
        trend_window_size);
  }
  return result;
}

// Keeps raw policy bounds while taking trend only from its fixed time windows.
StageMemoryEnvelope summarizePolicyStageMemory(
    const std::vector<ProcessMemoryObservation>& raw_samples,
    const std::vector<ProcessMemoryObservation>& window_medians) {
  StageMemoryEnvelope result = summarizeStageMemory(
      raw_samples, 5U, 10U, 5U, 5U);
  const StageMemoryEnvelope trend = summarizeStageMemory(
      window_medians, 0U, 1U, 1U, 1U);
  result.rss.slope_kib_per_minute = trend.rss.slope_kib_per_minute;
  result.rss.slope_upper_95_kib_per_minute =
      trend.rss.slope_upper_95_kib_per_minute;
  if (result.pss.has_value() && trend.pss.has_value()) {
    result.pss->slope_kib_per_minute =
        trend.pss->slope_kib_per_minute;
    result.pss->slope_upper_95_kib_per_minute =
        trend.pss->slope_upper_95_kib_per_minute;
  }
  return result;
}

// Applies all D6-4 trend and bound checks to one stable replacement stage.
void requireStageMemoryBounded(
    const StageMemoryEnvelope& stage,
    const char* message) {
  require(
      stage.rss.rolling_p99_maximum <= kDefaultRssP99LimitKib &&
          stage.rss.maximum <= kDefaultRssAbsoluteLimitKib &&
          stage.rss.slope_upper_95_kib_per_minute <=
              kSlopeUpperLimitKibPerMinute &&
          stage.rss.first_last_p99_delta_kib <=
              kFirstLastP99DeltaLimitKib,
      message);
  if (stage.pss.has_value()) {
    require(
        stage.pss->rolling_p99_maximum <= kDefaultPssP99LimitKib &&
            stage.pss->maximum <= kDefaultPssAbsoluteLimitKib &&
            stage.pss->slope_upper_95_kib_per_minute <=
                kSlopeUpperLimitKibPerMinute &&
            stage.pss->first_last_p99_delta_kib <=
                kFirstLastP99DeltaLimitKib,
        message);
  }
}

// Prints every stage value needed to diagnose one failed D6-4 predicate.
void printStageMemory(
    const char* name,
    const StageMemoryEnvelope& stage) {
  std::cout << name
            << "_rss_p99_kib=" << stage.rss.p99
            << " " << name << "_rss_maximum_kib=" << stage.rss.maximum
            << " " << name << "_rss_slope_upper_95_kib_per_min="
            << stage.rss.slope_upper_95_kib_per_minute
            << " " << name << "_rss_first_last_p99_delta_kib="
            << stage.rss.first_last_p99_delta_kib
            << " " << name << "_pss_p99_kib="
            << (stage.pss.has_value() ? stage.pss->p99 : -1.0)
            << " " << name << "_pss_slope_upper_95_kib_per_min="
            << (stage.pss.has_value()
                    ? stage.pss->slope_upper_95_kib_per_minute
                    : -1.0)
            << " " << name << "_pss_first_last_p99_delta_kib="
            << (stage.pss.has_value()
                    ? stage.pss->first_last_p99_delta_kib
                    : -1.0)
            << '\n';
}

// Runs one 100-replacement D6-4/D6-10 envelope with alternating ID policy.
void verifyRepeatedSessionEnvelope() {
  resetCoreTestHooks();
  const std::uint64_t pool_destructions_before =
      ResultPoolTestAccess::destructionCount();
  EventRecorder events;
  FastLioCoreConfig config = makeValidCoreConfig();
  config.mapping.maximum_published_map_nodes = kMinimumPublishedMapNodes;
  FastLioCore core(config);
  startSessionCore(core, events);
  // Precondition libc's project-owned node allocation path before timed warmup.
  for (std::size_t cycle = 0; cycle < 4U; ++cycle) {
    FastLioCoreTestAccess::rebuildCurrentMap(
        core, kMinimumPublishedMapNodes);
    FastLioCoreTestAccess::rebuildCurrentMap(core, 0U);
  }
  FrameResultLease late_lease =
      FastLioCoreTestAccess::acquireResultLease(core);
  require(static_cast<bool>(late_lease),
          "session envelope could not retain a late result lease");

  std::vector<ReplacementObservation> observations;
  observations.reserve(kReplacementCount);
  std::vector<ProcessMemoryObservation> stable_process_samples;
  stable_process_samples.reserve(4096U);
  ProcessSampler process_sampler(stable_process_samples);
  const auto sampling_origin = std::chrono::steady_clock::now();
  process_sampler.start(sampling_origin);
  std::size_t stable_warmup_sample_count = 0U;
  std::chrono::steady_clock::time_point evaluation_origin;
  std::size_t evaluation_window = 0U;
  std::size_t replacements_in_window = 0U;
  const std::array<std::size_t, 4> map_watermarks{
      0U, 1000U, 40000U, kMinimumPublishedMapNodes};
  std::uint64_t expected_session_id = 1U;
  std::size_t expected_event_count = 1U;

  for (std::size_t iteration = 0;
       iteration < kReplacementCount;
       ++iteration) {
    if (iteration == kWarmupReplacementCount) {
      stable_warmup_sample_count = process_sampler.sampleCount();
      evaluation_origin = std::chrono::steady_clock::now();
    }
    const bool increment_id = iteration % 2U == 1U;
    if (increment_id) {
      const std::uint64_t prior_idle = workerIdleWaitCount();
      anchorSession(core);
      waitForLaterWorkerIdle(prior_idle);
    }

    const std::size_t watermark = iteration < map_watermarks.size()
        ? map_watermarks[iteration]
        : kMinimumPublishedMapNodes;
    if (watermark > 0U &&
        core.state().map_memory.published_nodes != watermark) {
      FastLioCoreTestAccess::rebuildCurrentMap(core, watermark);
    }
    ReplacementObservation observation;
    observation.requested_old_map_nodes = watermark;
    observation.before_state = core.state();
    observation.before = observeProcessMemory();
    require(
        observation.before_state.map_memory.published_nodes == watermark,
        "session envelope old-map watermark differs");
    requireMapMemoryBounded(observation.before_state.map_memory);

    const std::uint64_t prior_idle = workerIdleWaitCount();
    blockNextLifecyclePoint(
        LifecycleBlockPoint::
            kSessionReplacementCommittedBeforeOldRelease);
    require(
        core.notifyInputDiscontinuity(
                InputDiscontinuityReason::kExternalInputLoss).status ==
            InputStatus::kAccepted,
        "session envelope replacement trigger was rejected");
    waitForCoreTestBlock();
    if (increment_id) {
      ++expected_session_id;
      expected_event_count += 2U;
    }
    observation.committed_state = core.state();
    observation.committed_peak = observeProcessMemory();
    const CoreWorkerTestSnapshot committed = coreWorkerTestSnapshot();
    require(
        committed.live_session_owners == 2U &&
            observation.committed_state.session_id == expected_session_id &&
            observation.committed_state.map_memory.published_nodes == 0U,
        "session envelope candidate peak or atomic commit differs");
    releaseCoreTestBlock();

    const CoreWorkerTestSnapshot released = waitForReplacementRelease(
        iteration + 1U, iteration + 1U);
    if (increment_id) {
      events.waitForCount(expected_event_count);
    }
    waitForLaterWorkerIdle(prior_idle);
    observation.released_state = core.state();
    observation.released = observeProcessMemory();
    require(
        observation.released_state.session_id == expected_session_id &&
            observation.released_state.map_memory.published_nodes == 0U &&
            released.maximum_session_owners <= 2U &&
            released.maximum_old_session_release_microseconds <= 500000U,
        "session envelope release state or owner bound differs");
    requireMapMemoryBounded(observation.released_state.map_memory);
    observations.push_back(std::move(observation));
    if (iteration >= kWarmupReplacementCount) {
      ++replacements_in_window;
      if (replacements_in_window ==
          kReplacementsPerWindow[evaluation_window]) {
        // Keep every fixed-duration window at the same full-map duty state;
        // the alternating 4/5 replacement count must not bias its median.
        FastLioCoreTestAccess::rebuildCurrentMap(
            core, kMinimumPublishedMapNodes);
        std::this_thread::sleep_until(
            evaluation_origin +
            kEvaluationWindowDuration * (evaluation_window + 1U));
        ++evaluation_window;
        replacements_in_window = 0U;
      }
    } else {
      std::this_thread::sleep_until(
          sampling_origin + kWarmupReplacementPeriod * (iteration + 1U));
    }
  }
  process_sampler.stop();
  require(
      evaluation_window == kReplacementsPerWindow.size(),
      "session envelope did not complete 20 evaluation windows");

  const CoreState before_stop = core.state();
  const CoreWorkerTestSnapshot before_stop_workers = coreWorkerTestSnapshot();
  const auto pool_before_stop =
      FastLioCoreTestAccess::resultPoolSnapshot(core);
  require(
      before_stop.session_id == 51U &&
          before_stop.inputs.input_discontinuities == kReplacementCount &&
          before_stop.inputs.accepted_lidar_frames == 50U &&
          before_stop.inputs.accepted_imu_samples == 50U &&
          before_stop.outputs.delivered_frame_results == 0U &&
          before_stop.outputs.pool_exhausted_frame_results == 0U &&
          before_stop.outputs.attempted_control_events == 101U &&
          !before_stop.terminal_fault.has_value() &&
          events.count() == 101U &&
          before_stop_workers.session_replacements_committed ==
              kReplacementCount &&
          before_stop_workers.same_id_session_rebuilds == 50U &&
          pool_before_stop.has_value() &&
          pool_before_stop->available_slot_count + 1U ==
              pool_before_stop->slot_count,
      "session envelope event/input/result/fault/lease counts differ");

  std::vector<ProcessMemoryObservation> before_samples;
  std::vector<ProcessMemoryObservation> committed_samples;
  std::vector<ProcessMemoryObservation> released_samples;
  std::array<std::vector<ProcessMemoryObservation>, 2> before_policy_samples;
  std::array<std::vector<ProcessMemoryObservation>, 2>
      committed_policy_samples;
  std::array<std::vector<ProcessMemoryObservation>, 2>
      released_policy_samples;
  std::vector<double> active_heap_values;
  before_samples.reserve(observations.size());
  committed_samples.reserve(observations.size());
  released_samples.reserve(observations.size());
  for (std::size_t policy = 0U;
       policy < before_policy_samples.size();
       ++policy) {
    before_policy_samples[policy].reserve(observations.size() / 2U);
    committed_policy_samples[policy].reserve(observations.size() / 2U);
    released_policy_samples[policy].reserve(observations.size() / 2U);
  }
  for (std::size_t index = 0U; index < observations.size(); ++index) {
    const ReplacementObservation& observation = observations[index];
    const std::size_t policy = index % 2U;
    before_samples.push_back(observation.before);
    committed_samples.push_back(observation.committed_peak);
    released_samples.push_back(observation.released);
    before_policy_samples[policy].push_back(observation.before);
    committed_policy_samples[policy].push_back(observation.committed_peak);
    released_policy_samples[policy].push_back(observation.released);
  }
  const std::array<std::vector<ProcessMemoryObservation>, 2> before_windows{
      stageWindowMedians(before_samples, evaluation_origin, false),
      stageWindowMedians(before_samples, evaluation_origin, true)};
  const std::array<std::vector<ProcessMemoryObservation>, 2> committed_windows{
      stageWindowMedians(committed_samples, evaluation_origin, false),
      stageWindowMedians(committed_samples, evaluation_origin, true)};
  const std::array<std::vector<ProcessMemoryObservation>, 2> released_windows{
      stageWindowMedians(released_samples, evaluation_origin, false),
      stageWindowMedians(released_samples, evaluation_origin, true)};

  require(
      stable_warmup_sample_count >= 300U &&
          stable_process_samples.size() - stable_warmup_sample_count >= 3000U &&
          stable_process_samples.size() <= 4096U &&
          !process_sampler.overflowed(),
      "session envelope stable sample storage is invalid");
  const StageMemoryEnvelope process = summarizeStageMemory(
      stable_process_samples,
      stable_warmup_sample_count,
      kProcessRollingWindowSize,
      kProcessRollingWindowStep,
      kProcessTrendWindowSize);
  std::array<StageMemoryEnvelope, 2> before;
  std::array<StageMemoryEnvelope, 2> committed;
  std::array<StageMemoryEnvelope, 2> released;
  std::array<MetricEnvelope, 2> active_heap;
  for (std::size_t policy = 0U; policy < before.size(); ++policy) {
    before[policy] = summarizePolicyStageMemory(
        before_policy_samples[policy], before_windows[policy]);
    committed[policy] = summarizePolicyStageMemory(
        committed_policy_samples[policy], committed_windows[policy]);
    released[policy] = summarizePolicyStageMemory(
        released_policy_samples[policy], released_windows[policy]);
    active_heap_values.clear();
    active_heap_values.reserve(released_policy_samples[policy].size());
    for (const ProcessMemoryObservation& observation :
         released_policy_samples[policy]) {
      active_heap_values.push_back(
          static_cast<double>(observation.active_heap_kib));
    }
    active_heap[policy] = summarizeMetric(
        released_policy_samples[policy],
        active_heap_values,
        5U,
        10U,
        5U,
        5U);
  }
  std::cout << "replacement_process_rss_rolling_p99_kib="
            << process.rss.rolling_p99_maximum
            << " process_rss_maximum_kib=" << process.rss.maximum << '\n';
  const std::array<const char*, 2> before_names{
      "same_id_before", "incrementing_id_before"};
  const std::array<const char*, 2> committed_names{
      "same_id_committed", "incrementing_id_committed"};
  const std::array<const char*, 2> released_names{
      "same_id_released", "incrementing_id_released"};
  for (std::size_t policy = 0U; policy < before.size(); ++policy) {
    printStageMemory(before_names[policy], before[policy]);
    printStageMemory(committed_names[policy], committed[policy]);
    printStageMemory(released_names[policy], released[policy]);
  }
  require(
      process.rss.rolling_p99_maximum <= kDefaultRssP99LimitKib &&
          process.rss.maximum <= kDefaultRssAbsoluteLimitKib &&
          active_heap[0].first_last_p99_delta_kib <=
              kFirstLastP99DeltaLimitKib &&
          active_heap[1].first_last_p99_delta_kib <=
              kFirstLastP99DeltaLimitKib,
      "session process bound or active-heap trend exceeded D6-4");
  if (process.pss.has_value()) {
    require(
        process.pss->rolling_p99_maximum <= kDefaultPssP99LimitKib &&
            process.pss->maximum <= kDefaultPssAbsoluteLimitKib,
        "session process PSS bound exceeded D6-4");
  }
  for (std::size_t policy = 0U; policy < before.size(); ++policy) {
    requireStageMemoryBounded(
        before[policy], "session before-stage trend exceeded D6-4");
    requireStageMemoryBounded(
        committed[policy],
        "session committed-stage trend exceeded D6-4");
    requireStageMemoryBounded(
        released[policy],
        "session released-stage trend exceeded D6-4");
  }

  core.stop();
  const ProcessMemoryObservation stopped = observeProcessMemory();
  const CoreState stopped_state = core.state();
  const CoreWorkerTestSnapshot stopped_workers = coreWorkerTestSnapshot();
  require(
      stopped_state.lifecycle == CoreLifecycle::kStopped &&
          stopped_state.map_memory.live_nodes_limit == 0U &&
          stopped_workers.live_session_owners == 0U &&
          stopped_workers.session_owners_constructed == 101U &&
          stopped_workers.session_owners_destroyed == 101U &&
          static_cast<bool>(late_lease),
      "session envelope stop or late-lease map independence differs");
  late_lease = {};
  require(
      ResultPoolTestAccess::destructionCount() ==
          pool_destructions_before + 1U,
      "session envelope late result-pool lease did not release exactly once");

  std::cout << "replacement_count=" << kReplacementCount
            << " process_samples=" << stable_process_samples.size()
            << " rss_p99_kib=" << process.rss.p99
            << " same_id_released_rss_slope_upper_95_kib_per_min="
            << released[0].rss.slope_upper_95_kib_per_minute
            << " incrementing_id_released_rss_slope_upper_95_kib_per_min="
            << released[1].rss.slope_upper_95_kib_per_minute
            << " pss_p99_kib="
            << (process.pss.has_value() ? process.pss->p99 : -1.0)
            << " same_id_active_heap_p99_kib=" << active_heap[0].p99
            << " incrementing_id_active_heap_p99_kib="
            << active_heap[1].p99
            << " stopped_rss_kib=" << stopped.rss_kib << '\n';
}

}  // namespace

// Exposes the focused repeated-session scenario to the existing test main.
void verifyPhase6RepeatedSessionEnvelope() {
  verifyRepeatedSessionEnvelope();
}
