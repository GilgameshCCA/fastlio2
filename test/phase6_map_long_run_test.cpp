#include "local_map.hpp"
#include "local_map_test_access.hpp"
#include "phase6_core_session_memory_metrics.hpp"

#include <ikd-Tree/ikd_Tree.h>

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {

using fast_lio::core::LocalMap;
using fast_lio::core::LocalMapInitializationStatus;
using fast_lio::core::LocalMapNeighbors;
using fast_lio::core::LocalMapStatistics;
using fast_lio::core::LocalMapTestAccess;
using fast_lio::core::kMaximumMappingSourcePoints;
using fast_lio::core::mapping::Point;
using fast_lio::core::mapping::PointVector;
using fast_lio::core::test::MetricEnvelope;
using fast_lio::core::test::ProcessMemoryObservation;
using fast_lio::core::test::ProcessSampler;
using fast_lio::core::test::observeProcessMemory;
using fast_lio::core::test::summarizeMetric;
using Tree = KD_TREE<Point>;

constexpr std::size_t kWarmupGroups = 1000U;
constexpr std::size_t kEvaluationGroups = 10000U;
constexpr std::size_t kRepetitions = 3U;
constexpr std::size_t kRebuildWarmupNodes = 120000U;
constexpr std::size_t kGroupsPerMemoryWindow = 500U;
constexpr std::size_t kSamplesPerMemoryWindow = 5U;
constexpr std::size_t kOpenSpaceRollingWindowSize = 150U;
constexpr std::size_t kOpenSpaceRollingWindowStep = 25U;
constexpr std::size_t kOpenSpaceTrendWindowSize = 150U;
constexpr std::size_t kOpenSpaceMinimumSamples = 3000U;
constexpr double kOpenSpaceStepMeters = 1.5;
constexpr std::uint64_t kRssP99LimitKib = 131072U;
constexpr std::uint64_t kPssP99LimitKib = 122880U;
constexpr std::uint64_t kRssAbsoluteLimitKib = 147456U;
constexpr std::uint64_t kPssAbsoluteLimitKib = 139264U;
constexpr double kSlopeUpperLimitKibPerMinute = 64.0;
constexpr double kFirstLastP99DeltaLimitKib = 4096.0;
constexpr auto kMemorySamplePeriod = std::chrono::milliseconds(200);
constexpr auto kOpenSpaceMemoryWindowDuration = std::chrono::seconds(30);
constexpr auto kRebuildWaitLimit = std::chrono::seconds(30);

enum class LocalScenario {
  kStationaryDense,
  kBoundedLoop,
  kOpenSpace,
  kMultiAxisMove,
};

/** Selects either the structural suite or one isolated memory repetition. */
struct RunMode {
  bool measure_memory = false;
  std::size_t first_repetition = 0U;
  std::size_t repetition_count = kRepetitions;
};

// Stops one long-run stage with a stable contract diagnostic.
void require(const bool condition, const char* message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

// Parses the fixed CTest modes without accepting arbitrary work counts.
RunMode parseRunMode(const int argc, char* argv[]) {
  require(argc == 2, "phase6 map long-run mode is required");
  const std::string argument(argv[1]);
  if (argument == "--structure-only") {
    return {};
  }
  constexpr std::array<const char*, kRepetitions> memory_modes{
      "--memory-repetition-1",
      "--memory-repetition-2",
      "--memory-repetition-3"};
  for (std::size_t index = 0U; index < memory_modes.size(); ++index) {
    if (argument == memory_modes[index]) {
      return {true, index, 1U};
    }
  }
  throw std::invalid_argument("unknown phase6 map long-run mode");
}

// Creates one initialized point value without retaining external storage.
Point makePoint(
    const float x,
    const float y,
    const float z,
    const float intensity = 0.0F) {
  Point point;
  point.x = x;
  point.y = y;
  point.z = z;
  point.intensity = intensity;
  return point;
}

// Creates the common bounded map used by all four LocalMap trajectories.
PointVector makeInitialMap(const std::uint32_t seed) {
  PointVector points;
  points.reserve(11U * 11U * 5U);
  const float offset = static_cast<float>(seed % 13U) * 0.001F;
  for (int x = -5; x <= 5; ++x) {
    for (int y = -5; y <= 5; ++y) {
      for (int z = -2; z <= 2; ++z) {
        points.push_back(makePoint(
            static_cast<float>(x * 70) + offset,
            static_cast<float>(y * 70),
            static_cast<float>(z * 90),
            static_cast<float>(points.size())));
      }
    }
  }
  return points;
}

// Advances the fixed allocation-free pseudo-random jitter stream.
float nextJitter(std::uint32_t& state) {
  state = state * 1664525U + 1013904223U;
  return static_cast<float>((state >> 8U) % 1000U) * 0.0001F;
}

// Returns the deterministic LiDAR trajectory position for one group.
std::array<double, 3> trajectoryPosition(
    const LocalScenario scenario,
    const std::size_t group) {
  if (scenario == LocalScenario::kStationaryDense) {
    return {0.0, 0.0, 0.0};
  }
  if (scenario == LocalScenario::kOpenSpace) {
    return {
        static_cast<double>(group) * kOpenSpaceStepMeters,
        0.0,
        0.0};
  }
  const std::size_t phase = (group / 250U) % 4U;
  if (scenario == LocalScenario::kBoundedLoop) {
    constexpr std::array<std::array<double, 3>, 4> loop{{
        {{0.0, 0.0, 0.0}},
        {{400.0, 0.0, 0.0}},
        {{400.0, 400.0, 0.0}},
        {{0.0, 0.0, 0.0}},
    }};
    return loop[phase];
  }
  constexpr std::array<std::array<double, 3>, 4> multi_axis{{
      {{0.0, 0.0, 0.0}},
      {{400.0, 0.0, 0.0}},
      {{400.0, 400.0, -400.0}},
      {{-100.0, -100.0, 100.0}},
  }};
  return multi_axis[phase];
}

// Checks all logical, ownership, cache, logger, and scratch hard bounds.
void requireLocalBounds(const LocalMapStatistics& state) {
  require(state.usable, "long-run local map entered fail-stop");
  require(
      state.published_nodes == state.total_point_count &&
          state.valid_point_count <= state.published_nodes,
      "published or valid node counts diverged");
  require(
      state.live_nodes ==
              state.published_nodes + state.rebuild_candidate_nodes +
                  state.detached_old_pending_delete_nodes &&
          state.live_nodes <= state.live_nodes_high_water &&
          state.live_nodes_high_water <= state.live_nodes_limit,
      "simultaneous node ownership exceeded its hard bound");
  require(
      state.deleted_point_cache <= state.deleted_point_cache_high_water &&
          state.deleted_point_cache_high_water <=
              state.deleted_point_cache_limit &&
          state.rebuild_log_operations <=
              state.rebuild_log_operations_high_water &&
          state.rebuild_log_operations_high_water <=
              state.rebuild_log_operations_limit,
      "deleted cache or rebuild log exceeded its hard bound");
  require(
      state.deletion_box_capacity <= 3U &&
          state.downsampled_insert_capacity <= kMaximumMappingSourcePoints &&
          state.direct_insert_capacity <= kMaximumMappingSourcePoints &&
          state.synchronous_rebuild_storage_points <=
              state.tree_flatten_capacity &&
          state.tree_flatten_capacity <= state.deleted_point_cache_limit &&
          state.asynchronous_rebuild_storage_points <=
              state.asynchronous_tree_flatten_capacity &&
          state.asynchronous_tree_flatten_capacity <=
              state.deleted_point_cache_limit &&
          state.downsample_search_points <=
              state.downsample_search_capacity &&
          state.downsample_search_capacity <=
              state.deleted_point_cache_limit,
      "local-map reusable scratch exceeded its configured owner bound");
}

// Waits for one comparable post-group state before process-memory sampling.
void waitForLocalMapRebuild(LocalMap& map) {
  const auto deadline = std::chrono::steady_clock::now() + kRebuildWaitLimit;
  while (LocalMapTestAccess::rebuildActive(map)) {
    require(
        std::chrono::steady_clock::now() < deadline,
        "local-map rebuild did not become quiescent");
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
}

#ifndef FAST_LIO_PHASE6_SANITIZER_BUILD
// Samples one completed 500-group window at the frozen 200 ms cadence.
void sampleMemoryWindow(
    std::vector<ProcessMemoryObservation>& samples) {
  auto next_sample = std::chrono::steady_clock::now();
  for (std::size_t index = 0U;
       index < kSamplesPerMemoryWindow;
       ++index) {
    std::this_thread::sleep_until(next_sample);
    samples.push_back(observeProcessMemory());
    next_sample += kMemorySamplePeriod;
  }
}

// Copies one optional process metric into a complete numeric series.
std::vector<double> metricValues(
    const std::vector<ProcessMemoryObservation>& samples,
    const bool pss) {
  std::vector<double> values;
  values.reserve(samples.size());
  for (const ProcessMemoryObservation& sample : samples) {
    if (pss && !sample.pss_kib.has_value()) {
      return {};
    }
    values.push_back(static_cast<double>(
        pss ? *sample.pss_kib : sample.rss_kib));
  }
  return values;
}

// Applies D6-4 bounds independently to one repeated LocalMap trajectory.
void requireMemoryEnvelope(
    const LocalScenario local_scenario,
    const char* scenario,
    const std::size_t repetition,
    const std::vector<ProcessMemoryObservation>& samples) {
  const bool open_space = local_scenario == LocalScenario::kOpenSpace;
  if (open_space) {
    require(
        samples.size() >= kOpenSpaceMinimumSamples &&
            samples.size() <= kOpenSpaceMinimumSamples + 1U,
        "open-space memory sample count differs");
  } else {
    const std::size_t expected_samples =
        (kEvaluationGroups / kGroupsPerMemoryWindow) *
        kSamplesPerMemoryWindow;
    require(samples.size() == expected_samples,
            "local-map memory window count differs");
  }
  const std::size_t rolling_window_size = open_space
      ? kOpenSpaceRollingWindowSize
      : kSamplesPerMemoryWindow;
  const std::size_t rolling_window_step = open_space
      ? kOpenSpaceRollingWindowStep
      : kSamplesPerMemoryWindow;
  const std::size_t trend_window_size = open_space
      ? kOpenSpaceTrendWindowSize
      : kSamplesPerMemoryWindow;
  const std::vector<double> rss_values = metricValues(samples, false);
  std::vector<double> active_heap_values;
  std::vector<double> rss_anon_values;
  std::vector<double> anonymous_values;
  active_heap_values.reserve(samples.size());
  rss_anon_values.reserve(samples.size());
  anonymous_values.reserve(samples.size());
  bool anonymous_complete = true;
  for (const ProcessMemoryObservation& sample : samples) {
    active_heap_values.push_back(
        static_cast<double>(sample.active_heap_kib));
    rss_anon_values.push_back(
        static_cast<double>(sample.rss_anon_kib));
    if (sample.anonymous_kib.has_value()) {
      anonymous_values.push_back(
          static_cast<double>(*sample.anonymous_kib));
    } else {
      anonymous_complete = false;
    }
  }
  const MetricEnvelope rss = summarizeMetric(
      samples,
      rss_values,
      0U,
      rolling_window_size,
      rolling_window_step,
      trend_window_size);
  const MetricEnvelope active_heap = summarizeMetric(
      samples,
      active_heap_values,
      0U,
      rolling_window_size,
      rolling_window_step,
      trend_window_size);
  const MetricEnvelope rss_anon = summarizeMetric(
      samples,
      rss_anon_values,
      0U,
      rolling_window_size,
      rolling_window_step,
      trend_window_size);
  const std::vector<double> pss_values = metricValues(samples, true);
  std::optional<MetricEnvelope> pss;
  std::optional<MetricEnvelope> anonymous;
  if (!pss_values.empty()) {
    pss = summarizeMetric(
        samples,
        pss_values,
        0U,
        rolling_window_size,
        rolling_window_step,
        trend_window_size);
  }
  if (anonymous_complete) {
    anonymous = summarizeMetric(
        samples,
        anonymous_values,
        0U,
        rolling_window_size,
        rolling_window_step,
        trend_window_size);
  }
  std::cout << "local_map_memory scenario=" << scenario
            << " repetition=" << repetition + 1U
            << " samples=" << samples.size()
            << " rss_p99_kib=" << rss.p99
            << " rss_maximum_kib=" << rss.maximum
            << " rss_rolling_p99_maximum_kib="
            << rss.rolling_p99_maximum
            << " rss_slope_upper_95_kib_per_min="
            << rss.slope_upper_95_kib_per_minute
            << " rss_first_last_p99_delta_kib="
            << rss.first_last_p99_delta_kib
            << " pss_p99_kib="
            << (pss.has_value() ? pss->p99 : -1.0)
            << " pss_maximum_kib="
            << (pss.has_value() ? pss->maximum : -1.0)
            << " pss_slope_upper_95_kib_per_min="
            << (pss.has_value()
                    ? pss->slope_upper_95_kib_per_minute
                    : -1.0)
            << " pss_first_last_p99_delta_kib="
            << (pss.has_value()
                    ? pss->first_last_p99_delta_kib
                    : -1.0)
            << " active_heap_slope_upper_95_kib_per_min="
            << active_heap.slope_upper_95_kib_per_minute
            << " active_heap_first_last_p99_delta_kib="
            << active_heap.first_last_p99_delta_kib
            << " rss_anon_slope_upper_95_kib_per_min="
            << rss_anon.slope_upper_95_kib_per_minute
            << " rss_anon_first_last_p99_delta_kib="
            << rss_anon.first_last_p99_delta_kib
            << " anonymous_slope_upper_95_kib_per_min="
            << (anonymous.has_value()
                    ? anonymous->slope_upper_95_kib_per_minute
                    : -1.0)
            << " anonymous_first_last_p99_delta_kib="
            << (anonymous.has_value()
                    ? anonymous->first_last_p99_delta_kib
                    : -1.0)
            << '\n';
  require(
      rss.rolling_p99_maximum <= kRssP99LimitKib &&
          rss.maximum <= kRssAbsoluteLimitKib &&
          rss.first_last_p99_delta_kib <=
              kFirstLastP99DeltaLimitKib,
      "local-map RSS envelope exceeded D6-4");
  if (local_scenario == LocalScenario::kBoundedLoop || open_space) {
    require(
        rss.slope_upper_95_kib_per_minute <=
            kSlopeUpperLimitKibPerMinute,
        "local-map RSS trend exceeded D6-4");
  }
  require(
      active_heap.slope_upper_95_kib_per_minute <=
              kSlopeUpperLimitKibPerMinute &&
          active_heap.first_last_p99_delta_kib <=
              kFirstLastP99DeltaLimitKib,
      "local-map active heap showed growth after warmup");
  if (pss.has_value()) {
    require(
        pss->rolling_p99_maximum <= kPssP99LimitKib &&
            pss->maximum <= kPssAbsoluteLimitKib &&
            pss->first_last_p99_delta_kib <=
                kFirstLastP99DeltaLimitKib,
        "local-map PSS envelope exceeded D6-4");
    if (open_space) {
      require(
          pss->slope_upper_95_kib_per_minute <=
              kSlopeUpperLimitKibPerMinute,
          "open-space PSS trend exceeded D6-4");
    }
  }
}
#endif

// Runs one query, map insertion, and moving-cube update without new scratch.
void runLocalGroup(
    LocalMap& map,
    const LocalScenario scenario,
    const std::size_t group,
    std::uint32_t& jitter_state,
    PointVector& candidates,
    std::vector<LocalMapNeighbors>& neighbors) {
  const std::array<double, 3> position =
      trajectoryPosition(scenario, group);
  map.updateFieldOfView(position);
  candidates[0] = makePoint(
      static_cast<float>(position[0]) + nextJitter(jitter_state),
      static_cast<float>(position[1]) + 0.25F,
      static_cast<float>(position[2]) + 0.25F,
      static_cast<float>(group));
  neighbors[0] = map.nearest(candidates[0]);
  map.insert(candidates, neighbors, true);
}

// Repeats one LocalMap trajectory with the manifest seed and stage prefixes.
void runLocalScenario(
    const LocalScenario scenario,
    const std::uint32_t seed,
    const char* scenario_name,
    const RunMode& mode) {
  for (std::size_t offset = 0U;
       offset < mode.repetition_count;
       ++offset) {
    const std::size_t repetition = mode.first_repetition + offset;
    LocalMap map(0.5, 1000.0, 100.0);
    map.reserveFrameScratch(kMaximumMappingSourcePoints);
    const PointVector initial = makeInitialMap(seed);
    require(
        map.initialize(initial) ==
            LocalMapInitializationStatus::kInitialized,
        "long-run initial map did not build");
    std::uint32_t jitter_state = seed;
    PointVector candidates(1U);
    std::vector<LocalMapNeighbors> neighbors(1U);
#ifndef FAST_LIO_PHASE6_SANITIZER_BUILD
    std::vector<ProcessMemoryObservation> memory_samples;
    const bool sample_open_space =
        mode.measure_memory && scenario == LocalScenario::kOpenSpace;
    if (mode.measure_memory) {
      memory_samples.reserve(
          sample_open_space
              ? 4096U
              : (kEvaluationGroups / kGroupsPerMemoryWindow) *
                    kSamplesPerMemoryWindow);
    }
    std::unique_ptr<ProcessSampler> process_sampler;
    std::chrono::steady_clock::time_point sampling_origin;
#endif
    for (std::size_t group = 0; group < kWarmupGroups; ++group) {
      runLocalGroup(
          map, scenario, group, jitter_state, candidates, neighbors);
    }
    waitForLocalMapRebuild(map);
    requireLocalBounds(map.statistics());
#ifndef FAST_LIO_PHASE6_SANITIZER_BUILD
    if (sample_open_space) {
      sampling_origin = std::chrono::steady_clock::now();
      process_sampler =
          std::make_unique<ProcessSampler>(memory_samples);
      process_sampler->start(sampling_origin);
    }
#endif
    std::size_t completed_memory_windows = 0U;
    for (std::size_t group = 0; group < kEvaluationGroups; ++group) {
      runLocalGroup(
          map,
          scenario,
          kWarmupGroups + group,
          jitter_state,
          candidates,
          neighbors);
      if ((group + 1U) % kGroupsPerMemoryWindow == 0U) {
        waitForLocalMapRebuild(map);
        requireLocalBounds(map.statistics());
        ++completed_memory_windows;
#ifndef FAST_LIO_PHASE6_SANITIZER_BUILD
        if (mode.measure_memory) {
          if (sample_open_space) {
            std::this_thread::sleep_until(
                sampling_origin +
                kOpenSpaceMemoryWindowDuration * completed_memory_windows);
          } else {
            sampleMemoryWindow(memory_samples);
          }
        }
#endif
      }
    }
    require(
        completed_memory_windows ==
            kEvaluationGroups / kGroupsPerMemoryWindow,
        "local-map evaluation window count differs");
    const LocalMapStatistics completed = map.statistics();
    requireLocalBounds(completed);
#ifndef FAST_LIO_PHASE6_SANITIZER_BUILD
    if (process_sampler) {
      process_sampler->stop();
      require(!process_sampler->overflowed(),
              "open-space process sampler overflowed");
    }
    if (mode.measure_memory) {
      requireMemoryEnvelope(
          scenario, scenario_name, repetition, memory_samples);
    }
#else
    (void)mode;
#endif
  }
}

// Creates non-collinear points for the forced active-rebuild trajectory.
Tree::PointVector makeRebuildPoints(
    const std::size_t count,
    const float x_offset) {
  Tree::PointVector points;
  points.reserve(count);
  for (std::size_t index = 0; index < count; ++index) {
    points.push_back(makePoint(
        x_offset + static_cast<float>(index) * 0.01F,
        static_cast<float>(index % 257U) * 0.03F,
        static_cast<float>(index % 61U) * 0.05F,
        static_cast<float>(index)));
  }
  return points;
}

// Waits for one deterministic asynchronous rebuild handshake state.
void waitForRebuildState(Tree& tree, const bool snapshot) {
  const auto deadline = std::chrono::steady_clock::now() + kRebuildWaitLimit;
  while (snapshot ? !tree.rebuild_snapshot_ready_for_testing()
                  : tree.rebuild_active_for_testing()) {
    require(
        std::chrono::steady_clock::now() < deadline,
        "long-run rebuild handshake timed out");
    std::this_thread::yield();
  }
}

// Repeats the 120000+10000 active-rebuild trajectory and ownership checks.
void runRebuildActive() {
  for (std::size_t repetition = 0; repetition < kRepetitions; ++repetition) {
    Tree tree;
    Tree::PointVector initial = makeRebuildPoints(kRebuildWarmupNodes, 0.0F);
    tree.Build(initial);
    tree.pause_next_rebuild_after_snapshot_for_testing();
    require(tree.request_root_rebuild_for_testing(),
            "long-run root rebuild was not selected");
    waitForRebuildState(tree, true);
    const Tree::NodeStatistics snapshot = tree.node_statistics();
    require(
        snapshot.asynchronous_rebuild_storage_points ==
                kRebuildWarmupNodes &&
            snapshot.asynchronous_rebuild_storage_points <=
                snapshot.asynchronous_rebuild_storage_capacity &&
            snapshot.asynchronous_rebuild_storage_capacity <=
                snapshot.deleted_point_cache_limit,
        "active-rebuild flatten storage exceeded its bound");
    Tree::PointVector additions =
        makeRebuildPoints(kEvaluationGroups, 10000.0F);
    tree.Add_Points(additions, false);
    require(
        tree.rebuild_log_statistics().operations == additions.size(),
        "active-rebuild operation prefix was not retained");
    tree.resume_rebuild_after_snapshot_for_testing();
    waitForRebuildState(tree, false);
    const Tree::NodeStatistics nodes = tree.node_statistics();
    const Tree::RebuildLogStatistics log = tree.rebuild_log_statistics();
    require(
        nodes.published == kRebuildWarmupNodes + kEvaluationGroups &&
            nodes.rebuild_candidate == 0U &&
            nodes.detached_old_pending_delete == 0U &&
            nodes.live == nodes.published &&
            nodes.live_high_water >= 2U * nodes.published &&
            nodes.live_high_water <= nodes.live_limit &&
            nodes.deleted_point_cache <=
                nodes.deleted_point_cache_high_water &&
            nodes.deleted_point_cache_high_water <=
                nodes.deleted_point_cache_limit,
        "active-rebuild physical ownership counters differ");
    require(
        log.operations == 0U &&
            log.high_watermark >= kEvaluationGroups &&
            log.high_watermark <= log.limit,
        "active-rebuild logger did not drain within its bound");
  }
}

}  // namespace

// Executes the selected fixed-seed structural or isolated memory repetition.
int main(const int argc, char* argv[]) {
  try {
    const RunMode mode = parseRunMode(argc, argv);
#ifdef FAST_LIO_PHASE6_SANITIZER_BUILD
    require(!mode.measure_memory,
            "sanitizer build cannot provide process-memory evidence");
#endif
    runLocalScenario(
        LocalScenario::kStationaryDense, 6003U, "stationary_dense", mode);
    runLocalScenario(
        LocalScenario::kBoundedLoop, 6004U, "bounded_loop", mode);
    runLocalScenario(
        LocalScenario::kOpenSpace, 6005U, "open_space", mode);
    runLocalScenario(
        LocalScenario::kMultiAxisMove, 6006U, "multi_axis_move", mode);
    if (!mode.measure_memory) {
      runRebuildActive();
    }
    std::cout << "phase6 map long-run contract passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "phase6_map_long_run_test: " << error.what() << '\n';
    return 1;
  }
}
