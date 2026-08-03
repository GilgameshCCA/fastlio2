#ifndef FAST_LIO_CORE_ESTIMATION_SESSION_HPP
#define FAST_LIO_CORE_ESTIMATION_SESSION_HPP

#include <cstdint>
#include <optional>

#include "fast_lio/core/fast_lio_config.hpp"
#include "mapping_engine.hpp"
#include "sensor_frontend_runtime_access.hpp"

namespace fast_lio {
namespace core {

/**
 * Cold single-owner estimation modules for one committed runtime session.
 *
 * Contract:
 * - Construction creates a fresh frontend, IMU/filter, map, and mapping scratch.
 * - An optional D4-8 bootstrap contains only one legal trigger input and its
 *   self-sync offset; no old queue, EKF, map, or coordinator state is moved.
 * - SensorFrontend and MappingEngine communicate only through value contracts.
 *
 * This source-tree-only owner is not installed. The runtime must serialize
 * frontend prepare/commit/group operations, call preprocess/mapping unlocked,
 * and never expose either submodule or carry this object across session IDs.
 */
class EstimationSession {
 public:
  // Constructs all-cold owners and consumes an optional trigger exactly once.
  explicit EstimationSession(
      const FastLioCoreConfig& config,
      std::optional<FrontendSessionBootstrap> bootstrap =
          std::nullopt);

  // Pushes one frame through the existing frontend policy.
  PushResult pushLidar(Mid360Frame&& frame);

  // Pushes one IMU value through the existing frontend policy.
  PushResult pushImu(ImuSample sample);

  // Extracts the immediately preceding anchored LiDAR transition.
  FrontendContinuityTransition extractLidarTransition(
      Mid360Frame&& rejected_input);

  // Extracts the immediately preceding anchored IMU transition.
  FrontendContinuityTransition extractImuTransition();

  // Extracts one raw frame while the runtime owns its short state lock.
  std::optional<FrontendPreprocessingTask> preparePreprocessing();

  // Runs exactly one preprocessing pass with the runtime lock released.
  FrontendPreprocessingResult preprocess(
      FrontendPreprocessingTask&& task);

  // Commits one matching processed candidate under the runtime lock.
  FrontendPreprocessingCommitStatus commitPreprocessing(
      FrontendPreprocessingResult&& result);

  // Transfers one ready group under the runtime lock.
  MeasurementResult tryGetReadyMeasurement();

  // Returns whether this session has committed its first LiDAR anchor.
  bool hasFirstLidarTime() const noexcept;

  // Commits the first ready group's begin time as mapping context.
  void anchorFirstLidarTime(double time_seconds) noexcept;

  // Runs the only serialized mapping call with no runtime lock held.
  MappingResult process(
      const MeasurementGroup& group,
      MappingOutputRequest request);

  // Copies bounded map and rebuild-log ownership from this cold session.
  MappingMemoryStatistics mapMemoryStatistics() const;

#ifdef FAST_LIO_MAPPING_ENGINE_TESTING
  // Arms one real late map-commit failure in the testable mapping owner.
  void failNextMapCommitForTest();

  // Arms one real late map-capacity fail-stop in the testable mapping owner.
  void failNextMapCapacityForTest();
#endif

  // Returns the latest frontend eviction total for cumulative accounting.
  std::uint64_t observedEvictedLidarFrames() const noexcept;

  // Advances the frontend eviction watermark after one LiDAR call.
  void setObservedEvictedLidarFrames(std::uint64_t count) noexcept;

 private:
#ifdef FAST_LIO_CORE_TESTING
  // Lives before and is destroyed after every real test-session owner.
  class OwnerLifetimeProbe {
   public:
    // Accounts one new candidate or committed owner.
    OwnerLifetimeProbe();
    // Accounts release only after all later-declared owners are destroyed.
    ~OwnerLifetimeProbe();
  };

  OwnerLifetimeProbe owner_lifetime_probe_;
#endif
  SensorFrontend frontend_;
  MappingEngine mapping_;
  std::optional<double> first_lidar_time_seconds_;
  std::uint64_t observed_evicted_lidar_frames_ = 0;

#ifdef FAST_LIO_CORE_TESTING
 public:
  // Rebuilds only the current test map while the core worker is idle.
  void rebuildMapForTest(std::size_t point_count);
#endif
};

}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_CORE_ESTIMATION_SESSION_HPP
