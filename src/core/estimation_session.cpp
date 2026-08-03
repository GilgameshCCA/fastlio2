#include "estimation_session.hpp"

#ifdef FAST_LIO_MAPPING_ENGINE_TESTING
#include "mapping_engine_test_access.hpp"
#endif
#ifdef FAST_LIO_CORE_TESTING
#include "fast_lio_core_test_hooks.hpp"
#endif

#include <utility>

namespace fast_lio {
namespace core {

#ifdef FAST_LIO_CORE_TESTING
// Starts one source-tree-only session-owner lifetime interval.
EstimationSession::OwnerLifetimeProbe::OwnerLifetimeProbe() {
  testing::recordSessionOwnerConstructed();
}

// Ends the interval after frontend, mapping, and every scratch owner is gone.
EstimationSession::OwnerLifetimeProbe::~OwnerLifetimeProbe() {
  testing::recordSessionOwnerDestroyed();
}
#endif

// Constructs all-cold owners and consumes an optional trigger exactly once.
EstimationSession::EstimationSession(
    const FastLioCoreConfig& config,
    std::optional<FrontendSessionBootstrap> bootstrap)
    : frontend_(config.frontend),
      mapping_(config.mapping) {
  if (bootstrap.has_value()) {
    SensorFrontendRuntimeAccess::applySessionBootstrap(
        frontend_, std::move(*bootstrap));
  }
}

// Pushes one frame through the existing frontend policy.
PushResult EstimationSession::pushLidar(Mid360Frame&& frame) {
  return frontend_.pushLidar(std::move(frame));
}

// Pushes one IMU value through the existing frontend policy.
PushResult EstimationSession::pushImu(ImuSample sample) {
  return frontend_.pushImu(std::move(sample));
}

// Extracts the immediately preceding anchored LiDAR transition.
FrontendContinuityTransition
EstimationSession::extractLidarTransition(
    Mid360Frame&& rejected_input) {
  return SensorFrontendRuntimeAccess::extractLidarTransition(
      frontend_, std::move(rejected_input));
}

// Extracts the immediately preceding anchored IMU transition.
FrontendContinuityTransition
EstimationSession::extractImuTransition() {
  return SensorFrontendRuntimeAccess::extractImuTransition(
      frontend_);
}

// Extracts one raw frame while the runtime owns its short state lock.
std::optional<FrontendPreprocessingTask>
EstimationSession::preparePreprocessing() {
  return SensorFrontendRuntimeAccess::prepare(frontend_);
}

// Runs exactly one preprocessing pass with the runtime lock released.
FrontendPreprocessingResult EstimationSession::preprocess(
    FrontendPreprocessingTask&& task) {
  return SensorFrontendRuntimeAccess::preprocess(
      frontend_, std::move(task));
}

// Commits one matching processed candidate under the runtime lock.
FrontendPreprocessingCommitStatus
EstimationSession::commitPreprocessing(
    FrontendPreprocessingResult&& result) {
  return SensorFrontendRuntimeAccess::commit(
      frontend_, std::move(result));
}

// Transfers one ready group under the runtime lock.
MeasurementResult EstimationSession::tryGetReadyMeasurement() {
  return SensorFrontendRuntimeAccess::tryGetReadyMeasurement(
      frontend_);
}

// Returns whether this session has committed its first LiDAR anchor.
bool EstimationSession::hasFirstLidarTime() const noexcept {
  return first_lidar_time_seconds_.has_value();
}

// Commits the first ready group's begin time as mapping context.
void EstimationSession::anchorFirstLidarTime(
    double time_seconds) noexcept {
  first_lidar_time_seconds_ = time_seconds;
}

// Runs the only serialized mapping call with no runtime lock held.
MappingResult EstimationSession::process(
    const MeasurementGroup& group,
    MappingOutputRequest request) {
  return mapping_.process(
      group, *first_lidar_time_seconds_, request);
}

// Copies bounded map and rebuild-log ownership from this cold session.
MappingMemoryStatistics EstimationSession::mapMemoryStatistics() const {
  return mapping_.memoryStatistics();
}

#ifdef FAST_LIO_MAPPING_ENGINE_TESTING
// Arms one real late map-commit failure in the testable mapping owner.
void EstimationSession::failNextMapCommitForTest() {
  MappingEngineTestAccess::
      failNextMapCommitAfterDownsampledAdd(mapping_);
}

// Arms one real late map-capacity fail-stop in the testable mapping owner.
void EstimationSession::failNextMapCapacityForTest() {
  MappingEngineTestAccess::
      failNextMapCapacityAfterDownsampledAdd(mapping_);
}
#endif

// Returns the latest frontend eviction total for cumulative accounting.
std::uint64_t
EstimationSession::observedEvictedLidarFrames() const noexcept {
  return observed_evicted_lidar_frames_;
}

// Advances the frontend eviction watermark after one LiDAR call.
void EstimationSession::setObservedEvictedLidarFrames(
    std::uint64_t count) noexcept {
  observed_evicted_lidar_frames_ = count;
}

#ifdef FAST_LIO_CORE_TESTING
// Rebuilds a deterministic map only through the testable mapping archive.
void EstimationSession::rebuildMapForTest(
    const std::size_t point_count) {
  MappingEngineTestAccess::rebuildMapWithDistinctPoints(
      mapping_, point_count);
}
#endif

}  // namespace core
}  // namespace fast_lio
