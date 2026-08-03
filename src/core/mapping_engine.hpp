#ifndef FAST_LIO_CORE_MAPPING_ENGINE_HPP
#define FAST_LIO_CORE_MAPPING_ENGINE_HPP

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include "fast_lio/core/fast_lio_config.hpp"
#include "fast_lio/core/measurement_group.hpp"

namespace fast_lio {
namespace core {

/**
 * Internal synchronous mapping-core contract.
 *
 * MappingEngine owns its IKFoM filter, ImuProcessor, local map, and reusable
 * frame scratch. process() consumes one caller-owned MeasurementGroup by
 * const view and returns a small value result plus read-only point views.
 * The first ready group remains a caller-owned coordination step; its LiDAR
 * begin time is then passed as an ordinary double to every process() call.
 *
 * Example:
 *   MappingEngine engine(config);
 *   MappingOutputRequest request;
 *   request.undistorted_world = true;
 *   MappingResult result =
 *       engine.process(group, first_lidar_time_seconds, request);
 *   if (result.output_eligible) {
 *     consumeImmediately(result.undistorted_world);
 *   }
 *
 * Point views remain valid only until the next process() call on this engine
 * or engine destruction. The caller must consume them synchronously; there is
 * deliberately no generation token, runtime lease check, deep-copy queue, or
 * asynchronous callback. The module must not include ROS, Livox, TF, runtime
 * paths, publishers, file output, or coordinator types. Callers must not
 * mutate or retain the engine's filter, map, PCL storage, or frame scratch.
 */

/**
 * Preallocated contiguous destination for one optional full-cloud transform.
 *
 * A null data pointer with zero capacity requests the engine-owned synchronous
 * scratch path. Otherwise data addresses already-constructed point objects
 * and capacity bounds every write. Ownership and logical size remain with the
 * caller; the returned MappingPointCloudView reports the written prefix.
 */
struct MappingPointCloudBuffer {
  // First writable preallocated point, or null for engine-owned scratch.
  MeasurementGroup::Point* data = nullptr;
  // Maximum writable point count at data.
  std::size_t capacity = 0;
};

/**
 * Full-cloud products requested by the synchronous or asynchronous caller.
 *
 * Downsampled world points are always produced by the map transaction.
 * Full undistorted world/body products are optional because ROS publication
 * and PCD settings may not consume them. The request changes only result
 * materialization, never filtering, matching, state, or map decisions.
 */
struct MappingOutputRequest {
  // Generates the full undistorted cloud in the world frame.
  bool undistorted_world = false;
  // Generates the full undistorted cloud in the IMU body frame.
  bool undistorted_imu_body = false;
  // Optional caller-owned direct destination for undistorted_world.
  MappingPointCloudBuffer undistorted_world_destination;
  // Optional caller-owned direct destination for undistorted_imu_body.
  MappingPointCloudBuffer undistorted_imu_body_destination;
};

// Mutually exclusive outcome of one synchronous process() call.
enum class MappingProcessStatus {
  // IMU initialization consumed the group; no propagation proof or output.
  kInitializing,
  // Propagation completed but the undistorted cloud was empty.
  kEmptyScan,
  // The map is absent and the downsampled scan contains at most five points.
  kMapInitializationDeferred,
  // The first map was built; measurement update waits for the next group.
  kMapInitialized,
  // An existing map received fewer than five downsampled points.
  kTooFewPoints,
  // IEKF update and map commit completed and normal output is eligible.
  kUpdated,
  // A preflight or late mapping fault ended processing for this engine owner.
  kFault,
};

// Closed set of mapping faults interpreted by the ROS coordinator as X.
enum class MappingFaultReason {
  // No fault is present.
  kNone,
  // The group, first-LiDAR context, or configured value is invalid.
  kInvalidInput,
  // The owned IMU processor rejected its input or state.
  kImuProcessing,
  // IMU success did not prove the exact current group end and identity.
  kPropagationProof,
  // The source cloud exceeds the fixed 80000-point policy.
  kSourcePointCapacity,
  // A map mutation failed after measurement work but before success output.
  kMapCommit,
  // A map or asynchronous rebuild-log transaction reached its fixed capacity.
  kMapCapacity,
};

/**
 * Exact proof that owned IMU processing reached one current group end.
 *
 * Presence identifies the group by epoch and LiDAR begin/end values. The
 * processed end must equal lidar_end_time_seconds exactly; the caller only
 * checks that this proof belongs to the group/epoch it submitted and does not
 * repeat the processor's floating-point state-machine logic.
 */
struct MappingPropagationProof {
  // Frontend epoch copied from the processed group.
  std::uint64_t epoch_id = 0;
  // LiDAR begin time copied from the processed group.
  double lidar_begin_time_seconds = 0.0;
  // LiDAR end time copied from the processed group.
  double lidar_end_time_seconds = 0.0;
  // Exact end time reported by the owned ImuProcessor.
  double processed_end_time_seconds = 0.0;
};

/**
 * Complete public value snapshot of the 23-DOF IKFoM state and covariance.
 *
 * Rotations are row-major, while both quaternion copies preserve the exact
 * IKFoM x/y/z/w coefficients used by legacy ROS output. Translation,
 * velocity, bias, and gravity values retain existing SI/manifold units.
 * covariance is the full 23x23 row-major matrix. The snapshot is a copy and
 * cannot mutate engine-owned filter state.
 */
struct MappingStateSnapshot {
  // World-frame IMU position.
  std::array<double, 3> position{};
  // World-from-IMU rotation.
  std::array<double, 9> rotation{};
  // Exact world-from-IMU quaternion coefficients in x/y/z/w order.
  std::array<double, 4> orientation_quaternion{};
  // LiDAR-to-IMU rotation.
  std::array<double, 9> extrinsic_rotation{};
  // Exact LiDAR-to-IMU quaternion coefficients in x/y/z/w order.
  std::array<double, 4> extrinsic_orientation_quaternion{};
  // LiDAR-to-IMU translation.
  std::array<double, 3> extrinsic_translation{};
  // World-frame velocity.
  std::array<double, 3> velocity{};
  // Gyroscope bias.
  std::array<double, 3> gyroscope_bias{};
  // Accelerometer bias.
  std::array<double, 3> accelerometer_bias{};
  // Gravity manifold vector.
  std::array<double, 3> gravity{};
  // Complete row-major 23x23 covariance.
  std::array<double, 23 * 23> covariance{};
};

/**
 * PCL metadata copied into a result without exposing mutable cloud storage.
 */
struct MappingCloudMetadata {
  // PCL header sequence.
  std::uint32_t sequence = 0;
  // PCL header stamp.
  std::uint64_t stamp = 0;
  // PCL header frame identifier.
  std::string frame_id;
  // Organized-cloud width and height.
  std::uint32_t width = 0;
  std::uint32_t height = 0;
  // Existing PCL finite-point flag.
  bool is_dense = false;
  // Homogeneous sensor origin.
  std::array<float, 4> sensor_origin{};
  // Sensor orientation in x/y/z/w order.
  std::array<float, 4> sensor_orientation{};
};

/**
 * Read-only view over engine-owned PointXYZINormal values.
 *
 * data is null exactly when size is zero. Every point retains x/y/z,
 * intensity, normal_x/y/z, and curvature. The pointer obeys the enclosing
 * MappingResult lifetime precondition and never grants mutable PCL storage.
 */
struct MappingPointCloudView {
  // Point type already established at the frontend/processor boundary.
  using Point = MeasurementGroup::Point;
  // PCL container type already established at the same boundary.
  using PointCloud = MeasurementGroup::PointCloud;

  // Immutable source cloud for synchronous ROS/PCL conversion, or null.
  const PointCloud* cloud = nullptr;
  // First immutable point, or null for an empty view.
  const Point* data = nullptr;
  // Number of contiguous immutable points.
  std::size_t size = 0;
  // Small copied metadata associated with this view.
  MappingCloudMetadata metadata;

  // Returns true exactly when no point is exposed.
  bool empty() const noexcept {
    return size == 0;
  }

  // Returns the first point pointer for range-style read-only iteration.
  const Point* begin() const noexcept {
    return data;
  }

  // Returns one-past-last, preserving null for an empty view.
  const Point* end() const noexcept {
    return data == nullptr ? nullptr : data + size;
  }
};

/**
 * Source-only value snapshot of bounded map and rebuild-log ownership.
 *
 * Node fields count physical non-sentinel nodes. Operation fields count
 * occupied fixed rebuild-log slots. The value owns no map storage or pointer.
 */
struct MappingMemoryStatistics {
  std::size_t published_nodes = 0;
  std::size_t rebuild_candidate_nodes = 0;
  std::size_t detached_old_pending_delete_nodes = 0;
  std::size_t live_nodes = 0;
  std::size_t live_nodes_high_water = 0;
  std::size_t live_nodes_limit = 0;
  std::size_t rebuild_log_operations = 0;
  std::size_t rebuild_log_operations_high_water = 0;
  std::size_t rebuild_log_operations_limit = 0;
};

/**
 * Per-group values needed by compatibility checks and runtime statistics.
 */
struct MappingStatistics {
  // Source points before mapping downsampling.
  std::size_t undistorted_point_count = 0;
  // Points after mapping downsampling.
  std::size_t downsampled_point_count = 0;
  // Point-to-plane rows retained by the final measurement callback.
  std::size_t effective_point_count = 0;
  // Measurement-model callback invocations in this group.
  std::size_t measurement_callback_count = 0;
  // No-effective-point diagnostics produced by those callbacks.
  std::size_t no_effective_point_diagnostic_count = 0;
  // Local-map total and valid node counts after processing.
  std::size_t map_total_point_count = 0;
  std::size_t map_valid_point_count = 0;
  // Local-map total and valid node counts before IEKF/map insertion.
  std::size_t map_total_point_count_before_update = 0;
  std::size_t map_valid_point_count_before_update = 0;
  // Points inserted and deleted during this group.
  std::size_t inserted_point_count = 0;
  std::size_t deleted_point_count = 0;
  // Bounded physical map and rebuild-log ownership after this group.
  MappingMemoryStatistics map_memory;
};

/**
 * Per-group wall-clock diagnostics retained by the ROS timing output.
 *
 * These observations do not affect algorithm decisions and are not numerical
 * equivalence fields. They use the existing OpenMP wall clock and remain zero
 * on paths that do not reach the corresponding stage.
 */
struct MappingTimingStatistics {
  // IMU, local-map update, and scan downsampling through the legacy t1 point.
  double imu_and_downsample_seconds = 0.0;
  // Legacy match stage through effective-point compression.
  double matching_seconds = 0.0;
  // Legacy solve stage that constructs h/h_x after matching.
  double jacobian_construction_seconds = 0.0;
  // IKFoM solve-only time reported through its existing output parameter.
  double filter_solve_seconds = 0.0;
  // Complete iterated measurement update wall time.
  double measurement_update_seconds = 0.0;
  // Legacy t3-t1 interval from downsampling through pre-map preparation.
  double pre_map_commit_seconds = 0.0;
  // Incremental map insertion wall time.
  double map_incremental_seconds = 0.0;
  // Local cube box-deletion wall time.
  double map_delete_seconds = 0.0;
  // Legacy t5-t0 interval ending immediately after map insertion.
  double total_seconds = 0.0;
};

/**
 * Fixed logical stage order for one result; this is not a general event bus.
 *
 * Success stores the confirmed D3-5/D3-9 content order. The engine returns it
 * only after kMapCommit has succeeded, so the ROS adapter emits all normal
 * effects after the algorithm transaction while preserving this order.
 */
enum class MappingLogicalStage {
  kPreUpdateLog,
  kMeasurementDiagnostics,
  kCurrentOdometry,
  kMapCommit,
  kPathCloudPcdStatistics,
};

/**
 * Result of one synchronous MappingEngine call.
 *
 * pre_update_state is present once a mapped frame enters IEKF; post_update
 * state and current_odometry_covariance are present only after an update.
 * output_eligible is true only for kUpdated after map commit. A fault never
 * exposes normal output views/events; late faults may retain the documented
 * count of already occurred measurement diagnostics before terminal X.
 */
struct MappingResult {
  // Main processing outcome.
  MappingProcessStatus status = MappingProcessStatus::kFault;
  // Specific failure, or kNone for every nonfault status.
  MappingFaultReason fault = MappingFaultReason::kInvalidInput;
  // True only when this call commits the final IMU initialization candidate.
  bool initialization_completed = false;
  // Present for every path after exact successful IMU propagation.
  std::optional<MappingPropagationProof> propagation;
  // Current begin time minus this session's first ready-group anchor.
  double session_relative_lidar_begin_time_seconds = 0.0;
  // Update-entry state used by the legacy pre-update log.
  std::optional<MappingStateSnapshot> pre_update_state;
  // Current state and P after the IEKF update.
  std::optional<MappingStateSnapshot> post_update_state;
  // Current-frame ROS 6x6 covariance in row-major message order.
  std::array<double, 36> current_odometry_covariance{};
  // Immediate views needed by existing dense/downsampled output choices.
  MappingPointCloudView undistorted_lidar;
  MappingPointCloudView downsampled_lidar;
  MappingPointCloudView undistorted_world;
  MappingPointCloudView downsampled_world;
  MappingPointCloudView undistorted_imu_body;
  // Closed, fixed-size content order for successful adapter output.
  std::array<MappingLogicalStage, 5> logical_stages{};
  // Number of initialized entries in logical_stages.
  std::size_t logical_stage_count = 0;
  // True only after the mapping transaction and map commit succeed.
  bool output_eligible = false;
  // Map and point-count observations for this group.
  MappingStatistics statistics;
  // Existing runtime timing observations for ROS logs/statistics.
  MappingTimingStatistics timings;
};

#ifdef FAST_LIO_MAPPING_ENGINE_TESTING
// Small copied engine state used only by ownership/capacity tests.
struct MappingEngineSnapshot {
  // Current complete filter value.
  MappingStateSnapshot state;
  // True after a first map with more than five points has been built.
  bool map_initialized = false;
  // Current local-map total and valid node counts.
  std::size_t map_total_point_count = 0;
  std::size_t map_valid_point_count = 0;
  // Current reusable frame capacities after any required prewarm.
  std::size_t world_point_capacity = 0;
  std::size_t neighbor_capacity = 0;
  std::size_t normal_capacity = 0;
  std::size_t effective_point_capacity = 0;
  // Full-cloud transform counts used to prove output materialization gates.
  std::size_t undistorted_world_transform_count = 0;
  std::size_t undistorted_imu_body_transform_count = 0;
};
#endif

class MappingEngineTestAccess;

/**
 * Single-owner synchronous downstream mapping engine.
 *
 * Configuration and owned algorithm state are fixed at construction. The
 * class is noncopyable; one caller serializes all calls. No reset/recovery API
 * exists because a MappingProcessStatus::kFault is terminal for the current
 * ROS coordinator. The implementation is hidden so IKFoM, KD_TREE, mutable
 * PCL containers, and the ikd-Tree rebuild thread cannot cross this boundary.
 */
class MappingEngine {
 public:
  // Validates configuration and constructs all owned downstream state.
  explicit MappingEngine(MappingConfig config);
  // Stops owned ikd-Tree activity before releasing filter/map/scratch state.
  ~MappingEngine();

  // Engine ownership and point-view lifetime forbid copying.
  MappingEngine(const MappingEngine&) = delete;
  // Engine state cannot be assigned across owners.
  MappingEngine& operator=(const MappingEngine&) = delete;

  // Processes one post-first group synchronously using ordinary time context.
  MappingResult process(
      const MeasurementGroup& measurement,
      double first_lidar_time_seconds,
      MappingOutputRequest output_request = {});

  // Copies the current bounded map and rebuild-log ownership counters.
  MappingMemoryStatistics memoryStatistics() const;

#ifdef FAST_LIO_MAPPING_ENGINE_TESTING
  // Copies current state, map counts, and reusable capacities for observation.
  MappingEngineSnapshot snapshot() const;
#endif

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;

  friend class MappingEngineTestAccess;
};

}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_CORE_MAPPING_ENGINE_HPP
