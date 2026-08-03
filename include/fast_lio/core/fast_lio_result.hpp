#ifndef FAST_LIO_CORE_FAST_LIO_RESULT_HPP
#define FAST_LIO_CORE_FAST_LIO_RESULT_HPP

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <variant>

#include "fast_lio/core/fast_lio_export.hpp"
#include "fast_lio/core/measurement_group.hpp"

namespace fast_lio {
namespace core {

/**
 * Read-only asynchronous result values and the closed control-event set.
 *
 * Contract:
 * - FrameResult contains copies or immutable views owned by one move-only
 *   FrameResultLease. A view remains valid until that lease is destroyed.
 * - A lease may outlive FastLioCore and safely returns its fixed pool slot
 *   through an internal control block.
 * - ControlEvent has exactly four alternatives and is delivered in generation
 *   order on the core worker thread, at most once per generated event.
 * - The result callback transfers sole lease ownership. A consumer may move
 *   that lease to another thread, but must serialize access to the same lease
 *   and release it before retaining any raw point-view pointer.
 *
 * Example:
 *   void consume(FrameResultLease&& lease) {
 *     if (lease) {
 *       for (const auto& point : lease->downsampled_world) {
 *         inspect(point);
 *       }
 *     }
 *   }
 *
 * This module exposes no mutable PCL container, IKFoM/KD_TREE object, lock,
 * thread, queue, ROS message, or generic string event. Consumers must not keep
 * raw view pointers after releasing the enclosing lease.
 */

/**
 * Complete copied snapshot of the existing 23-DOF IKFoM state.
 *
 * Rotations are row-major; quaternion coefficients are x/y/z/w. Position,
 * translation, and velocity are metres/metres per second, angular values use
 * radians, and covariance is the existing row-major 23x23 matrix. The value
 * cannot mutate core-owned filter state.
 */
struct StateSnapshot {
  // World-frame IMU position.
  std::array<double, 3> position{};
  // World-from-IMU rotation.
  std::array<double, 9> rotation{};
  // World-from-IMU quaternion coefficients in x/y/z/w order.
  std::array<double, 4> orientation_quaternion{};
  // LiDAR-to-IMU rotation.
  std::array<double, 9> extrinsic_rotation{};
  // LiDAR-to-IMU quaternion coefficients in x/y/z/w order.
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
 * PCL-compatible metadata copied without exposing its mutable cloud object.
 */
struct PointCloudMetadata {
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
 * Const contiguous view over points stored in one leased result slot.
 *
 * data is null exactly when size is zero. Every point preserves x/y/z,
 * intensity, normal_x/y/z, and curvature. No operation grants mutable access
 * to the point buffer or its capacity.
 */
struct PointCloudView {
  // Canonical point type already established at the public sensor boundary.
  using Point = MeasurementGroup::Point;

  // First immutable point, or null for an empty view.
  const Point* data = nullptr;
  // Number of contiguous immutable points.
  std::size_t size = 0;
  // Small copied metadata associated with this product.
  PointCloudMetadata metadata;

  // Returns true exactly when this view exposes no points.
  bool empty() const noexcept {
    return size == 0;
  }

  // Returns the first point for read-only range iteration.
  const Point* begin() const noexcept {
    return data;
  }

  // Returns one-past-last, preserving null for an empty view.
  const Point* end() const noexcept {
    return data == nullptr ? nullptr : data + size;
  }
};

/**
 * Exact count observations associated with one eligible mapping result.
 */
struct FrameStatistics {
  // Source points before mapping downsampling.
  std::size_t undistorted_point_count = 0;
  // Points after mapping downsampling.
  std::size_t downsampled_point_count = 0;
  // Point-to-plane rows retained by the final measurement callback.
  std::size_t effective_point_count = 0;
  // Measurement-model callback invocations in this frame.
  std::size_t measurement_callback_count = 0;
  // No-effective-point diagnostics produced by those callbacks.
  std::size_t no_effective_point_diagnostic_count = 0;
  // Local-map node counts after processing.
  std::size_t map_total_point_count = 0;
  std::size_t map_valid_point_count = 0;
  // Local-map node counts before the IEKF/map update.
  std::size_t map_total_point_count_before_update = 0;
  std::size_t map_valid_point_count_before_update = 0;
  // Points inserted and deleted during this frame.
  std::size_t inserted_point_count = 0;
  std::size_t deleted_point_count = 0;
};

/**
 * Wall-clock observations associated with one eligible frame.
 *
 * These values never affect numerical decisions and are not fixture equality
 * fields. A stage not reached remains zero.
 */
struct FrameTimingStatistics {
  // Frontend preprocessing duration for this measurement group.
  double preprocessing_seconds = 0.0;
  // IMU, local-map update, and scan downsampling duration.
  double imu_and_downsample_seconds = 0.0;
  // Matching duration through effective-point compression.
  double matching_seconds = 0.0;
  // Jacobian construction duration after matching.
  double jacobian_construction_seconds = 0.0;
  // IKFoM solve-only duration.
  double filter_solve_seconds = 0.0;
  // Complete iterated measurement-update duration.
  double measurement_update_seconds = 0.0;
  // Downsampling through pre-map-commit duration.
  double pre_map_commit_seconds = 0.0;
  // Incremental map insertion duration.
  double map_incremental_seconds = 0.0;
  // Local-map box-deletion duration.
  double map_delete_seconds = 0.0;
  // Total measured processing duration.
  double total_seconds = 0.0;
};

/**
 * Immutable content of one normal asynchronous mapping result.
 *
 * A result exists only after successful map commit. Disabled point products
 * are empty views and have no backing allocation in the result pool.
 */
struct FrameResult {
  // Monotonic estimation-session identifier.
  std::uint64_t session_id = 0;
  // Frontend epoch that formed this group.
  std::uint64_t epoch_id = 0;
  // LiDAR source-clock interval in seconds.
  double lidar_begin_time_seconds = 0.0;
  double lidar_end_time_seconds = 0.0;
  // Begin time relative to this session's first ready LiDAR-group anchor.
  double session_relative_lidar_begin_time_seconds = 0.0;
  // Copied state before and after the successful IEKF update.
  StateSnapshot pre_update_state;
  StateSnapshot post_update_state;
  // Current-frame ROS-compatible 6x6 covariance in row-major order.
  std::array<double, 36> current_odometry_covariance{};
  // Five independently requested, immutable point products.
  PointCloudView undistorted_lidar;
  PointCloudView downsampled_lidar;
  PointCloudView undistorted_world;
  PointCloudView downsampled_world;
  PointCloudView undistorted_imu_body;
  // Exact counters and non-numerical timing observations.
  FrameStatistics statistics;
  FrameTimingStatistics timings;
};

/**
 * Cause of replacing an anchored estimation session with a cold session.
 */
enum class SessionInterruptionReason {
  kLidarRawTimeRollback,
  kImuRawTimeRollback,
  kImuRawTimeGap,
  kLidarCapacity,
  kImuCapacity,
  kLidarEviction,
  kSelfSyncEstablished,
  kInputRejected,
  kExternalInputLoss,
};

/**
 * Closed terminal-fault reasons retained by CoreState and TerminalFault.
 */
enum class TerminalFaultReason {
  kInvalidInput,
  kImuProcessing,
  kPropagationProof,
  kSourcePointCapacity,
  kMapCommit,
  kInternalInvariant,
  kResultCallbackException,
  kEventCallbackException,
  kMapCapacity,
};

/**
 * Announces the committed identity of a newly running cold session.
 */
struct SessionStarted {
  // Committed monotonically increasing session identifier.
  std::uint64_t session_id = 0;
};

/**
 * Announces an atomic old-to-new cold-session replacement.
 */
struct SessionInterrupted {
  // Replaced and newly committed session identifiers.
  std::uint64_t old_session_id = 0;
  std::uint64_t new_session_id = 0;
  // Continuity condition that required replacement.
  SessionInterruptionReason reason =
      SessionInterruptionReason::kExternalInputLoss;
};

/**
 * Announces the one-time completion of IMU initialization in a session.
 */
struct ImuInitializationCompleted {
  // Session whose initialization was committed.
  std::uint64_t session_id = 0;
  // End time of the group that committed initialization.
  double lidar_end_time_seconds = 0.0;
};

/**
 * Announces the terminal reason for the current or last session.
 */
struct TerminalFault {
  // Session affected by the terminal fault.
  std::uint64_t session_id = 0;
  // Closed reason; the callback is attempted at most once.
  TerminalFaultReason reason = TerminalFaultReason::kInternalInvariant;
};

/**
 * Closed ordered control-event set; this is not an extensible event bus.
 */
using ControlEvent = std::variant<
    SessionStarted,
    SessionInterrupted,
    ImuInitializationCompleted,
    TerminalFault>;

namespace detail {
class ResultPool;
class ResultPoolControlBlock;
}  // namespace detail

/**
 * Move-only const ownership of one fixed result-pool slot.
 *
 * Destruction returns the slot even after the producing FastLioCore has been
 * destroyed. Moving transfers the sole lease. An empty lease provides no
 * result; dereference operators require a nonempty lease.
 */
class FAST_LIO_CORE_API FrameResultLease {
 public:
  // Constructs an empty lease suitable for later move assignment.
  FrameResultLease() noexcept;
  // Returns an owned slot to its pool control block.
  ~FrameResultLease();

  // Transfers sole ownership from another lease.
  FrameResultLease(FrameResultLease&& other) noexcept;
  // Returns any current slot, then transfers sole ownership.
  FrameResultLease& operator=(FrameResultLease&& other) noexcept;

  // A result-pool slot has exactly one owner and cannot be copied.
  FrameResultLease(const FrameResultLease&) = delete;
  // Copy assignment cannot duplicate fixed-pool ownership.
  FrameResultLease& operator=(const FrameResultLease&) = delete;

  // Returns true exactly when this lease owns a result.
  explicit operator bool() const noexcept;
  // Returns the immutable result, or null for an empty lease.
  const FrameResult* get() const noexcept;
  // Returns the immutable result; this lease must be nonempty.
  const FrameResult& operator*() const noexcept;
  // Returns immutable member access; this lease must be nonempty.
  const FrameResult* operator->() const noexcept;

 private:
  std::shared_ptr<detail::ResultPoolControlBlock> control_;
  std::size_t slot_ = static_cast<std::size_t>(-1);

  friend class detail::ResultPool;
};

}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_CORE_FAST_LIO_RESULT_HPP
