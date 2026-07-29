#ifndef FAST_LIO_CORE_IMU_PROCESSOR_HPP
#define FAST_LIO_CORE_IMU_PROCESSOR_HPP

#include <Eigen/Core>

#include <array>
#include <optional>
#include <vector>

#include "fast_lio/core/measurement_group.hpp"
#include "use-ikfom.hpp"

namespace fast_lio {
namespace core {

class ImuProcessorInitializationTestAccess;
class ImuProcessorStorageTestAccess;
class ImuProcessorFaultTestAccess;

/**
 * ROS-independent types and owner boundary for internal IMU processing.
 *
 * Public interface within the build tree:
 * - ImuProcessor owns initialization and propagation state.
 * - process() accepts one exclusive frontend MeasurementGroup by const view,
 *   mutates the caller-owned IKFoM filter only for that call, and writes one
 *   caller-owned point cloud only on the propagation path.
 * - process() returns initializing, propagated-to-end, or fault; only a
 *   propagated result carries the verified LiDAR end time.
 * - ImuPose is the processor-private row-major pose record used while
 *   compensating one LiDAR frame.
 *
 * Example:
 *   ImuProcessor processor;
 *   processor.setExtrinsic(translation, rotation);
 *   const ImuProcessResult result =
 *       processor.process(group, filter, output);
 *
 * This header is internal and is not installed. The processor must not access
 * frontend queues, retain an EKF reference, include ROS/Livox types, open
 * runtime paths, or expose mutable internal storage. Runtime reset/recovery
 * entry points are deliberately absent.
 */

// Point type consumed and produced by the internal IMU processor.
using ImuPoint = MeasurementGroup::Point;
// Point-cloud type consumed and produced by the internal IMU processor.
using ImuPointCloud = MeasurementGroup::PointCloud;
// IKFoM filter type borrowed by one processor call.
using ImuFilter =
    esekfom::esekf<state_ikfom, 12, input_ikfom>;

/**
 * One integrated IMU pose used only during a frame's backward compensation.
 *
 * offset_time_seconds is relative to the LiDAR frame start. Acceleration,
 * velocity, and position are in the global frame; angular velocity is in the
 * IMU body frame. rotation_row_major stores the global-from-IMU rotation.
 */
struct ImuPose {
  double offset_time_seconds;
  std::array<double, 3> acceleration;
  std::array<double, 3> angular_velocity;
  std::array<double, 3> velocity;
  std::array<double, 3> position;
  std::array<double, 9> rotation_row_major;
};

// Copies Eigen pose components into the fixed, row-major internal pose record.
inline ImuPose makeImuPose(
    double offset_time_seconds,
    const Eigen::Vector3d& acceleration,
    const Eigen::Vector3d& angular_velocity,
    const Eigen::Vector3d& velocity,
    const Eigen::Vector3d& position,
    const Eigen::Matrix3d& rotation) {
  ImuPose pose{};
  pose.offset_time_seconds = offset_time_seconds;
  for (int index = 0; index < 3; ++index) {
    pose.acceleration[static_cast<std::size_t>(index)] =
        acceleration(index);
    pose.angular_velocity[static_cast<std::size_t>(index)] =
        angular_velocity(index);
    pose.velocity[static_cast<std::size_t>(index)] = velocity(index);
    pose.position[static_cast<std::size_t>(index)] = position(index);
    for (int column = 0; column < 3; ++column) {
      pose.rotation_row_major[
          static_cast<std::size_t>(index * 3 + column)] =
          rotation(index, column);
    }
  }
  return pose;
}

// Three mutually exclusive outcomes for one internal IMU processor call.
enum class ImuProcessStatus {
  kInitializing,
  kPropagatedToEnd,
  kFault,
};

/**
 * Minimal result returned for one measurement group.
 *
 * processed_end_time_seconds is present only for kPropagatedToEnd and equals
 * the input LiDAR end time. Initialization and fault results carry no
 * boundary sample, resume anchor, or completion timestamp.
 */
struct ImuProcessResult {
  // State-machine outcome for this group.
  ImuProcessStatus status = ImuProcessStatus::kFault;
  // Immediate proof that propagation reached the current LiDAR end time.
  std::optional<double> processed_end_time_seconds;
  // True only on the initializing call that commits the completed candidate.
  bool initialization_completed = false;
};

/**
 * Owns the ROS-free internal IMU implementation before node integration.
 *
 * Task 4.2 establishes deterministic process-first initialization, atomic
 * candidate validation, explicit previous-IMU/end-time validity, and the
 * three-state result. Task 4.3 validates adjacent-IMU prediction, exact
 * frame-end propagation, stable point ordering, and backward compensation.
 */
class ImuProcessor {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  // Constructs the mechanically migrated legacy state with deterministic data.
  ImuProcessor();
  // Releases processor-owned pose, output, and integration scratch.
  ~ImuProcessor();

  // A processor has one state owner and cannot be copied.
  ImuProcessor(const ImuProcessor&) = delete;
  // Processor state cannot be reassigned across owners.
  ImuProcessor& operator=(const ImuProcessor&) = delete;

  // Sets LiDAR-to-IMU translation and rotation used by initialization.
  void setExtrinsic(
      const Eigen::Vector3d& translation,
      const Eigen::Matrix3d& rotation);
  // Sets LiDAR-to-IMU translation with identity rotation.
  void setExtrinsic(const Eigen::Vector3d& translation);
  // Sets LiDAR-to-IMU transform from one homogeneous matrix.
  void setExtrinsic(const Eigen::Matrix4d& transform);
  // Records the process-first LiDAR reference time supplied by the coordinator.
  void setFirstLidarTime(double timestamp_seconds);
  // Stores gyroscope covariance; process() rejects invalid values atomically.
  void setGyroscopeCovariance(const Eigen::Vector3d& covariance);
  // Stores accelerometer covariance; process() rejects invalid values atomically.
  void setAccelerometerCovariance(const Eigen::Vector3d& covariance);
  // Stores gyro-bias covariance; process() rejects invalid values atomically.
  void setGyroscopeBiasCovariance(const Eigen::Vector3d& covariance);
  // Stores accel-bias covariance; process() rejects invalid values atomically.
  void setAccelerometerBiasCovariance(const Eigen::Vector3d& covariance);

  // Initializes, propagates to the group end, or rejects the group as a fault.
  ImuProcessResult process(
      const MeasurementGroup& measurement,
      ImuFilter& filter,
      ImuPointCloud& output);

 private:
  friend class ImuProcessorInitializationTestAccess;
  friend class ImuProcessorStorageTestAccess;
  friend class ImuProcessorFaultTestAccess;

  // Checks input, configuration, owned state, and caller EKF before mutation.
  bool canProcess(
      const MeasurementGroup& measurement,
      const ImuFilter& filter) const;
  // Computes and atomically commits one valid initialization candidate.
  bool initialize(
      const MeasurementGroup& measurement,
      ImuFilter& filter);
  // Checks corrected-time order and proves at least one legal IMU interval.
  bool canPropagate(const MeasurementGroup& measurement) const;
  // Runs old prediction/compensation math in candidates and commits on success.
  bool propagateAndUndistort(
      const MeasurementGroup& measurement,
      ImuFilter& filter,
      ImuPointCloud& output);

  Eigen::Matrix<double, 12, 12> process_noise_;
  Eigen::Vector3d accelerometer_covariance_;
  Eigen::Vector3d gyroscope_covariance_;
  Eigen::Vector3d configured_accelerometer_covariance_;
  Eigen::Vector3d configured_gyroscope_covariance_;
  Eigen::Vector3d gyroscope_bias_covariance_;
  Eigen::Vector3d accelerometer_bias_covariance_;
  std::optional<GroupedImuSample> last_imu_;
  std::vector<ImuPose> imu_poses_;
  ImuPointCloud output_scratch_;
  Eigen::Matrix3d lidar_rotation_wrt_imu_;
  Eigen::Vector3d lidar_translation_wrt_imu_;
  Eigen::Vector3d mean_acceleration_;
  Eigen::Vector3d mean_angular_velocity_;
  Eigen::Vector3d last_angular_velocity_;
  Eigen::Vector3d last_scaled_acceleration_;
  double first_lidar_time_seconds_;
  std::optional<double> last_lidar_end_time_seconds_;
  int initialization_sample_count_;
  bool needs_initialization_;
};

}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_CORE_IMU_PROCESSOR_HPP
