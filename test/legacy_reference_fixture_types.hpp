#ifndef FAST_LIO_TEST_LEGACY_REFERENCE_FIXTURE_TYPES_HPP
#define FAST_LIO_TEST_LEGACY_REFERENCE_FIXTURE_TYPES_HPP

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

/**
 * Test-only value types shared by the phase-two legacy reference runner.
 *
 * Public interface: the types describe protocol configuration, callback input,
 * legacy synchronization observations, EKF snapshots, and PCL point-cloud
 * snapshots without exposing ROS, PCL, IKFoM, or legacy globals. Logical epoch
 * fields belong to the test coordinator and do not model a missing old global.
 *
 * Usage example:
 *   LegacyRawImuSample sample;
 *   sample.timestamp_seconds = 1.0;
 *
 * Boundaries: these records are generation evidence for legacy-equivalence
 * fixtures only. Production code must not include this header, depend on its
 * schemas, or use its snapshots as mutable access to the legacy implementation.
 */
namespace fast_lio {
namespace test {

constexpr std::size_t kLegacyStateCovarianceDimension = 23;
constexpr std::size_t kLegacyProcessNoiseDimension = 12;

/**
 * One raw Livox Mid-360 point accepted by the real ROS callback.
 *
 * Units match livox_ros_driver::CustomPoint: metres and nanoseconds.
 */
struct LegacyRawMid360Point {
  float x = 0.0F;
  float y = 0.0F;
  float z = 0.0F;
  std::uint8_t reflectivity = 0;
  std::uint8_t tag = 0;
  std::uint8_t line = 0;
  std::uint32_t offset_time_ns = 0;
};

/**
 * One raw IMU sample accepted by the real ROS callback.
 *
 * The timestamp is seconds in the source clock. Acceleration and angular
 * velocity preserve the three ROS message components supplied by the fixture.
 */
struct LegacyRawImuSample {
  double timestamp_seconds = 0.0;
  std::array<double, 3> linear_acceleration{};
  std::array<double, 3> angular_velocity{};
};

/**
 * Test-only post-preprocessing PCL metadata and normal-field override.
 *
 * The override has no x/y/z, intensity, curvature, or point-count mutation
 * interface. It exists only to make legacy fixture preservation checks
 * discriminating after the real Mid-360 preprocessing callback has run.
 */
struct LegacyPointCloudOverride {
  std::uint32_t header_sequence = 0;
  std::uint64_t header_stamp = 0;
  std::string header_frame_id;
  std::uint32_t width = 0;
  std::uint32_t height = 0;
  bool is_dense = false;
  std::array<float, 4> sensor_origin{};
  std::array<float, 4> sensor_orientation_xyzw{};
  std::vector<std::array<float, 3>> point_normals;
};

/**
 * One corrected IMU sample copied from a legacy queue or measurement group.
 *
 * Only fields defined by the fixture input are included; default ROS
 * orientation and covariance fields do not participate in IMU processing.
 */
struct LegacyImuObservation {
  double timestamp_seconds = 0.0;
  std::array<double, 3> linear_acceleration{};
  std::array<double, 3> angular_velocity{};
};

/**
 * All semantic fields of one pcl::PointXYZINormal value.
 *
 * Padding and Eigen alignment storage are intentionally excluded.
 */
struct LegacyPointObservation {
  float x = 0.0F;
  float y = 0.0F;
  float z = 0.0F;
  float intensity = 0.0F;
  float normal_x = 0.0F;
  float normal_y = 0.0F;
  float normal_z = 0.0F;
  float curvature = 0.0F;
};

/**
 * Complete semantic and metadata snapshot of one PCL point cloud.
 *
 * Matrix and quaternion components use fixed x/y/z/w or row-independent
 * component order documented by their field names.
 */
struct LegacyPointCloudObservation {
  std::uint32_t header_sequence = 0;
  std::uint64_t header_stamp = 0;
  std::string header_frame_id;
  std::uint32_t width = 0;
  std::uint32_t height = 0;
  bool is_dense = false;
  std::array<float, 4> sensor_origin{};
  std::array<float, 4> sensor_orientation_xyzw{};
  std::vector<LegacyPointObservation> points;
};

/**
 * Test-only observation of one real legacy sync_packages() call.
 *
 * Contract:
 * - ready means the observation is a produced group.
 * - lidar_selected means the call selected a LiDAR, including a pending
 *   not-ready frame waiting for IMU coverage.
 * - A not-ready observation never reports stale IMU entries retained in the
 *   legacy MeasureGroup object from an earlier successful call.
 * - Compatibility vectors are retained for the task 1.1 characterization.
 */
struct LegacyMeasurementObservation {
  bool ready = false;
  bool lidar_selected = false;
  double lidar_begin_time = 0.0;
  double lidar_end_time = 0.0;
  std::vector<double> imu_times;
  std::vector<float> point_offsets_ms;
  std::vector<LegacyImuObservation> imu_samples;
  LegacyPointCloudObservation lidar;
};

/**
 * One complete queued LiDAR entry copied from the legacy frontend.
 */
struct LegacyQueuedLidarObservation {
  double begin_time_seconds = 0.0;
  LegacyPointCloudObservation cloud;
};

/**
 * Test-only snapshot of all legacy input and synchronization state used here.
 *
 * The snapshot is read-only and is not a proposed frontend API. Queued clouds
 * and IMU samples are copied in queue order. pending_lidar is populated only
 * while the legacy sync function has selected a frame awaiting IMU coverage.
 */
struct LegacyFrontendState {
  // Test-local logical epoch; the old production globals have no epoch field.
  std::uint64_t epoch_id = 0;
  bool lidar_pending = false;
  bool self_sync_enabled = false;
  bool self_sync_established = false;
  double fixed_lidar_to_imu_offset = 0.0;
  double self_sync_offset = 0.0;
  double last_lidar_time = 0.0;
  double last_corrected_imu_time = -1.0;
  double lidar_mean_scan_time = 0.0;
  double pending_lidar_end_time = 0.0;
  int scan_statistics_count = 0;
  int lidar_callback_count = 0;
  int imu_callback_count = 0;
  std::vector<double> lidar_queue_times;
  std::vector<double> imu_queue_times;
  std::vector<LegacyQueuedLidarObservation> lidar_queue;
  std::vector<LegacyImuObservation> imu_queue;
  LegacyPointCloudObservation pending_lidar;
};

/**
 * Test-only observation of the legacy point-time std::sort call.
 *
 * Equal-key identity order is diagnostic output only. Tests may verify key
 * ordering and identity preservation, but must not treat equal_identity_order
 * as a compatibility oracle.
 */
struct LegacySortObservation {
  bool equal_less_forward = false;
  bool equal_less_reverse = false;
  std::vector<float> sorted_offsets_ms;
  std::vector<int> equal_identity_order;
};

/**
 * Configuration of the real Mid-360 preprocessing callback path.
 */
struct LegacyPreprocessConfiguration {
  bool feature_enabled = false;
  int scan_lines = 4;
  double blind_metres = 0.5;
  int point_filter_num = 1;
};

/**
 * D2 capacity values carried by the implementation-independent protocol.
 *
 * The unbounded legacy globals do not consume these values; the runner checks
 * that the manifest records the confirmed positive policy values.
 */
struct LegacyCapacityConfiguration {
  std::size_t lidar_frames_including_pending = 20;
  std::size_t points_per_frame = 80000;
  std::size_t total_points_including_pending = 400000;
  std::size_t imu_samples = 1000;
};

/**
 * Four three-axis noise vectors passed through the old public setters.
 */
struct LegacyImuNoiseConfiguration {
  std::array<double, 3> gyroscope{};
  std::array<double, 3> accelerometer{};
  std::array<double, 3> gyroscope_bias{};
  std::array<double, 3> accelerometer_bias{};
};

/**
 * Complete initial IKFoM state expressed without quaternion sign ambiguity.
 *
 * Both rotations are row-major 3x3 matrices. Gravity is the three-dimensional
 * S2 direction value used to construct the manifold state.
 */
struct LegacyInitialState {
  std::array<double, 3> position{};
  std::array<double, 9> rotation_row_major{};
  std::array<double, 9> extrinsic_rotation_row_major{};
  std::array<double, 3> extrinsic_translation{};
  std::array<double, 3> velocity{};
  std::array<double, 3> gyroscope_bias{};
  std::array<double, 3> accelerometer_bias{};
  std::array<double, 3> gravity{};
};

/**
 * Logical initial legacy frontend state accepted by the protocol.
 *
 * Queue counts and callback counts must be zero. Scan duration statistics may
 * be nonzero to exercise the three legacy LiDAR-end branches.
 */
struct LegacyInitialFrontendState {
  bool lidar_pending = false;
  bool self_sync_established = false;
  double self_sync_offset_seconds = 0.0;
  bool last_lidar_time_valid = false;
  double last_lidar_time_seconds = 0.0;
  bool last_corrected_imu_time_valid = false;
  double last_corrected_imu_time_seconds = 0.0;
  double lidar_mean_scan_time_seconds = 0.0;
  int scan_statistics_count = 0;
  std::uint64_t epoch = 0;
  std::size_t queued_frame_count = 0;
  std::size_t queued_point_count = 0;
  std::size_t queued_imu_count = 0;
  int lidar_callback_count = 0;
  int imu_callback_count = 0;
};

/**
 * Logical initial processor state required of a newly constructed object.
 */
struct LegacyInitialProcessorState {
  bool fresh_instance = true;
  bool needs_initialization = true;
  int initialization_iteration = 1;
  std::array<double, 3> mean_acceleration{{0.0, 0.0, -1.0}};
  std::array<double, 3> mean_angular_velocity{};
  std::array<double, 3> last_angular_velocity{};
  std::array<double, 3> last_scaled_acceleration{};
  bool previous_imu_valid = false;
  bool previous_lidar_end_valid = false;
  std::size_t pose_count = 0;
  bool first_lidar_time_valid = false;
  double first_lidar_time_seconds = 0.0;
};

/**
 * Initial state of the test-local production first-scan coordinator.
 */
struct LegacyInitialCoordinatorState {
  bool first_scan = true;
  bool first_lidar_time_valid = false;
  double first_lidar_time_seconds = 0.0;
  std::size_t processor_call_count = 0;
  bool processor_received_group = false;
  bool fault_latched = false;
};

/**
 * All configuration needed to construct one fresh legacy reference runtime.
 */
struct LegacyReferenceConfiguration {
  LegacyPreprocessConfiguration preprocess;
  bool self_sync_enabled = false;
  double fixed_lidar_to_imu_offset_seconds = 0.0;
  LegacyCapacityConfiguration capacity;
  LegacyImuNoiseConfiguration imu_noise;
  std::array<double, 3> extrinsic_translation{};
  std::array<double, 9> extrinsic_rotation_row_major{};
  std::array<double, kLegacyProcessNoiseDimension> process_noise_diagonal{};
  LegacyInitialState initial_state;
  std::array<double, kLegacyStateCovarianceDimension>
      initial_covariance_diagonal{};
  LegacyInitialFrontendState initial_frontend;
  LegacyInitialProcessorState initial_processor;
  LegacyInitialCoordinatorState initial_coordinator;
};

/**
 * The only observable coordinator actions attributed to the void legacy API.
 */
enum class LegacyCoordinatorAction {
  kNotReady,
  kFirstScanContinue,
  kProcessorCalled,
};

/**
 * Complete filter state and covariance snapshot after a runner action.
 *
 * Rotations and covariance are row-major. The state order is explicit in the
 * named fields, avoiding dependence on generated manifold storage layout.
 */
struct LegacyFilterObservation {
  std::array<double, 3> position{};
  std::array<double, 9> rotation_row_major{};
  std::array<double, 9> extrinsic_rotation_row_major{};
  std::array<double, 3> extrinsic_translation{};
  std::array<double, 3> velocity{};
  std::array<double, 3> gyroscope_bias{};
  std::array<double, 3> accelerometer_bias{};
  std::array<double, 3> gravity{};
  std::array<
      double,
      kLegacyStateCovarianceDimension *
          kLegacyStateCovarianceDimension> covariance_row_major{};
};

/**
 * Snapshot of the test-local first-scan coordinator.
 */
struct LegacyCoordinatorObservation {
  bool first_scan = true;
  bool first_lidar_time_valid = false;
  double first_lidar_time_seconds = 0.0;
  std::size_t processor_call_count = 0;
  bool processor_received_group = false;
  bool fault_latched = false;
};

/**
 * Observation returned for one explicit protocol event_sync record.
 *
 * legacy_output_written is a deliberately narrow observable: the runner
 * clears its test-owned output cloud immediately before a processor call, and
 * the value is true exactly when that call leaves a nonempty output. It is not
 * a fabricated ImuProcessor result state or processed-end timestamp.
 */
struct LegacyReferenceActionObservation {
  LegacyCoordinatorAction expected_action =
      LegacyCoordinatorAction::kNotReady;
  LegacyCoordinatorAction actual_action =
      LegacyCoordinatorAction::kNotReady;
  bool expected_output_written = false;
  // Test-local event/group epoch derived from the protocol startup state.
  std::uint64_t event_epoch_id = 0;
  bool group_epoch_valid = false;
  std::uint64_t group_epoch_id = 0;
  bool processor_called = false;
  bool legacy_output_written = false;
  std::int64_t processor_call_index = -1;
  LegacyCoordinatorObservation coordinator_before;
  LegacyCoordinatorObservation coordinator_after;
  LegacyMeasurementObservation measurement;
  LegacyFrontendState frontend_after;
  LegacyFilterObservation filter_after;
  LegacyPointCloudObservation processor_output;
};

}  // namespace test
}  // namespace fast_lio

#endif  // FAST_LIO_TEST_LEGACY_REFERENCE_FIXTURE_TYPES_HPP
