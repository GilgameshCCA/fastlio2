#include "imu_processor_test_support.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <utility>

namespace fast_lio {
namespace test_support {

// Stops the current IMU test with one precise diagnostic.
void require(bool condition, const std::string& message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

// Compares one finite scalar using the initialization tolerance.
void requireNear(
    double actual,
    double expected,
    const std::string& message) {
  require(
      std::isfinite(actual) &&
          std::abs(actual - expected) <= kTolerance,
      message);
}

// Initializes the IKFoM process callbacks without a measurement callback.
void initializeFilter(core::ImuFilter& filter) {
  double limits[23];
  std::fill(std::begin(limits), std::end(limits), 0.001);
  filter.init_dyn_runtime_share(
      get_f, df_dx, df_dw, 4, limits);
}

// Initializes a recognizable state and full covariance for atomicity checks.
void initializeDistinctFilter(core::ImuFilter& filter) {
  initializeFilter(filter);
  state_ikfom state = filter.get_x();
  Eigen::Matrix3d body_rotation;
  body_rotation <<
      0.0, -1.0, 0.0,
      1.0, 0.0, 0.0,
      0.0, 0.0, 1.0;
  Eigen::Matrix3d extrinsic_rotation;
  extrinsic_rotation <<
      1.0, 0.0, 0.0,
      0.0, 0.0, -1.0,
      0.0, 1.0, 0.0;
  state.pos = Eigen::Vector3d(1.0, 2.0, 3.0);
  state.rot = body_rotation;
  state.offset_R_L_I = extrinsic_rotation;
  state.offset_T_L_I = Eigen::Vector3d(4.0, 5.0, 6.0);
  state.vel = Eigen::Vector3d(7.0, 8.0, 9.0);
  state.bg = Eigen::Vector3d(0.1, 0.2, 0.3);
  state.ba = Eigen::Vector3d(0.4, 0.5, 0.6);
  state.grav = S2(Eigen::Vector3d(1.0, 2.0, -9.5));
  filter.change_x(state);

  core::ImuFilter::cov covariance = filter.get_P();
  for (int row = 0; row < covariance.rows(); ++row) {
    for (int column = 0; column < covariance.cols(); ++column) {
      covariance(row, column) =
          static_cast<double>(row * covariance.cols() + column + 1) *
          1.0e-6;
    }
  }
  filter.change_P(covariance);
}

// Builds one value-semantic grouped IMU sample.
core::GroupedImuSample makeImu(
    double timestamp_seconds,
    const std::array<double, 3>& acceleration,
    const std::array<double, 3>& angular_velocity) {
  return core::GroupedImuSample{
      {timestamp_seconds, acceleration, angular_velocity},
      timestamp_seconds};
}

// Builds one exclusive measurement group, optionally with a null cloud.
core::MeasurementGroup makeGroup(
    double begin_time_seconds,
    double end_time_seconds,
    std::vector<core::GroupedImuSample> imu_samples,
    bool has_cloud) {
  std::unique_ptr<core::MeasurementGroup::PointCloud> cloud;
  if (has_cloud) {
    cloud =
        std::make_unique<core::MeasurementGroup::PointCloud>();
  }
  return core::MeasurementGroup{
      0,
      begin_time_seconds,
      end_time_seconds,
      std::move(cloud),
      std::move(imu_samples)};
}

// Writes one recognizable point and metadata set to caller output.
void setOutputSentinel(core::ImuPointCloud& output) {
  output.clear();
  core::MeasurementGroup::Point point{};
  point.x = 42.0F;
  point.y = -7.0F;
  point.z = 3.0F;
  point.intensity = 11.0F;
  point.normal_x = 0.1F;
  point.normal_y = -0.2F;
  point.normal_z = 0.3F;
  point.curvature = 5.0F;
  output.push_back(point);
  output.header.seq = 77;
  output.header.stamp = 424242;
  output.header.frame_id = "imu_initialization_sentinel";
  output.width = 1;
  output.height = 1;
  output.is_dense = false;
  output.sensor_origin_ =
      Eigen::Vector4f(0.5F, -0.25F, 1.25F, 1.0F);
  output.sensor_orientation_ =
      Eigen::Quaternionf(0.5F, 0.1F, -0.2F, 0.3F);
}

// Verifies that initialization or a fault did not touch caller output.
void requireOutputSentinel(
    const core::ImuPointCloud& output,
    const std::string& message) {
  require(output.size() == 1, message + " size");
  require(
      output.front().x == 42.0F &&
          output.front().y == -7.0F &&
          output.front().z == 3.0F &&
          output.front().intensity == 11.0F &&
          output.front().normal_x == 0.1F &&
          output.front().normal_y == -0.2F &&
          output.front().normal_z == 0.3F &&
          output.front().curvature == 5.0F,
      message + " fields");
  require(
      output.header.seq == 77 &&
          output.header.stamp == 424242 &&
          output.header.frame_id ==
              "imu_initialization_sentinel" &&
          output.width == 1 &&
          output.height == 1 &&
          !output.is_dense,
      message + " metadata");
  require(
      output.sensor_origin_.isApprox(
          Eigen::Vector4f(0.5F, -0.25F, 1.25F, 1.0F), 0.0F) &&
          output.sensor_orientation_.coeffs().isApprox(
              Eigen::Quaternionf(
                  0.5F, 0.1F, -0.2F, 0.3F).coeffs(),
              0.0F),
      message + " sensor pose");
}

// Verifies one processor result and its optional completion timestamp.
void requireResult(
    const core::ImuProcessResult& result,
    core::ImuProcessStatus expected_status,
    std::optional<double> expected_end_time,
    const std::string& message,
    bool expected_initialization_completed) {
  require(result.status == expected_status, message + " status");
  require(
      result.initialization_completed ==
          expected_initialization_completed,
      message + " initialization completion");
  require(
      result.processed_end_time_seconds.has_value() ==
          expected_end_time.has_value(),
      message + " end-time presence");
  if (expected_end_time.has_value()) {
    require(
        *result.processed_end_time_seconds == *expected_end_time,
        message + " end time");
  }
}

// Compares every IKFoM state field and covariance entry.
void requireFiltersEqual(
    const core::ImuFilter& actual,
    const core::ImuFilter& expected,
    const std::string& message) {
  const state_ikfom actual_state = actual.get_x();
  const state_ikfom expected_state = expected.get_x();
  require(
      actual_state.rot.toRotationMatrix().isApprox(
          expected_state.rot.toRotationMatrix(), 0.0),
      message + " rotation");
  require(
      actual_state.offset_R_L_I.toRotationMatrix().isApprox(
          expected_state.offset_R_L_I.toRotationMatrix(), 0.0),
      message + " extrinsic rotation");
  for (int index = 0; index < 3; ++index) {
    require(
        actual_state.pos[index] == expected_state.pos[index] &&
            actual_state.offset_T_L_I[index] ==
                expected_state.offset_T_L_I[index] &&
            actual_state.vel[index] == expected_state.vel[index] &&
            actual_state.bg[index] == expected_state.bg[index] &&
            actual_state.ba[index] == expected_state.ba[index] &&
            actual_state.grav[index] == expected_state.grav[index],
        message + " vector field");
  }
  require(
      actual.get_P().isApprox(expected.get_P(), 0.0),
      message + " covariance");
}

// Returns one valid nontrivial first-initialization group.
core::MeasurementGroup makeGoldenInitializationGroup() {
  return makeGroup(
      10.0,
      10.1,
      {
          makeImu(
              10.04,
              {1.0, 2.0, -9.0},
              {1.0, -2.0, 3.0}),
          makeImu(
              10.05,
              {3.0, 4.0, -11.0},
              {3.0, -4.0, 5.0}),
      });
}

}  // namespace test_support
}  // namespace fast_lio
