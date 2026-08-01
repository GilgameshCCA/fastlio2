#include "mapping_engine.hpp"

#include "imu_processor_fixture_data.hpp"
#include "mapping_fixture_support.hpp"
#include "mapping_engine_test_access.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

using fast_lio::core::GroupedImuSample;
using fast_lio::core::MappingConfig;
using fast_lio::core::MappingEngine;
using fast_lio::core::MappingEngineSnapshot;
using fast_lio::core::MappingEngineTestAccess;
using fast_lio::core::MappingFaultReason;
using fast_lio::core::MappingLogicalStage;
using fast_lio::core::MappingOutputRequest;
using fast_lio::core::MappingProcessStatus;
using fast_lio::core::MappingResult;
using fast_lio::core::MeasurementGroup;
using fast_lio::core::kMaximumMappingSourcePoints;
using fast_lio::test_support::ImuFixtureProcessorCall;
using fast_lio::test_support::MappingFixture;
using fast_lio::test_support::loadImuProcessorFixture;
using fast_lio::test_support::mappingFixtureSize;
using fast_lio::test_support::requireMappingFixture;

// Restores the test working directory after loading adjacent phase-2 data.
class ScopedCurrentPath {
 public:
  // Switches to one fixture directory while retaining the caller path.
  explicit ScopedCurrentPath(
      const std::filesystem::path& fixture_directory)
      : original_(std::filesystem::current_path()) {
    std::filesystem::current_path(fixture_directory);
  }

  // Restores the exact path active before construction.
  ~ScopedCurrentPath() {
    std::filesystem::current_path(original_);
  }

  ScopedCurrentPath(const ScopedCurrentPath&) = delete;
  ScopedCurrentPath& operator=(const ScopedCurrentPath&) = delete;

 private:
  std::filesystem::path original_;
};

// Copies one immutable processor fixture call into an exclusive engine group.
MeasurementGroup fixtureGroup(
    const ImuFixtureProcessorCall& call) {
  return {
      call.epoch_id,
      call.lidar_begin_time_seconds,
      call.lidar_end_time_seconds,
      std::make_unique<MeasurementGroup::PointCloud>(
          call.input_cloud),
      call.imu_samples};
}

// Creates one finite stationary IMU value in the corrected LiDAR clock.
GroupedImuSample stationaryImu(double timestamp_seconds) {
  return {
      {
          timestamp_seconds,
          {0.0, 0.0, -9.81},
          {0.0, 0.0, 0.0}},
      timestamp_seconds};
}

// Creates up to nine z=1 points that survive the configured voxel filter.
MeasurementGroup::PointCloud planeCloud(
    std::size_t point_count) {
  MeasurementGroup::PointCloud cloud;
  cloud.points.reserve(9);
  for (int x = -1; x <= 1; ++x) {
    for (int y = -1; y <= 1; ++y) {
      MeasurementGroup::Point point;
      point.x = static_cast<float>(x);
      point.y = static_cast<float>(y);
      point.z = 1.0F;
      point.intensity =
          static_cast<float>((x + 1) * 3 + y + 2);
      point.normal_x = 0.0F;
      point.normal_y = 0.0F;
      point.normal_z = 0.0F;
      point.curvature =
          static_cast<float>(cloud.size() + 1);
      cloud.push_back(point);
    }
  }
  requireMappingFixture(
      point_count <= cloud.size(),
      "mapping process fixture requested too many plane points");
  cloud.resize(point_count);
  cloud.header.seq = 901;
  cloud.header.stamp = 123456789;
  cloud.header.frame_id = "engine_process_fixture";
  cloud.width = static_cast<std::uint32_t>(cloud.size());
  cloud.height = 1;
  cloud.is_dense = true;
  return cloud;
}

// Creates one legal post-initialization group with four ordered IMU samples.
MeasurementGroup mappingGroup(
    std::uint64_t epoch_id,
    double begin_time_seconds,
    std::size_t point_count = 9) {
  const double end_time_seconds =
      begin_time_seconds + 0.04;
  return {
      epoch_id,
      begin_time_seconds,
      end_time_seconds,
      std::make_unique<MeasurementGroup::PointCloud>(
          planeCloud(point_count)),
      {
          stationaryImu(begin_time_seconds + 0.005),
          stationaryImu(begin_time_seconds + 0.015),
          stationaryImu(begin_time_seconds + 0.025),
          stationaryImu(begin_time_seconds + 0.035)}};
}

// Returns one required named value from a frozen control-flow record.
std::string controlValue(
    const MappingFixture& fixture,
    const std::string& record_name,
    const std::string& field_name) {
  const auto& rows = fixture.expected(record_name);
  const auto found = std::find_if(
      rows.begin(),
      rows.end(),
      [&field_name](const auto& row) {
        return row.size() == 3 && row[1] == field_name;
      });
  requireMappingFixture(
      found != rows.end(),
      record_name + " is missing " + field_name);
  return (*found)[2];
}

// Compares map-build, measurement-update, and output gates with the oracle.
void requireControlFlow(
    const MappingFixture& fixture,
    const std::string& record_name,
    const MappingResult& result) {
  const bool map_built =
      result.status == MappingProcessStatus::kMapInitialized;
  const bool measurement_updated =
      result.status == MappingProcessStatus::kUpdated;
  requireMappingFixture(
      map_built ==
              (controlValue(
                   fixture, record_name, "map_build") == "1") &&
          measurement_updated ==
              (controlValue(
                   fixture,
                   record_name,
                   "measurement_update") == "1") &&
          result.output_eligible ==
              (controlValue(
                   fixture,
                   record_name,
                   "success_output") == "1"),
      record_name + " control-flow gates changed");
}

// Maps one result event to the frozen legacy logical-stage name.
std::string logicalStageName(MappingLogicalStage stage) {
  switch (stage) {
    case MappingLogicalStage::kPreUpdateLog:
      return "pre_update_log";
    case MappingLogicalStage::kMeasurementDiagnostics:
      return "iekf_measurement_diagnostics";
    case MappingLogicalStage::kCurrentOdometry:
      return "post_update_odometry_publish";
    case MappingLogicalStage::kMapCommit:
      return "map_incremental";
    case MappingLogicalStage::kPathCloudPcdStatistics:
      return "path_cloud_pcd_statistics";
  }
  throw std::runtime_error("unknown mapping logical stage");
}

// Compares every successful-frame event with the frozen legacy order.
void requireSuccessfulStageOrder(
    const MappingFixture& fixture,
    const MappingResult& result) {
  const auto& rows = fixture.expected("map_built_success");
  requireMappingFixture(
      rows.size() == result.logical_stage_count,
      "successful mapping logical-stage count changed");
  for (std::size_t index = 0; index < rows.size(); ++index) {
    requireMappingFixture(
        rows[index].size() == 4 &&
            rows[index][1] == "legacy_stage" &&
            mappingFixtureSize(
                rows[index][2],
                "map_built_success") == index &&
            rows[index][3] ==
                logicalStageName(result.logical_stages[index]),
        "successful mapping logical-stage order changed");
  }
}

// Replays all frozen point-count gates on an isolated mapping engine.
void verifyPointCountControlFlow(
    const MappingFixture& mapping_fixture,
    const fast_lio::test_support::ImuProcessorFixture& imu_fixture) {
  MappingConfig config;
  config.scan_voxel_leaf_size = 0.25;
  MappingEngine engine(config);
  const double first_lidar_time_seconds = 10.0;
  for (const ImuFixtureProcessorCall& call : imu_fixture.calls) {
    MeasurementGroup group = fixtureGroup(call);
    (void)engine.process(group, first_lidar_time_seconds);
  }

  MeasurementGroup below_five =
      mappingGroup(17, 10.16, 4);
  const MappingResult below_five_result =
      engine.process(
          below_five,
          first_lidar_time_seconds);
  requireMappingFixture(
      below_five_result.status ==
          MappingProcessStatus::kMapInitializationDeferred,
      "unbuilt map accepted fewer than five points");
  requireControlFlow(
      mapping_fixture,
      "map_unbuilt_below_five",
      below_five_result);

  MeasurementGroup equal_five =
      mappingGroup(17, 10.20, 5);
  const MappingResult equal_five_result =
      engine.process(
          equal_five,
          first_lidar_time_seconds);
  requireMappingFixture(
      equal_five_result.status ==
          MappingProcessStatus::kMapInitializationDeferred,
      "unbuilt map accepted exactly five points");
  requireControlFlow(
      mapping_fixture,
      "map_unbuilt_equal_five",
      equal_five_result);

  MeasurementGroup initialize_map =
      mappingGroup(17, 10.24);
  const MappingResult initialized =
      engine.process(
          initialize_map,
          first_lidar_time_seconds);
  requireMappingFixture(
      initialized.status == MappingProcessStatus::kMapInitialized,
      "isolated control-flow map did not initialize");
  requireControlFlow(
      mapping_fixture,
      "map_unbuilt_build",
      initialized);

  MeasurementGroup built_below_five =
      mappingGroup(17, 10.28, 4);
  const MappingResult built_below_five_result =
      engine.process(
          built_below_five,
          first_lidar_time_seconds);
  requireMappingFixture(
      built_below_five_result.status ==
          MappingProcessStatus::kTooFewPoints,
      "built map ran measurement update below five points");
  requireControlFlow(
      mapping_fixture,
      "map_built_below_five",
      built_below_five_result);
}

// Compares every copied engine field needed by preflight strong guarantee.
bool snapshotsEqual(
    const MappingEngineSnapshot& left,
    const MappingEngineSnapshot& right) {
  return
      left.state.position == right.state.position &&
      left.state.rotation == right.state.rotation &&
      left.state.orientation_quaternion ==
          right.state.orientation_quaternion &&
      left.state.extrinsic_rotation ==
          right.state.extrinsic_rotation &&
      left.state.extrinsic_orientation_quaternion ==
          right.state.extrinsic_orientation_quaternion &&
      left.state.extrinsic_translation ==
          right.state.extrinsic_translation &&
      left.state.velocity == right.state.velocity &&
      left.state.gyroscope_bias ==
          right.state.gyroscope_bias &&
      left.state.accelerometer_bias ==
          right.state.accelerometer_bias &&
      left.state.gravity == right.state.gravity &&
      left.state.covariance == right.state.covariance &&
      left.map_initialized == right.map_initialized &&
      left.map_total_point_count ==
          right.map_total_point_count &&
      left.map_valid_point_count ==
          right.map_valid_point_count &&
      left.world_point_capacity ==
          right.world_point_capacity &&
      left.neighbor_capacity ==
          right.neighbor_capacity &&
      left.normal_capacity ==
          right.normal_capacity &&
      left.effective_point_capacity ==
          right.effective_point_capacity &&
      left.undistorted_world_transform_count ==
          right.undistorted_world_transform_count &&
      left.undistorted_imu_body_transform_count ==
          right.undistorted_imu_body_transform_count;
}

// Reports whether every state/covariance scalar is finite.
bool snapshotIsFinite(const MappingEngineSnapshot& snapshot) {
  const auto finite = [](const auto& values) {
    return std::all_of(
        values.begin(),
        values.end(),
        [](double value) { return std::isfinite(value); });
  };
  return finite(snapshot.state.position) &&
      finite(snapshot.state.rotation) &&
      finite(snapshot.state.orientation_quaternion) &&
      finite(snapshot.state.extrinsic_rotation) &&
      finite(snapshot.state.extrinsic_orientation_quaternion) &&
      finite(snapshot.state.extrinsic_translation) &&
      finite(snapshot.state.velocity) &&
      finite(snapshot.state.gyroscope_bias) &&
      finite(snapshot.state.accelerometer_bias) &&
      finite(snapshot.state.gravity) &&
      finite(snapshot.state.covariance);
}

// Verifies source-capacity rejection before any owned state can change.
void verifyPreflightStrongGuarantee(
    const MappingFixture& fixture) {
  MappingEngine engine(MappingConfig{});
  const MappingEngineSnapshot before = engine.snapshot();
  auto cloud =
      std::make_unique<MeasurementGroup::PointCloud>();
  cloud->resize(kMaximumMappingSourcePoints + 1);
  MeasurementGroup oversized{
      44, 1.0, 1.1, std::move(cloud), {}};
  const MappingResult capacity_result =
      engine.process(oversized, 1.0);
  requireMappingFixture(
      capacity_result.status == MappingProcessStatus::kFault &&
          capacity_result.fault ==
              MappingFaultReason::kSourcePointCapacity &&
          !capacity_result.output_eligible &&
          !capacity_result.propagation.has_value(),
      "mapping engine did not reject oversized source atomically");
  requireMappingFixture(
      controlValue(
          fixture,
          "d3_precheck_fault",
          "state_unchanged") == "1" &&
          snapshotsEqual(before, engine.snapshot()),
      "mapping engine source-capacity fault changed owned state");

  MeasurementGroup invalid{
      44, 0.9, 1.0, nullptr, {}};
  const MappingResult invalid_result =
      engine.process(invalid, 1.0);
  requireMappingFixture(
      invalid_result.status == MappingProcessStatus::kFault &&
          invalid_result.fault ==
              MappingFaultReason::kInvalidInput &&
          snapshotsEqual(before, engine.snapshot()),
      "mapping engine invalid-input fault was not a strong guarantee");

  std::array<MeasurementGroup::Point, 1> undersized_storage;
  MappingOutputRequest undersized_request;
  undersized_request.undistorted_world = true;
  undersized_request.undistorted_world_destination = {
      undersized_storage.data(), undersized_storage.size()};
  MeasurementGroup undersized_destination{
      44,
      1.0,
      1.1,
      std::make_unique<MeasurementGroup::PointCloud>(
          planeCloud(9)),
      {}};
  const MappingResult destination_result =
      engine.process(
          undersized_destination,
          1.0,
          undersized_request);
  requireMappingFixture(
      destination_result.status ==
              MappingProcessStatus::kFault &&
          destination_result.fault ==
              MappingFaultReason::kInvalidInput &&
          snapshotsEqual(before, engine.snapshot()),
      "mapping destination capacity was not rejected atomically");
}

// Replays real initialization/propagation then two complete mapping groups.
void verifySuccessfulProcessSequence(
    const MappingFixture& mapping_fixture) {
  fast_lio::test_support::ImuProcessorFixture fixture;
  {
    const ScopedCurrentPath sensor_fixture_directory(
        std::filesystem::path(FAST_LIO_SOURCE_DIR) /
        "test/data/sensor_frontend");
    fixture =
        loadImuProcessorFixture(
            "legacy_stationary_initialization");
  }
  verifyPointCountControlFlow(
      mapping_fixture, fixture);

  MappingConfig config;
  config.scan_voxel_leaf_size = 0.25;
  MappingEngine engine(config);
  const double first_lidar_time_seconds = 10.0;
  for (std::size_t index = 0;
       index < fixture.calls.size();
       ++index) {
    const ImuFixtureProcessorCall& call = fixture.calls[index];
    MeasurementGroup group = fixtureGroup(call);
    const MappingResult result =
        engine.process(group, first_lidar_time_seconds);
    if (index + 1 < fixture.calls.size()) {
      requireMappingFixture(
          result.status == MappingProcessStatus::kInitializing &&
              result.fault == MappingFaultReason::kNone &&
              result.initialization_completed ==
                  (index + 2 == fixture.calls.size()) &&
              !result.propagation.has_value() &&
              !result.output_eligible,
          "mapping engine initialization status changed");
      continue;
    }
    requireMappingFixture(
        result.status ==
            MappingProcessStatus::kMapInitializationDeferred &&
            result.fault == MappingFaultReason::kNone &&
            result.propagation.has_value() &&
            result.propagation->epoch_id == call.epoch_id &&
            result.propagation->lidar_begin_time_seconds ==
                call.lidar_begin_time_seconds &&
            result.propagation->lidar_end_time_seconds ==
                call.lidar_end_time_seconds &&
            result.propagation->processed_end_time_seconds ==
                call.lidar_end_time_seconds &&
            result.statistics.undistorted_point_count == 4 &&
            controlValue(
                mapping_fixture,
                "imu_exact_propagation",
                "process_action") == "ready" &&
            controlValue(
                mapping_fixture,
                "imu_exact_propagation",
                "processor_end_time_relation") ==
                "exact_equal_lidar_end_time" &&
            controlValue(
                mapping_fixture,
                "imu_exact_propagation",
                "mapping_entry_eligible") == "1" &&
            !result.output_eligible,
        "mapping engine exact propagation/deferred-map path changed");
  }

  MeasurementGroup initialize_map =
      mappingGroup(17, 10.16);
  const MappingResult initialized =
      engine.process(
          initialize_map,
          first_lidar_time_seconds);
  requireMappingFixture(
      initialized.status == MappingProcessStatus::kMapInitialized &&
          initialized.propagation.has_value() &&
          initialized.statistics.downsampled_point_count == 9 &&
          initialized.statistics.map_valid_point_count == 9 &&
          !initialized.output_eligible,
      "mapping engine first-map transaction changed");
  requireControlFlow(
      mapping_fixture,
      "map_unbuilt_build",
      initialized);

  MeasurementGroup update_map =
      mappingGroup(17, 10.20);
  MappingOutputRequest all_full_outputs;
  all_full_outputs.undistorted_world = true;
  all_full_outputs.undistorted_imu_body = true;
  const MappingResult updated = engine.process(
      update_map,
      first_lidar_time_seconds,
      all_full_outputs);
  requireMappingFixture(
      updated.status == MappingProcessStatus::kUpdated &&
          updated.fault == MappingFaultReason::kNone &&
          updated.output_eligible &&
          updated.pre_update_state.has_value() &&
          updated.post_update_state.has_value() &&
          updated.propagation.has_value() &&
          updated.propagation->epoch_id == 17 &&
          std::abs(
              updated.session_relative_lidar_begin_time_seconds -
              0.20) < 1.0e-12 &&
          updated.statistics.measurement_callback_count > 0 &&
          updated.statistics.effective_point_count > 0 &&
          updated.undistorted_lidar.size == 9 &&
          updated.downsampled_lidar.size == 9 &&
          updated.undistorted_world.size == 9 &&
          updated.downsampled_world.size == 9 &&
          updated.undistorted_imu_body.size == 9 &&
          updated.undistorted_world.cloud != nullptr &&
          updated.undistorted_world.cloud->points.data() ==
              updated.undistorted_world.data &&
          updated.undistorted_imu_body.cloud != nullptr &&
          updated.undistorted_imu_body.cloud->points.data() ==
              updated.undistorted_imu_body.data &&
          updated.timings.pre_map_commit_seconds >=
              updated.timings.measurement_update_seconds &&
          updated.timings.pre_map_commit_seconds <=
              updated.timings.total_seconds &&
          updated.logical_stage_count == 5,
      "mapping engine complete update result changed");

  const std::array<MappingLogicalStage, 5> expected_stages{
      MappingLogicalStage::kPreUpdateLog,
      MappingLogicalStage::kMeasurementDiagnostics,
      MappingLogicalStage::kCurrentOdometry,
      MappingLogicalStage::kMapCommit,
      MappingLogicalStage::kPathCloudPcdStatistics};
  requireMappingFixture(
      updated.logical_stages == expected_stages,
      "mapping engine D3-9 logical stage order changed");
  requireSuccessfulStageOrder(mapping_fixture, updated);

  for (int output_row = 0; output_row < 6; ++output_row) {
    const int state_row =
        output_row < 3 ? output_row + 3 : output_row - 3;
    for (int output_column = 0;
         output_column < 6;
         ++output_column) {
      const int state_column =
          output_column < 3
              ? output_column + 3
              : output_column - 3;
      requireMappingFixture(
          updated.current_odometry_covariance[
              static_cast<std::size_t>(
                  output_row * 6 + output_column)] ==
              updated.post_update_state->covariance[
                  static_cast<std::size_t>(
                      state_row * 23 + state_column)],
          "mapping engine D3-11 current covariance mapping changed");
    }
  }

  const MappingEngineSnapshot snapshot = engine.snapshot();
  requireMappingFixture(
      snapshot.map_initialized &&
          snapshot.world_point_capacity >=
              kMaximumMappingSourcePoints &&
          snapshot.neighbor_capacity >=
              kMaximumMappingSourcePoints &&
          snapshot.normal_capacity >=
              kMaximumMappingSourcePoints &&
          snapshot.effective_point_capacity >=
              kMaximumMappingSourcePoints &&
          snapshot.undistorted_world_transform_count == 1 &&
          snapshot.undistorted_imu_body_transform_count == 1,
      "mapping engine fixed source scratch was not prewarmed");
  requireMappingFixture(
      updated.post_update_state->orientation_quaternion ==
          snapshot.state.orientation_quaternion,
      "mapping engine did not preserve current IKFoM quaternion coefficients");

  std::vector<MeasurementGroup::Point> direct_world(
      kMaximumMappingSourcePoints);
  std::vector<MeasurementGroup::Point> direct_body(
      kMaximumMappingSourcePoints);
  MappingOutputRequest direct_outputs;
  direct_outputs.undistorted_world = true;
  direct_outputs.undistorted_imu_body = true;
  direct_outputs.undistorted_world_destination = {
      direct_world.data(), direct_world.size()};
  direct_outputs.undistorted_imu_body_destination = {
      direct_body.data(), direct_body.size()};
  MeasurementGroup direct_group =
      mappingGroup(17, 10.24);
  const MappingResult direct = engine.process(
      direct_group,
      first_lidar_time_seconds,
      direct_outputs);
  requireMappingFixture(
      direct.status == MappingProcessStatus::kUpdated &&
          direct.output_eligible &&
          direct.propagation.has_value() &&
          direct.undistorted_world.cloud == nullptr &&
          direct.undistorted_world.data ==
              direct_world.data() &&
          direct.undistorted_world.size == 9 &&
          direct.undistorted_imu_body.cloud == nullptr &&
          direct.undistorted_imu_body.data ==
              direct_body.data() &&
          direct.undistorted_imu_body.size == 9 &&
          direct.undistorted_world.metadata.width == 9 &&
          direct.undistorted_world.metadata.height == 1 &&
          direct.undistorted_world.metadata.is_dense &&
          direct.undistorted_imu_body.metadata
                  .sensor_orientation[3] ==
              1.0F,
      "mapping engine did not write full products directly");
  for (std::size_t index = 0;
       index < direct.undistorted_lidar.size;
       ++index) {
    requireMappingFixture(
        std::isfinite(direct_world[index].x) &&
            std::isfinite(direct_world[index].y) &&
            std::isfinite(direct_world[index].z) &&
            std::isfinite(direct_body[index].x) &&
            std::isfinite(direct_body[index].y) &&
            std::isfinite(direct_body[index].z) &&
            direct_world[index].intensity ==
                direct.undistorted_lidar.data[index].intensity &&
            direct_body[index].intensity ==
                direct.undistorted_lidar.data[index].intensity &&
            direct_world[index].normal_x == 0.0F &&
            direct_world[index].normal_y == 0.0F &&
            direct_world[index].normal_z == 0.0F &&
            direct_world[index].curvature == 0.0F &&
            direct_body[index].normal_x == 0.0F &&
            direct_body[index].normal_y == 0.0F &&
            direct_body[index].normal_z == 0.0F &&
            direct_body[index].curvature == 0.0F,
        "direct full-cloud point fields changed");
  }

  const MappingEngineSnapshot warmed = engine.snapshot();
  requireMappingFixture(
      warmed.undistorted_world_transform_count == 2 &&
          warmed.undistorted_imu_body_transform_count == 2,
      "direct full-cloud transforms were not gated exactly once");
  double next_begin_time_seconds =
      direct.propagation->lidar_end_time_seconds;
  std::size_t maximum_map_total =
      warmed.map_total_point_count;
  std::size_t maximum_map_valid =
      warmed.map_valid_point_count;
  for (std::size_t frame = 0; frame < 10000; ++frame) {
    MeasurementGroup group =
        mappingGroup(17, next_begin_time_seconds);
    const MappingResult frame_result =
        engine.process(group, first_lidar_time_seconds);
    requireMappingFixture(
        frame_result.status == MappingProcessStatus::kUpdated &&
            frame_result.output_eligible &&
            frame_result.propagation.has_value() &&
            frame_result.undistorted_world.empty() &&
            frame_result.undistorted_world.cloud == nullptr &&
            frame_result.undistorted_imu_body.empty() &&
            frame_result.undistorted_imu_body.cloud == nullptr,
        "mapping engine deterministic long-run frame failed");
    next_begin_time_seconds =
        frame_result.propagation->lidar_end_time_seconds;
    const MappingEngineSnapshot frame_snapshot =
        engine.snapshot();
    requireMappingFixture(
        snapshotIsFinite(frame_snapshot) &&
            frame_snapshot.world_point_capacity ==
                warmed.world_point_capacity &&
            frame_snapshot.neighbor_capacity ==
                warmed.neighbor_capacity &&
            frame_snapshot.normal_capacity ==
                warmed.normal_capacity &&
            frame_snapshot.effective_point_capacity ==
                warmed.effective_point_capacity &&
            frame_snapshot.undistorted_world_transform_count ==
                warmed.undistorted_world_transform_count &&
            frame_snapshot.undistorted_imu_body_transform_count ==
                warmed.undistorted_imu_body_transform_count,
        "mapping engine state or capacity changed outside bounds");
    maximum_map_total = std::max(
        maximum_map_total,
        frame_snapshot.map_total_point_count);
    maximum_map_valid = std::max(
        maximum_map_valid,
        frame_snapshot.map_valid_point_count);
  }
  requireMappingFixture(
      maximum_map_valid <= 45 &&
          maximum_map_total <= 45,
      "mapping engine fixed scan distribution exceeded bounds: valid=" +
          std::to_string(maximum_map_valid) +
          ", total=" + std::to_string(maximum_map_total));

  MappingEngineTestAccess::
      failNextMapCommitAfterDownsampledAdd(engine);
  MeasurementGroup late_fault_group =
      mappingGroup(17, next_begin_time_seconds);
  const MappingResult late_fault =
      engine.process(
          late_fault_group,
          first_lidar_time_seconds);
  requireMappingFixture(
      late_fault.status == MappingProcessStatus::kFault &&
          late_fault.fault ==
              MappingFaultReason::kMapCommit &&
          late_fault.propagation.has_value() &&
          late_fault.statistics.measurement_callback_count > 0 &&
          !late_fault.output_eligible &&
          !late_fault.pre_update_state.has_value() &&
          !late_fault.post_update_state.has_value() &&
          late_fault.logical_stage_count == 0 &&
          late_fault.undistorted_lidar.empty() &&
          late_fault.downsampled_lidar.empty() &&
          late_fault.undistorted_world.empty() &&
          late_fault.downsampled_world.empty() &&
          late_fault.undistorted_imu_body.empty(),
      "mapping engine D3-5 late fault exposed success output");
  next_begin_time_seconds =
      late_fault.propagation->lidar_end_time_seconds;
  // The test-only owner is reused only to reach the second injection seam;
  // production coordination remains terminal after the first fault.
  MappingEngineTestAccess::failNextMapCommitAfterDirectAdd(
      engine);
  MeasurementGroup direct_fault_group =
      mappingGroup(17, next_begin_time_seconds);
  const MappingResult direct_fault =
      engine.process(
          direct_fault_group,
          first_lidar_time_seconds);
  requireMappingFixture(
      direct_fault.status == MappingProcessStatus::kFault &&
          direct_fault.fault ==
              MappingFaultReason::kMapCommit &&
          direct_fault.propagation.has_value() &&
          direct_fault.statistics.measurement_callback_count > 0 &&
          !direct_fault.output_eligible &&
          !direct_fault.pre_update_state.has_value() &&
          !direct_fault.post_update_state.has_value() &&
          direct_fault.logical_stage_count == 0 &&
          direct_fault.undistorted_lidar.empty() &&
          direct_fault.downsampled_lidar.empty() &&
          direct_fault.undistorted_world.empty() &&
          direct_fault.downsampled_world.empty() &&
          direct_fault.undistorted_imu_body.empty(),
      "second Add_Points fault exposed success output");
}

}  // namespace

// Verifies engine-owned processing without exposing its filter/map internals.
void verifyMappingEngineProcessContract() {
  const MappingFixture fixture;
  verifyPreflightStrongGuarantee(fixture);
  verifySuccessfulProcessSequence(fixture);
}
