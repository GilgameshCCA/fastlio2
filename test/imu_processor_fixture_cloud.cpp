#include "imu_processor_fixture_data_internal.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace fast_lio {
namespace test_support {
namespace fixture_internal {
namespace {

/**
 * Point-cloud oracle parsing and final processor-call assembly.
 *
 * This module joins semantic points with PCL metadata and combines those
 * clouds with already parsed frontend groups and EKF snapshots. It does not
 * preprocess LiDAR input, run the processor, compare results, or reproduce
 * prediction and compensation formulas.
 */

using core::test::ExpectedGroupedImu;
using core::test::ExpectedSync;
using core::test::FixtureEvent;
using core::test::FixtureEventKind;
using core::test::FrontendFixture;

// Reports whether one table row belongs to the processor replay slice.
bool isProcessorCloud(
    const std::string& kind,
    const std::string& scope) {
  return (kind == "input" && scope == "group") ||
      (kind == "output" && scope == "processor");
}

// Returns one cloud builder while validating repeated row identity.
CloudBuilder& obtainCloud(
    CloudMap& clouds,
    const CloudKey& key,
    std::int64_t sync_index,
    std::int64_t event_index,
    const std::string& frame_id,
    const std::string& case_name) {
  CloudBuilder& builder = clouds[key];
  if (!builder.identity_present) {
    builder.sync_index = sync_index;
    builder.event_index = event_index;
    builder.frame_id = frame_id;
    builder.identity_present = true;
    return builder;
  }
  requireFixture(
      builder.sync_index == sync_index &&
          builder.event_index == event_index &&
          builder.frame_id == frame_id,
      case_name,
      "cloud row identity changed");
  return builder;
}

// Loads all semantic PointXYZINormal fields for selected replay clouds.
void loadPointRows(
    const std::string& case_name,
    CloudMap& clouds) {
  const FixtureRows rows =
      loadFixtureRows(case_name, "_points.csv", ',', true);
  for (const FixtureFields& fields : rows) {
    requireFieldCount(fields, 16, case_name, "point");
    if (!isProcessorCloud(fields[3], fields[4])) {
      continue;
    }
    const CloudKey key{
        parseSize(fields[0], case_name, "point snapshot"),
        fields[3],
        fields[4],
        parseSize(fields[5], case_name, "point cloud index")};
    requireFixture(
        key.cloud_index == 0,
        case_name,
        "processor replay cloud index changed");
    CloudBuilder& builder = obtainCloud(
        clouds,
        key,
        parseSigned(fields[1], case_name, "point sync"),
        parseSigned(fields[2], case_name, "point event"),
        fields[6],
        case_name);
    requireFixture(
        parseSize(fields[7], case_name, "point index") ==
            builder.cloud.points.size(),
        case_name,
        "point index is not contiguous");
    core::ImuPoint point{};
    point.x = parseFloat(fields[8], case_name, "point x");
    point.y = parseFloat(fields[9], case_name, "point y");
    point.z = parseFloat(fields[10], case_name, "point z");
    point.intensity =
        parseFloat(fields[11], case_name, "point intensity");
    point.normal_x =
        parseFloat(fields[12], case_name, "point normal x");
    point.normal_y =
        parseFloat(fields[13], case_name, "point normal y");
    point.normal_z =
        parseFloat(fields[14], case_name, "point normal z");
    point.curvature =
        parseFloat(fields[15], case_name, "point curvature");
    builder.cloud.points.push_back(point);
  }
}

// Loads complete PCL metadata and validates each point-table count.
void loadCloudMetadataRows(
    const std::string& case_name,
    CloudMap& clouds) {
  const FixtureRows rows = loadFixtureRows(
      case_name, "_cloud_metadata.csv", ',', true);
  for (const FixtureFields& fields : rows) {
    requireFieldCount(fields, 22, case_name, "cloud metadata");
    if (!isProcessorCloud(fields[3], fields[4])) {
      continue;
    }
    const CloudKey key{
        parseSize(fields[0], case_name, "cloud snapshot"),
        fields[3],
        fields[4],
        parseSize(fields[5], case_name, "cloud index")};
    requireFixture(
        key.cloud_index == 0,
        case_name,
        "processor replay cloud index changed");
    CloudBuilder& builder = obtainCloud(
        clouds,
        key,
        parseSigned(fields[1], case_name, "cloud sync"),
        parseSigned(fields[2], case_name, "cloud event"),
        fields[6],
        case_name);
    requireFixture(
        !builder.metadata_present,
        case_name,
        "duplicate cloud metadata");
    builder.cloud.header.seq = static_cast<std::uint32_t>(
        parseSize(fields[7], case_name, "header sequence"));
    builder.cloud.header.stamp = static_cast<std::uint64_t>(
        parseSize(fields[8], case_name, "header stamp"));
    builder.cloud.header.frame_id = fields[9];
    builder.cloud.width = static_cast<std::uint32_t>(
        parseSize(fields[10], case_name, "cloud width"));
    builder.cloud.height = static_cast<std::uint32_t>(
        parseSize(fields[11], case_name, "cloud height"));
    builder.cloud.is_dense =
        parseBool(fields[12], case_name, "cloud density");
    for (int index = 0; index < 4; ++index) {
      builder.cloud.sensor_origin_[index] = parseFloat(
          fields[13 + static_cast<std::size_t>(index)],
          case_name,
          "sensor origin");
    }
    builder.cloud.sensor_orientation_.x() =
        parseFloat(fields[17], case_name, "orientation x");
    builder.cloud.sensor_orientation_.y() =
        parseFloat(fields[18], case_name, "orientation y");
    builder.cloud.sensor_orientation_.z() =
        parseFloat(fields[19], case_name, "orientation z");
    builder.cloud.sensor_orientation_.w() =
        parseFloat(fields[20], case_name, "orientation w");
    builder.metadata_point_count =
        parseSize(fields[21], case_name, "metadata point count");
    builder.metadata_present = true;
  }

  for (const auto& entry : clouds) {
    const CloudBuilder& builder = entry.second;
    requireFixture(
        builder.identity_present &&
            builder.metadata_present &&
            builder.metadata_point_count ==
                builder.cloud.points.size(),
        case_name,
        "cloud points and metadata are incomplete");
  }
}

// Builds source-ID to full raw IMU value lookup from reused frontend data.
std::unordered_map<std::string, core::ImuSample> makeRawImuLookup(
    const FrontendFixture& frontend,
    const std::string& case_name) {
  std::unordered_map<std::string, core::ImuSample> samples;
  for (const FixtureEvent& event : frontend.events) {
    if (event.kind != FixtureEventKind::kImu) {
      continue;
    }
    const bool inserted =
        samples.emplace(event.source_id, event.imu).second;
    requireFixture(
        inserted,
        case_name,
        "duplicate raw IMU source ID");
  }
  return samples;
}

// Resolves one corrected group against its full raw fixture inputs.
std::vector<core::GroupedImuSample> makeGroupedImu(
    const ExpectedSync& sync,
    const std::unordered_map<std::string, core::ImuSample>& raw_samples,
    const std::string& case_name) {
  std::vector<core::GroupedImuSample> output;
  output.reserve(sync.imu_samples.size());
  for (const ExpectedGroupedImu& expected : sync.imu_samples) {
    const auto raw = raw_samples.find(expected.source_id);
    requireFixture(
        raw != raw_samples.end(),
        case_name,
        "grouped IMU source ID is absent from input");
    for (std::size_t axis = 0; axis < 3; ++axis) {
      requireFixture(
          raw->second.specific_force_g[axis] ==
                  expected.linear_acceleration[axis] &&
              raw->second.angular_velocity_rad_per_second[axis] ==
                  expected.angular_velocity[axis],
          case_name,
          "raw and grouped IMU payloads differ");
    }
    output.push_back(core::GroupedImuSample{
        raw->second,
        expected.corrected_timestamp_seconds});
  }
  return output;
}

// Returns one completely assembled selected cloud.
const CloudBuilder& findCloud(
    const CloudMap& clouds,
    std::size_t snapshot_index,
    const std::string& kind,
    const std::string& scope,
    const std::string& case_name) {
  const auto found = clouds.find(
      CloudKey{snapshot_index, kind, scope, 0});
  requireFixture(
      found != clouds.end(),
      case_name,
      kind + " " + scope + " cloud is missing");
  return found->second;
}

}  // namespace

// Loads semantic points and complete metadata for selected replay clouds.
CloudMap loadProcessorClouds(const std::string& case_name) {
  CloudMap clouds;
  loadPointRows(case_name, clouds);
  loadCloudMetadataRows(case_name, clouds);
  return clouds;
}

// Combines frontend grouping values with state and cloud oracle records.
void assembleCalls(
    const std::string& case_name,
    const FrontendFixture& frontend,
    const std::vector<ProcessorCallDescriptor>& descriptors,
    const SnapshotMap& snapshots,
    const CloudMap& clouds,
    ImuProcessorFixture& fixture) {
  const auto raw_samples = makeRawImuLookup(frontend, case_name);
  for (const ProcessorCallDescriptor& descriptor : descriptors) {
    requireFixture(
        descriptor.sync_index < frontend.expected_syncs.size(),
        case_name,
        "processor call references an unknown frontend sync");
    const ExpectedSync& sync =
        frontend.expected_syncs[descriptor.sync_index];
    requireFixture(
        sync.event_index == descriptor.event_index &&
            sync.ready &&
            sync.frame_id == descriptor.frame_id &&
            sync.epoch_id == descriptor.epoch_id &&
            sync.lidar_begin_time_seconds ==
                descriptor.lidar_begin_time &&
            sync.lidar_end_time_seconds ==
                descriptor.lidar_end_time &&
            sync.imu_count == descriptor.imu_count &&
            sync.point_count == descriptor.point_count,
        case_name,
        "frontend and processor step records differ");

    const SnapshotBuilder& snapshot = findSnapshot(
        snapshots,
        static_cast<std::int64_t>(descriptor.sync_index),
        static_cast<std::int64_t>(descriptor.event_index),
        case_name);
    requireFixture(
        snapshot.stage == "after_action",
        case_name,
        "processor state snapshot stage changed");
    const CloudBuilder& input_cloud = findCloud(
        clouds,
        snapshot.snapshot.snapshot_index,
        "input",
        "group",
        case_name);
    const CloudBuilder& output_cloud = findCloud(
        clouds,
        snapshot.snapshot.snapshot_index,
        "output",
        "processor",
        case_name);
    requireFixture(
        input_cloud.sync_index ==
                static_cast<std::int64_t>(descriptor.sync_index) &&
            input_cloud.event_index ==
                static_cast<std::int64_t>(descriptor.event_index) &&
            input_cloud.frame_id == descriptor.frame_id &&
            input_cloud.cloud.points.size() ==
                descriptor.point_count &&
            output_cloud.sync_index ==
                static_cast<std::int64_t>(descriptor.sync_index) &&
            output_cloud.event_index ==
                static_cast<std::int64_t>(descriptor.event_index) &&
            output_cloud.frame_id == descriptor.frame_id &&
            descriptor.output_written ==
                !output_cloud.cloud.points.empty(),
        case_name,
        "processor cloud identity or output flag changed");

    ImuFixtureProcessorCall call;
    call.sync_index = descriptor.sync_index;
    call.event_index = descriptor.event_index;
    call.processor_call_index = descriptor.call_index;
    call.epoch_id = descriptor.epoch_id;
    call.frame_id = descriptor.frame_id;
    call.lidar_begin_time_seconds = descriptor.lidar_begin_time;
    call.lidar_end_time_seconds = descriptor.lidar_end_time;
    call.imu_samples =
        makeGroupedImu(sync, raw_samples, case_name);
    call.input_cloud = input_cloud.cloud;
    call.expected_status = descriptor.output_written
        ? core::ImuProcessStatus::kPropagatedToEnd
        : core::ImuProcessStatus::kInitializing;
    call.expected_filter = snapshot.snapshot;
    call.expected_output = output_cloud.cloud;
    fixture.calls.push_back(std::move(call));
  }
}

}  // namespace fixture_internal
}  // namespace test_support
}  // namespace fast_lio
