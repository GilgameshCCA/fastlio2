#include "legacy_reference_output.hpp"

#include "legacy_reference_csv.hpp"

#include <cstdint>
#include <string>

/**
 * Test-only serialization of complete point semantics and PCL metadata.
 *
 * Input and output clouds share fixed columns. cloud_scope distinguishes
 * selected groups, processor output, frontend queue entries, and pending
 * input while cloud_kind remains the implementation-independent input/output
 * classification.
 */
namespace fast_lio {
namespace test {
namespace {

// Writes one cloud's complete semantic point rows.
void writeCloudPoints(
    LegacyCsvWriter& writer,
    std::size_t snapshot_index,
    std::int64_t sync_index,
    std::int64_t event_index,
    const std::string& cloud_kind,
    const std::string& cloud_scope,
    std::size_t cloud_index,
    const std::string& source_frame_id,
    const LegacyPointCloudObservation& cloud) {
  for (std::size_t point_index = 0;
       point_index < cloud.points.size();
       ++point_index) {
    const LegacyPointObservation& point =
        cloud.points[point_index];
    writer.write({
        legacyCsvInteger(snapshot_index),
        legacyCsvInteger(sync_index),
        legacyCsvInteger(event_index),
        cloud_kind,
        cloud_scope,
        legacyCsvInteger(cloud_index),
        source_frame_id,
        legacyCsvInteger(point_index),
        legacyCsvNumber(point.x),
        legacyCsvNumber(point.y),
        legacyCsvNumber(point.z),
        legacyCsvNumber(point.intensity),
        legacyCsvNumber(point.normal_x),
        legacyCsvNumber(point.normal_y),
        legacyCsvNumber(point.normal_z),
        legacyCsvNumber(point.curvature)});
  }
}

// Writes one cloud's complete PCL metadata row.
void writeCloudMetadataRow(
    LegacyCsvWriter& writer,
    std::size_t snapshot_index,
    std::int64_t sync_index,
    std::int64_t event_index,
    const std::string& cloud_kind,
    const std::string& cloud_scope,
    std::size_t cloud_index,
    const std::string& source_frame_id,
    const LegacyPointCloudObservation& cloud) {
  writer.write({
      legacyCsvInteger(snapshot_index),
      legacyCsvInteger(sync_index),
      legacyCsvInteger(event_index),
      cloud_kind,
      cloud_scope,
      legacyCsvInteger(cloud_index),
      source_frame_id,
      legacyCsvInteger(cloud.header_sequence),
      legacyCsvInteger(cloud.header_stamp),
      cloud.header_frame_id,
      legacyCsvInteger(cloud.width),
      legacyCsvInteger(cloud.height),
      legacyCsvBoolean(cloud.is_dense),
      legacyCsvNumber(cloud.sensor_origin[0]),
      legacyCsvNumber(cloud.sensor_origin[1]),
      legacyCsvNumber(cloud.sensor_origin[2]),
      legacyCsvNumber(cloud.sensor_origin[3]),
      legacyCsvNumber(cloud.sensor_orientation_xyzw[0]),
      legacyCsvNumber(cloud.sensor_orientation_xyzw[1]),
      legacyCsvNumber(cloud.sensor_orientation_xyzw[2]),
      legacyCsvNumber(cloud.sensor_orientation_xyzw[3]),
      legacyCsvInteger(cloud.points.size())});
}

// Visits every cloud represented by one action in stable scope order.
template <typename Visitor>
void visitActionClouds(
    const LegacyRecordedAction& record,
    std::size_t snapshot_index,
    Visitor visitor) {
  const std::int64_t sync_index =
      static_cast<std::int64_t>(record.sync_index);
  const std::int64_t event_index =
      static_cast<std::int64_t>(record.event.event_index);
  if (record.observation.measurement.lidar_selected) {
    visitor(
        snapshot_index,
        sync_index,
        event_index,
        "input",
        "group",
        0,
        record.group_frame_id,
        record.observation.measurement.lidar);
  }
  if (record.observation.processor_called) {
    visitor(
        snapshot_index,
        sync_index,
        event_index,
        "output",
        "processor",
        0,
        record.group_frame_id,
        record.observation.processor_output);
  }

  const LegacyFrontendState& frontend =
      record.observation.frontend_after;
  for (std::size_t index = 0;
       index < frontend.lidar_queue.size();
       ++index) {
    visitor(
        snapshot_index,
        sync_index,
        event_index,
        "input",
        "frontend_queue",
        index,
        record.frontend_frame_ids_after[index],
        frontend.lidar_queue[index].cloud);
  }
  if (frontend.lidar_pending) {
    visitor(
        snapshot_index,
        sync_index,
        event_index,
        "input",
        "frontend_pending",
        0,
        record.group_frame_id,
        frontend.pending_lidar);
  }
}

// Writes all group, processor-output, queued, and pending point rows.
void writePoints(
    const std::string& path,
    const LegacyReferenceRunResult& result) {
  LegacyCsvWriter writer(path);
  writer.write({
      "snapshot_index", "sync_index", "event_index",
      "cloud_kind", "cloud_scope", "cloud_index", "source_frame_id",
      "point_index", "x", "y", "z", "intensity",
      "normal_x", "normal_y", "normal_z", "curvature"});
  for (std::size_t index = 0;
       index < result.actions.size();
       ++index) {
    visitActionClouds(
        result.actions[index],
        index + 1,
        [&writer](
            std::size_t snapshot,
            std::int64_t sync,
            std::int64_t event,
            const std::string& kind,
            const std::string& scope,
            std::size_t cloud_index,
            const std::string& frame_id,
            const LegacyPointCloudObservation& cloud) {
          writeCloudPoints(
              writer, snapshot, sync, event, kind, scope,
              cloud_index, frame_id, cloud);
        });
  }
}

// Writes all group, processor-output, queued, and pending PCL metadata.
void writeCloudMetadata(
    const std::string& path,
    const LegacyReferenceRunResult& result) {
  LegacyCsvWriter writer(path);
  writer.write({
      "snapshot_index", "sync_index", "event_index",
      "cloud_kind", "cloud_scope", "cloud_index", "source_frame_id",
      "header_sequence", "header_stamp", "header_frame_id",
      "width", "height", "is_dense",
      "origin_x", "origin_y", "origin_z", "origin_w",
      "orientation_x", "orientation_y", "orientation_z", "orientation_w",
      "point_count"});
  for (std::size_t index = 0;
       index < result.actions.size();
       ++index) {
    visitActionClouds(
        result.actions[index],
        index + 1,
        [&writer](
            std::size_t snapshot,
            std::int64_t sync,
            std::int64_t event,
            const std::string& kind,
            const std::string& scope,
            std::size_t cloud_index,
            const std::string& frame_id,
            const LegacyPointCloudObservation& cloud) {
          writeCloudMetadataRow(
              writer, snapshot, sync, event, kind, scope,
              cloud_index, frame_id, cloud);
        });
  }
}

}  // namespace

void writeLegacyReferenceCloudOutputs(
    const std::string& output_directory,
    const std::string& case_id,
    const LegacyReferenceRunResult& result) {
  const std::string prefix = case_id + "_";
  writePoints(
      legacyOutputPath(output_directory, prefix + "points.csv"),
      result);
  writeCloudMetadata(
      legacyOutputPath(
          output_directory, prefix + "cloud_metadata.csv"),
      result);
}

}  // namespace test
}  // namespace fast_lio
