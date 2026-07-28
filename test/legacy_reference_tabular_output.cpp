#include "legacy_reference_output.hpp"

#include "legacy_reference_csv.hpp"

#include <array>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

/**
 * Test-only serialization of action, IMU, EKF, and frontend queue tables.
 *
 * Each function owns one fixed CSV schema. Point and PCL metadata serialization
 * remains in the separate cloud-output module. Epoch columns are the
 * protocol-owned test coordinator value, not a claim that old production
 * globals exposed an epoch field.
 */
namespace fast_lio {
namespace test {
namespace {

// Appends one three-component state vector to a CSV row.
void appendVector(
    std::vector<std::string>& row,
    const std::array<double, 3>& values) {
  for (double value : values) {
    row.push_back(legacyCsvNumber(value));
  }
}

// Appends one row-major rotation matrix to a CSV row.
void appendRotation(
    std::vector<std::string>& row,
    const std::array<double, 9>& values) {
  for (double value : values) {
    row.push_back(legacyCsvNumber(value));
  }
}

// Writes the action/coordinator summary for every explicit poll.
void writeSteps(
    const std::string& path,
    const LegacyReferenceRunResult& result) {
  LegacyCsvWriter writer(path);
  writer.write({
      "sync_index", "event_index", "event_epoch_id",
      "expected_action", "actual_action",
      "expected_output_written", "ready", "lidar_selected",
      "processor_called", "legacy_output_written", "processor_call_index",
      "group_frame_id", "group_epoch_valid", "group_epoch_id",
      "lidar_begin_time", "lidar_end_time",
      "group_imu_count", "group_point_count",
      "before_first_scan", "before_first_lidar_valid",
      "before_first_lidar_time", "before_processor_call_count",
      "before_processor_received_group", "before_fault_latched",
      "after_first_scan", "after_first_lidar_valid",
      "after_first_lidar_time", "after_processor_call_count",
      "after_processor_received_group", "after_fault_latched"});
  for (const LegacyRecordedAction& record : result.actions) {
    const auto& value = record.observation;
    writer.write({
        legacyCsvInteger(record.sync_index),
        legacyCsvInteger(record.event.event_index),
        legacyCsvInteger(value.event_epoch_id),
        legacyCsvActionToken(value.expected_action),
        legacyCsvActionToken(value.actual_action),
        legacyCsvBoolean(value.expected_output_written),
        legacyCsvBoolean(value.measurement.ready),
        legacyCsvBoolean(value.measurement.lidar_selected),
        legacyCsvBoolean(value.processor_called),
        legacyCsvBoolean(value.legacy_output_written),
        legacyCsvInteger(value.processor_call_index),
        record.group_frame_id,
        legacyCsvBoolean(value.group_epoch_valid),
        legacyCsvInteger(value.group_epoch_id),
        legacyCsvNumber(value.measurement.lidar_begin_time),
        legacyCsvNumber(value.measurement.lidar_end_time),
        legacyCsvInteger(value.measurement.imu_samples.size()),
        legacyCsvInteger(value.measurement.lidar.points.size()),
        legacyCsvBoolean(value.coordinator_before.first_scan),
        legacyCsvBoolean(
            value.coordinator_before.first_lidar_time_valid),
        legacyCsvNumber(
            value.coordinator_before.first_lidar_time_seconds),
        legacyCsvInteger(
            value.coordinator_before.processor_call_count),
        legacyCsvBoolean(
            value.coordinator_before.processor_received_group),
        legacyCsvBoolean(value.coordinator_before.fault_latched),
        legacyCsvBoolean(value.coordinator_after.first_scan),
        legacyCsvBoolean(
            value.coordinator_after.first_lidar_time_valid),
        legacyCsvNumber(
            value.coordinator_after.first_lidar_time_seconds),
        legacyCsvInteger(
            value.coordinator_after.processor_call_count),
        legacyCsvBoolean(
            value.coordinator_after.processor_received_group),
        legacyCsvBoolean(value.coordinator_after.fault_latched)});
  }
}

// Writes every IMU copied from each ready measurement group.
void writeGroupImus(
    const std::string& path,
    const LegacyReferenceRunResult& result) {
  LegacyCsvWriter writer(path);
  writer.write({
      "sync_index", "event_index", "group_imu_index", "sample_id",
      "corrected_timestamp", "acc_x", "acc_y", "acc_z",
      "gyr_x", "gyr_y", "gyr_z"});
  for (const LegacyRecordedAction& record : result.actions) {
    const auto& samples = record.observation.measurement.imu_samples;
    if (samples.size() != record.group_sample_ids.size() &&
        !samples.empty()) {
      throw std::runtime_error(
          "group IMU identities are incomplete");
    }
    for (std::size_t index = 0; index < samples.size(); ++index) {
      const LegacyImuObservation& sample = samples[index];
      writer.write({
          legacyCsvInteger(record.sync_index),
          legacyCsvInteger(record.event.event_index),
          legacyCsvInteger(index),
          record.group_sample_ids[index],
          legacyCsvNumber(sample.timestamp_seconds),
          legacyCsvNumber(sample.linear_acceleration[0]),
          legacyCsvNumber(sample.linear_acceleration[1]),
          legacyCsvNumber(sample.linear_acceleration[2]),
          legacyCsvNumber(sample.angular_velocity[0]),
          legacyCsvNumber(sample.angular_velocity[1]),
          legacyCsvNumber(sample.angular_velocity[2])});
    }
  }
}

// Builds one complete fixed-order EKF state row.
std::vector<std::string> stateRow(
    std::int64_t snapshot_index,
    std::int64_t sync_index,
    std::int64_t event_index,
    const std::string& stage,
    const LegacyFilterObservation& state) {
  std::vector<std::string> row{
      legacyCsvInteger(snapshot_index),
      legacyCsvInteger(sync_index),
      legacyCsvInteger(event_index),
      stage};
  appendVector(row, state.position);
  appendRotation(row, state.rotation_row_major);
  appendRotation(row, state.extrinsic_rotation_row_major);
  appendVector(row, state.extrinsic_translation);
  appendVector(row, state.velocity);
  appendVector(row, state.gyroscope_bias);
  appendVector(row, state.accelerometer_bias);
  appendVector(row, state.gravity);
  return row;
}

// Writes startup and every post-action complete IKFoM state.
void writeEkfStates(
    const std::string& path,
    const LegacyReferenceRunResult& result) {
  LegacyCsvWriter writer(path);
  writer.write({
      "snapshot_index", "sync_index", "event_index", "stage",
      "pos_x", "pos_y", "pos_z",
      "rot_r00", "rot_r01", "rot_r02",
      "rot_r10", "rot_r11", "rot_r12",
      "rot_r20", "rot_r21", "rot_r22",
      "extrinsic_rot_r00", "extrinsic_rot_r01", "extrinsic_rot_r02",
      "extrinsic_rot_r10", "extrinsic_rot_r11", "extrinsic_rot_r12",
      "extrinsic_rot_r20", "extrinsic_rot_r21", "extrinsic_rot_r22",
      "extrinsic_t_x", "extrinsic_t_y", "extrinsic_t_z",
      "vel_x", "vel_y", "vel_z",
      "bg_x", "bg_y", "bg_z",
      "ba_x", "ba_y", "ba_z",
      "grav_x", "grav_y", "grav_z"});
  writer.write(stateRow(
      0, -1, -1, "startup", result.startup_filter));
  for (std::size_t index = 0;
       index < result.actions.size();
       ++index) {
    const LegacyRecordedAction& record = result.actions[index];
    writer.write(stateRow(
        static_cast<std::int64_t>(index + 1),
        static_cast<std::int64_t>(record.sync_index),
        static_cast<std::int64_t>(record.event.event_index),
        "after_action",
        record.observation.filter_after));
  }
}

// Writes one long-form 23x23 covariance snapshot in row-major order.
void writeCovarianceSnapshot(
    LegacyCsvWriter& writer,
    std::int64_t snapshot_index,
    std::int64_t sync_index,
    std::int64_t event_index,
    const std::string& stage,
    const LegacyFilterObservation& filter) {
  for (std::size_t row = 0;
       row < kLegacyStateCovarianceDimension;
       ++row) {
    for (std::size_t column = 0;
         column < kLegacyStateCovarianceDimension;
         ++column) {
      const std::size_t index =
          row * kLegacyStateCovarianceDimension + column;
      writer.write({
          legacyCsvInteger(snapshot_index),
          legacyCsvInteger(sync_index),
          legacyCsvInteger(event_index),
          stage,
          legacyCsvInteger(row),
          legacyCsvInteger(column),
          legacyCsvNumber(filter.covariance_row_major[index])});
    }
  }
}

// Writes startup and every post-action full covariance matrix.
void writeEkfCovariances(
    const std::string& path,
    const LegacyReferenceRunResult& result) {
  LegacyCsvWriter writer(path);
  writer.write({
      "snapshot_index", "sync_index", "event_index", "stage",
      "row", "column", "value"});
  writeCovarianceSnapshot(
      writer, 0, -1, -1, "startup", result.startup_filter);
  for (std::size_t index = 0;
       index < result.actions.size();
       ++index) {
    const LegacyRecordedAction& record = result.actions[index];
    writeCovarianceSnapshot(
        writer,
        static_cast<std::int64_t>(index + 1),
        static_cast<std::int64_t>(record.sync_index),
        static_cast<std::int64_t>(record.event.event_index),
        "after_action",
        record.observation.filter_after);
  }
}

// Writes one frontend state row and its complete queue value rows.
void writeFrontendSnapshot(
    LegacyCsvWriter& writer,
    std::size_t snapshot_index,
    std::int64_t sync_index,
    std::int64_t event_index,
    const std::string& stage,
    const LegacyFrontendState& frontend,
    const std::vector<std::string>& frame_ids,
    const std::vector<std::string>& sample_ids) {
  std::size_t queued_points = 0;
  for (const auto& frame : frontend.lidar_queue) {
    queued_points += frame.cloud.points.size();
  }
  writer.write({
      legacyCsvInteger(snapshot_index),
      legacyCsvInteger(sync_index),
      legacyCsvInteger(event_index),
      stage, "state", "-1", "",
      legacyCsvInteger(frontend.epoch_id),
      legacyCsvBoolean(frontend.lidar_pending),
      legacyCsvBoolean(frontend.self_sync_enabled),
      legacyCsvBoolean(frontend.self_sync_established),
      legacyCsvNumber(frontend.fixed_lidar_to_imu_offset),
      legacyCsvNumber(frontend.self_sync_offset),
      legacyCsvNumber(frontend.last_lidar_time),
      legacyCsvNumber(frontend.last_corrected_imu_time),
      legacyCsvNumber(frontend.lidar_mean_scan_time),
      legacyCsvNumber(frontend.pending_lidar_end_time),
      legacyCsvInteger(frontend.scan_statistics_count),
      legacyCsvInteger(frontend.lidar_callback_count),
      legacyCsvInteger(frontend.imu_callback_count),
      legacyCsvInteger(frontend.lidar_queue.size()),
      legacyCsvInteger(queued_points),
      legacyCsvInteger(frontend.imu_queue.size()),
      "", "", "", "", "", "", "", ""});

  if (frame_ids.size() != frontend.lidar_queue.size() ||
      sample_ids.size() != frontend.imu_queue.size()) {
    throw std::runtime_error(
        "frontend identity count differs during serialization");
  }
  for (std::size_t index = 0;
       index < frontend.lidar_queue.size();
       ++index) {
    writer.write({
        legacyCsvInteger(snapshot_index),
        legacyCsvInteger(sync_index),
        legacyCsvInteger(event_index),
        stage, "lidar_queue", legacyCsvInteger(index), frame_ids[index],
        legacyCsvInteger(frontend.epoch_id),
        "", "", "", "", "", "", "", "", "", "", "", "", "", "", "",
        legacyCsvNumber(frontend.lidar_queue[index].begin_time_seconds),
        "", "", "", "", "", "", ""});
  }
  for (std::size_t index = 0;
       index < frontend.imu_queue.size();
       ++index) {
    const LegacyImuObservation& imu = frontend.imu_queue[index];
    writer.write({
        legacyCsvInteger(snapshot_index),
        legacyCsvInteger(sync_index),
        legacyCsvInteger(event_index),
        stage, "imu_queue", legacyCsvInteger(index), sample_ids[index],
        legacyCsvInteger(frontend.epoch_id),
        "", "", "", "", "", "", "", "", "", "", "", "", "", "", "",
        "",
        legacyCsvNumber(imu.timestamp_seconds),
        legacyCsvNumber(imu.linear_acceleration[0]),
        legacyCsvNumber(imu.linear_acceleration[1]),
        legacyCsvNumber(imu.linear_acceleration[2]),
        legacyCsvNumber(imu.angular_velocity[0]),
        legacyCsvNumber(imu.angular_velocity[1]),
        legacyCsvNumber(imu.angular_velocity[2])});
  }
}

// Writes startup and every post-action complete frontend state and queues.
void writeFrontendStates(
    const std::string& path,
    const LegacyReferenceRunResult& result) {
  LegacyCsvWriter writer(path);
  writer.write({
      "snapshot_index", "sync_index", "event_index", "stage",
      "record_kind", "queue_index", "source_id",
      "epoch_id",
      "lidar_pending", "self_sync_enabled", "self_sync_established",
      "fixed_offset", "self_sync_offset", "last_lidar_time",
      "last_corrected_imu_time", "lidar_mean_scan_time",
      "pending_lidar_end_time", "scan_statistics_count",
      "lidar_callback_count", "imu_callback_count",
      "queued_frame_count", "queued_point_count", "queued_imu_count",
      "lidar_begin_time", "imu_timestamp",
      "acc_x", "acc_y", "acc_z", "gyr_x", "gyr_y", "gyr_z"});
  writeFrontendSnapshot(
      writer, 0, -1, -1, "startup",
      result.startup_frontend, {}, {});
  for (std::size_t index = 0;
       index < result.actions.size();
       ++index) {
    const LegacyRecordedAction& record = result.actions[index];
    writeFrontendSnapshot(
        writer,
        index + 1,
        static_cast<std::int64_t>(record.sync_index),
        static_cast<std::int64_t>(record.event.event_index),
        "after_action",
        record.observation.frontend_after,
        record.frontend_frame_ids_after,
        record.frontend_sample_ids_after);
  }
}

}  // namespace

void writeLegacyReferenceTabularOutputs(
    const std::string& output_directory,
    const std::string& case_id,
    const LegacyReferenceRunResult& result) {
  const std::string prefix = case_id + "_";
  writeSteps(
      legacyOutputPath(output_directory, prefix + "steps.csv"),
      result);
  writeGroupImus(
      legacyOutputPath(output_directory, prefix + "group_imus.csv"),
      result);
  writeEkfStates(
      legacyOutputPath(output_directory, prefix + "ekf_states.csv"),
      result);
  writeEkfCovariances(
      legacyOutputPath(
          output_directory, prefix + "ekf_covariances.csv"),
      result);
  writeFrontendStates(
      legacyOutputPath(
          output_directory, prefix + "frontend_states.csv"),
      result);
}

}  // namespace test
}  // namespace fast_lio
