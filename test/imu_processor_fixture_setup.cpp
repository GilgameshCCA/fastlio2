#include "imu_processor_fixture_data_internal.hpp"

#include <cstddef>
#include <string>
#include <utility>
#include <vector>

namespace fast_lio {
namespace test_support {
namespace fixture_internal {

/**
 * Fixture setup and step-table parsing for direct IMU replay.
 *
 * This module owns only processor configuration, caller initial X/P, the
 * first-scan time, and ordered processor-call descriptors. It does not parse
 * numerical result oracles, construct clouds, run production code, or copy
 * processing formulas.
 */

// Loads processor configuration and caller-owned initial X/P from the TSV.
void loadInputConfiguration(
    const std::string& case_name,
    ImuProcessorFixture& fixture) {
  const FixtureRows rows =
      loadFixtureRows(case_name, ".input.tsv", '\t', false);
  bool saw_case = false;
  bool saw_noise = false;
  bool saw_extrinsic = false;
  bool saw_process_noise = false;
  bool saw_state = false;
  bool saw_covariance = false;
  for (const FixtureFields& fields : rows) {
    const std::string& record = fields.front();
    if (record == "case") {
      requireFieldCount(fields, 3, case_name, record);
      requireFixture(
          fields[1] == case_name &&
              fields[2] == "legacy_equivalence",
          case_name,
          "case identity changed");
      saw_case = true;
      continue;
    }
    if (record == "imu_noise") {
      requireFieldCount(fields, 13, case_name, record);
      parseArray(
          fields, 1, fixture.gyroscope_covariance,
          case_name, "gyroscope covariance");
      parseArray(
          fields, 4, fixture.accelerometer_covariance,
          case_name, "accelerometer covariance");
      parseArray(
          fields, 7, fixture.gyroscope_bias_covariance,
          case_name, "gyroscope-bias covariance");
      parseArray(
          fields, 10, fixture.accelerometer_bias_covariance,
          case_name, "accelerometer-bias covariance");
      saw_noise = true;
      continue;
    }
    if (record == "extrinsic") {
      requireFieldCount(fields, 13, case_name, record);
      parseArray(
          fields, 1, fixture.extrinsic_translation,
          case_name, "extrinsic translation");
      parseArray(
          fields, 4, fixture.extrinsic_rotation_row_major,
          case_name, "extrinsic rotation");
      saw_extrinsic = true;
      continue;
    }
    if (record == "process_noise_diagonal") {
      requireFieldCount(
          fields,
          1 + kFixtureProcessNoiseDimension,
          case_name,
          record);
      parseArray(
          fields, 1, fixture.process_noise_diagonal,
          case_name, "process-noise diagonal");
      saw_process_noise = true;
      continue;
    }
    if (record == "initial_state") {
      requireFieldCount(fields, 37, case_name, record);
      std::size_t offset = 1;
      parseArray(
          fields, offset, fixture.initial_filter.position,
          case_name, "initial position");
      offset += 3;
      parseArray(
          fields, offset, fixture.initial_filter.rotation_row_major,
          case_name, "initial rotation");
      offset += 9;
      parseArray(
          fields,
          offset,
          fixture.initial_filter.extrinsic_rotation_row_major,
          case_name,
          "initial extrinsic rotation");
      offset += 9;
      parseArray(
          fields, offset, fixture.initial_filter.extrinsic_translation,
          case_name, "initial extrinsic translation");
      offset += 3;
      parseArray(
          fields, offset, fixture.initial_filter.velocity,
          case_name, "initial velocity");
      offset += 3;
      parseArray(
          fields, offset, fixture.initial_filter.gyroscope_bias,
          case_name, "initial gyroscope bias");
      offset += 3;
      parseArray(
          fields, offset, fixture.initial_filter.accelerometer_bias,
          case_name, "initial accelerometer bias");
      offset += 3;
      parseArray(
          fields, offset, fixture.initial_filter.gravity,
          case_name, "initial gravity");
      saw_state = true;
      continue;
    }
    if (record != "initial_covariance_diagonal") {
      continue;
    }
    requireFieldCount(
        fields,
        1 + kFixtureStateDimension,
        case_name,
        record);
    for (std::size_t index = 0;
         index < kFixtureStateDimension;
         ++index) {
      fixture.initial_filter.covariance_row_major[
          index * kFixtureStateDimension + index] =
          parseDouble(
              fields[index + 1],
              case_name,
              "initial covariance");
    }
    saw_covariance = true;
  }

  requireFixture(
      saw_case && saw_noise && saw_extrinsic &&
          saw_process_noise && saw_state && saw_covariance,
      case_name,
      "input TSV is missing processor setup records");
}

// Loads first-scan timing and ordered processor-call descriptors.
std::vector<ProcessorCallDescriptor> loadStepCalls(
    const std::string& case_name,
    double& first_lidar_time_seconds) {
  const FixtureRows rows =
      loadFixtureRows(case_name, "_steps.csv", ',', true);
  std::vector<ProcessorCallDescriptor> calls;
  std::size_t expected_sync_index = 0;
  bool saw_first_scan = false;
  for (const FixtureFields& fields : rows) {
    requireFieldCount(fields, 30, case_name, "step");
    const std::size_t sync_index =
        parseSize(fields[0], case_name, "sync index");
    requireFixture(
        sync_index == expected_sync_index++,
        case_name,
        "step sync index is not contiguous");
    requireFixture(
        fields[3] == fields[4],
        case_name,
        "expected and actual legacy actions differ");

    if (fields[4] == "first_scan_continue") {
      requireFixture(
          !saw_first_scan &&
              parseBool(fields[6], case_name, "first-scan ready"),
          case_name,
          "first-scan row changed");
      first_lidar_time_seconds = parseDouble(
          fields[14], case_name, "first LiDAR time");
      saw_first_scan = true;
    }
    if (!parseBool(fields[8], case_name, "processor called")) {
      continue;
    }

    const bool expected_output =
        parseBool(fields[5], case_name, "expected output");
    const bool legacy_output =
        parseBool(fields[9], case_name, "legacy output");
    requireFixture(
        expected_output == legacy_output,
        case_name,
        "legacy output flag changed");
    ProcessorCallDescriptor call;
    call.sync_index = sync_index;
    call.event_index =
        parseSize(fields[1], case_name, "event index");
    call.call_index =
        parseSize(fields[10], case_name, "processor call index");
    call.frame_id = fields[11];
    requireFixture(
        parseBool(fields[12], case_name, "group epoch valid"),
        case_name,
        "processor call lacks a valid epoch");
    call.epoch_id = static_cast<std::uint64_t>(
        parseSize(fields[13], case_name, "group epoch"));
    call.lidar_begin_time =
        parseDouble(fields[14], case_name, "LiDAR begin");
    call.lidar_end_time =
        parseDouble(fields[15], case_name, "LiDAR end");
    call.imu_count =
        parseSize(fields[16], case_name, "group IMU count");
    call.point_count =
        parseSize(fields[17], case_name, "group point count");
    call.output_written = legacy_output;
    requireFixture(
        call.call_index == calls.size(),
        case_name,
        "processor call index is not contiguous");
    calls.push_back(std::move(call));
  }

  requireFixture(
      saw_first_scan && !calls.empty(),
      case_name,
      "step oracle lacks first-scan or processor rows");
  return calls;
}

}  // namespace fixture_internal
}  // namespace test_support
}  // namespace fast_lio
