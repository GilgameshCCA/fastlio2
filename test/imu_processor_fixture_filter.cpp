#include "imu_processor_fixture_data_internal.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <string>

namespace fast_lio {
namespace test_support {
namespace fixture_internal {
namespace {

/**
 * Complete EKF state and covariance oracle parsing.
 *
 * This module owns only named X fields and the long-form 23x23 P table. It
 * validates snapshot identity and matrix coverage without constructing an
 * IKFoM filter, running prediction, or depending on point-cloud records.
 */

// Loads every named state field before long-form covariance attachment.
SnapshotMap loadStateRows(const std::string& case_name) {
  const FixtureRows rows =
      loadFixtureRows(case_name, "_ekf_states.csv", ',', true);
  SnapshotMap snapshots;
  for (const FixtureFields& fields : rows) {
    requireFieldCount(fields, 40, case_name, "EKF state");
    SnapshotBuilder builder;
    builder.snapshot.snapshot_index =
        parseSize(fields[0], case_name, "snapshot index");
    builder.snapshot.sync_index =
        parseSigned(fields[1], case_name, "snapshot sync index");
    builder.snapshot.event_index =
        parseSigned(fields[2], case_name, "snapshot event index");
    builder.stage = fields[3];
    std::size_t offset = 4;
    parseArray(
        fields, offset, builder.snapshot.position,
        case_name, "position");
    offset += 3;
    parseArray(
        fields, offset, builder.snapshot.rotation_row_major,
        case_name, "rotation");
    offset += 9;
    parseArray(
        fields,
        offset,
        builder.snapshot.extrinsic_rotation_row_major,
        case_name,
        "extrinsic rotation");
    offset += 9;
    parseArray(
        fields, offset, builder.snapshot.extrinsic_translation,
        case_name, "extrinsic translation");
    offset += 3;
    parseArray(
        fields, offset, builder.snapshot.velocity,
        case_name, "velocity");
    offset += 3;
    parseArray(
        fields, offset, builder.snapshot.gyroscope_bias,
        case_name, "gyroscope bias");
    offset += 3;
    parseArray(
        fields, offset, builder.snapshot.accelerometer_bias,
        case_name, "accelerometer bias");
    offset += 3;
    parseArray(
        fields, offset, builder.snapshot.gravity,
        case_name, "gravity");

    requireFixture(
        builder.snapshot.snapshot_index == snapshots.size(),
        case_name,
        "EKF snapshot index is not contiguous");
    const bool inserted = snapshots.emplace(
        builder.snapshot.snapshot_index,
        std::move(builder)).second;
    requireFixture(inserted, case_name, "duplicate EKF snapshot");
  }
  requireFixture(
      !snapshots.empty(),
      case_name,
      "EKF state oracle is empty");
  return snapshots;
}

// Attaches all 529 covariance entries to matching state snapshots.
void loadCovarianceRows(
    const std::string& case_name,
    SnapshotMap& snapshots) {
  const FixtureRows rows = loadFixtureRows(
      case_name, "_ekf_covariances.csv", ',', true);
  for (const FixtureFields& fields : rows) {
    requireFieldCount(fields, 7, case_name, "EKF covariance");
    const std::size_t snapshot_index =
        parseSize(fields[0], case_name, "covariance snapshot");
    const auto snapshot = snapshots.find(snapshot_index);
    requireFixture(
        snapshot != snapshots.end(),
        case_name,
        "covariance references an unknown snapshot");
    SnapshotBuilder& builder = snapshot->second;
    requireFixture(
        parseSigned(fields[1], case_name, "covariance sync") ==
                builder.snapshot.sync_index &&
            parseSigned(fields[2], case_name, "covariance event") ==
                builder.snapshot.event_index &&
            fields[3] == builder.stage,
        case_name,
        "state and covariance snapshot identity differ");
    const std::size_t row =
        parseSize(fields[4], case_name, "covariance row");
    const std::size_t column =
        parseSize(fields[5], case_name, "covariance column");
    requireFixture(
        row < kFixtureStateDimension &&
            column < kFixtureStateDimension,
        case_name,
        "covariance index is out of range");
    const std::size_t flat =
        row * kFixtureStateDimension + column;
    requireFixture(
        !builder.covariance_seen[flat],
        case_name,
        "duplicate covariance entry");
    builder.snapshot.covariance_row_major[flat] =
        parseDouble(fields[6], case_name, "covariance value");
    builder.covariance_seen[flat] = true;
  }

  for (const auto& entry : snapshots) {
    requireFixture(
        std::all_of(
            entry.second.covariance_seen.begin(),
            entry.second.covariance_seen.end(),
            [](bool seen) { return seen; }),
        case_name,
        "covariance snapshot is incomplete");
  }
}

}  // namespace

// Loads every named state and all 529 covariance entries per snapshot.
SnapshotMap loadFilterSnapshots(const std::string& case_name) {
  SnapshotMap snapshots = loadStateRows(case_name);
  loadCovarianceRows(case_name, snapshots);
  return snapshots;
}

// Finds the unique state snapshot belonging to one sync/event pair.
const SnapshotBuilder& findSnapshot(
    const SnapshotMap& snapshots,
    std::int64_t sync_index,
    std::int64_t event_index,
    const std::string& case_name) {
  const SnapshotBuilder* found = nullptr;
  for (const auto& entry : snapshots) {
    const SnapshotBuilder& candidate = entry.second;
    if (candidate.snapshot.sync_index != sync_index ||
        candidate.snapshot.event_index != event_index) {
      continue;
    }
    requireFixture(
        found == nullptr,
        case_name,
        "duplicate state snapshot identity");
    found = &candidate;
  }
  requireFixture(
      found != nullptr,
      case_name,
      "state snapshot identity is missing");
  return *found;
}

}  // namespace fixture_internal
}  // namespace test_support
}  // namespace fast_lio
