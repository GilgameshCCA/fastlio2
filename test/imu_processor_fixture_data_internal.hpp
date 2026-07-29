#ifndef FAST_LIO_TEST_IMU_PROCESSOR_FIXTURE_DATA_INTERNAL_HPP
#define FAST_LIO_TEST_IMU_PROCESSOR_FIXTURE_DATA_INTERNAL_HPP

#include "imu_processor_fixture_data.hpp"
#include "sensor_frontend_fixture_data.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <string>
#include <tuple>
#include <vector>

namespace fast_lio {
namespace test_support {
namespace fixture_internal {

/**
 * Shared implementation contract for the task-4.3 fixture loader.
 *
 * This build-tree-only header connects three narrow parsing modules:
 * setup/steps, complete EKF snapshots, and point-cloud assembly. It exposes
 * only value records and read-only loader functions needed to assemble the
 * public ImuProcessorFixture.
 *
 * Production code must not include this header. These declarations must not
 * grow into a general CSV API, duplicate processing formulas, mutate fixture
 * files, or restore the deleted legacy fixture framework.
 */

// One split row and one complete in-memory fixed table.
using FixtureFields = std::vector<std::string>;
using FixtureRows = std::vector<FixtureFields>;

// Minimal processor-call columns retained from one legacy step row.
struct ProcessorCallDescriptor {
  std::size_t sync_index = 0;
  std::size_t event_index = 0;
  std::size_t call_index = 0;
  std::uint64_t epoch_id = 0;
  std::string frame_id;
  double lidar_begin_time = 0.0;
  double lidar_end_time = 0.0;
  std::size_t imu_count = 0;
  std::size_t point_count = 0;
  bool output_written = false;
};

// One state row plus coverage flags for its long-form covariance rows.
struct SnapshotBuilder {
  ImuFixtureFilterSnapshot snapshot;
  std::string stage;
  std::array<
      bool,
      kFixtureStateDimension * kFixtureStateDimension>
      covariance_seen{};
};

// Complete ordered collection of fixed EKF snapshots.
using SnapshotMap = std::map<std::size_t, SnapshotBuilder>;

// Stable identity of one selected group or processor-output cloud.
struct CloudKey {
  std::size_t snapshot_index = 0;
  std::string kind;
  std::string scope;
  std::size_t cloud_index = 0;

  // Orders keys for deterministic point/metadata table assembly.
  bool operator<(const CloudKey& other) const {
    return std::tie(
               snapshot_index, kind, scope, cloud_index) <
        std::tie(
               other.snapshot_index,
               other.kind,
               other.scope,
               other.cloud_index);
  }
};

// One cloud under construction from separate point and metadata tables.
struct CloudBuilder {
  std::int64_t sync_index = -1;
  std::int64_t event_index = -1;
  std::string frame_id;
  core::ImuPointCloud cloud;
  bool identity_present = false;
  bool metadata_present = false;
  std::size_t metadata_point_count = 0;
};

// Complete selected-cloud collection keyed by immutable table identity.
using CloudMap = std::map<CloudKey, CloudBuilder>;

// Stops loading with one case-scoped fixture diagnostic.
void requireFixture(
    bool condition,
    const std::string& case_name,
    const std::string& message);

// Loads and splits one fixed table, optionally discarding its header.
FixtureRows loadFixtureRows(
    const std::string& case_name,
    const std::string& suffix,
    char delimiter,
    bool has_header);

// Requires an oracle row to match its fixed schema exactly.
void requireFieldCount(
    const FixtureFields& fields,
    std::size_t expected,
    const std::string& case_name,
    const std::string& record_name);

// Parses one finite fixture scalar.
double parseDouble(
    const std::string& text,
    const std::string& case_name,
    const std::string& field_name);

// Parses one finite fixture float without changing stored precision.
float parseFloat(
    const std::string& text,
    const std::string& case_name,
    const std::string& field_name);

// Parses one nonnegative platform-sized integer.
std::size_t parseSize(
    const std::string& text,
    const std::string& case_name,
    const std::string& field_name);

// Parses one signed index used by startup sentinel rows.
std::int64_t parseSigned(
    const std::string& text,
    const std::string& case_name,
    const std::string& field_name);

// Parses one fixed zero-or-one boolean.
bool parseBool(
    const std::string& text,
    const std::string& case_name,
    const std::string& field_name);

// Parses consecutive finite doubles into one fixed-size array.
template <std::size_t Size>
void parseArray(
    const FixtureFields& fields,
    std::size_t offset,
    std::array<double, Size>& output,
    const std::string& case_name,
    const std::string& field_name) {
  for (std::size_t index = 0; index < Size; ++index) {
    output[index] = parseDouble(
        fields[offset + index], case_name, field_name);
  }
}

// Loads processor configuration and caller-owned initial X/P.
void loadInputConfiguration(
    const std::string& case_name,
    ImuProcessorFixture& fixture);

// Loads first-scan timing and ordered processor-call descriptors.
std::vector<ProcessorCallDescriptor> loadStepCalls(
    const std::string& case_name,
    double& first_lidar_time_seconds);

// Loads every named state and all 529 covariance entries per snapshot.
SnapshotMap loadFilterSnapshots(const std::string& case_name);

// Finds the unique state snapshot belonging to one sync/event pair.
const SnapshotBuilder& findSnapshot(
    const SnapshotMap& snapshots,
    std::int64_t sync_index,
    std::int64_t event_index,
    const std::string& case_name);

// Loads semantic points and complete metadata for selected replay clouds.
CloudMap loadProcessorClouds(const std::string& case_name);

// Combines frontend grouping values with state and cloud oracle records.
void assembleCalls(
    const std::string& case_name,
    const core::test::FrontendFixture& frontend,
    const std::vector<ProcessorCallDescriptor>& descriptors,
    const SnapshotMap& snapshots,
    const CloudMap& clouds,
    ImuProcessorFixture& fixture);

}  // namespace fixture_internal
}  // namespace test_support
}  // namespace fast_lio

#endif  // FAST_LIO_TEST_IMU_PROCESSOR_FIXTURE_DATA_INTERNAL_HPP
