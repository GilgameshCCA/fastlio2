#include "imu_processor_fixture_data.hpp"

#include "imu_processor_fixture_data_internal.hpp"

#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>

namespace fast_lio {
namespace test_support {
namespace fixture_internal {
namespace {

// Splits one stable unquoted TSV or CSV row.
FixtureFields split(
    const std::string& line,
    char delimiter) {
  FixtureFields fields;
  std::istringstream stream(line);
  std::string field;
  while (std::getline(stream, field, delimiter)) {
    fields.push_back(field);
  }
  return fields;
}

}  // namespace

// Stops loading with one case-scoped fixture diagnostic.
void requireFixture(
    bool condition,
    const std::string& case_name,
    const std::string& message) {
  if (!condition) {
    throw std::runtime_error(case_name + ": " + message);
  }
}

// Loads and splits one fixed table, optionally discarding its header.
FixtureRows loadFixtureRows(
    const std::string& case_name,
    const std::string& suffix,
    char delimiter,
    bool has_header) {
  std::ifstream input(case_name + suffix);
  requireFixture(
      input.is_open(),
      case_name,
      "cannot open " + suffix);

  std::string line;
  if (has_header) {
    requireFixture(
        static_cast<bool>(std::getline(input, line)),
        case_name,
        suffix + " has no header");
  }
  FixtureRows rows;
  while (std::getline(input, line)) {
    if (!line.empty()) {
      rows.push_back(split(line, delimiter));
    }
  }
  return rows;
}

// Requires an oracle row to match its fixed schema exactly.
void requireFieldCount(
    const FixtureFields& fields,
    std::size_t expected,
    const std::string& case_name,
    const std::string& record_name) {
  requireFixture(
      fields.size() == expected,
      case_name,
      record_name + " field count changed");
}

// Parses one finite fixture scalar.
double parseDouble(
    const std::string& text,
    const std::string& case_name,
    const std::string& field_name) {
  const double value = std::stod(text);
  requireFixture(
      std::isfinite(value),
      case_name,
      field_name + " is not finite");
  return value;
}

// Parses one finite fixture float without changing stored precision.
float parseFloat(
    const std::string& text,
    const std::string& case_name,
    const std::string& field_name) {
  const double parsed = parseDouble(text, case_name, field_name);
  requireFixture(
      std::abs(parsed) <=
          static_cast<double>(std::numeric_limits<float>::max()),
      case_name,
      field_name + " is outside float range");
  return static_cast<float>(parsed);
}

// Parses one nonnegative platform-sized integer.
std::size_t parseSize(
    const std::string& text,
    const std::string& case_name,
    const std::string& field_name) {
  try {
    return static_cast<std::size_t>(std::stoull(text));
  } catch (const std::exception&) {
    throw std::runtime_error(
        case_name + ": invalid " + field_name);
  }
}

// Parses one signed index used by startup sentinel rows.
std::int64_t parseSigned(
    const std::string& text,
    const std::string& case_name,
    const std::string& field_name) {
  try {
    return static_cast<std::int64_t>(std::stoll(text));
  } catch (const std::exception&) {
    throw std::runtime_error(
        case_name + ": invalid " + field_name);
  }
}

// Parses one fixed zero-or-one boolean.
bool parseBool(
    const std::string& text,
    const std::string& case_name,
    const std::string& field_name) {
  requireFixture(
      text == "0" || text == "1",
      case_name,
      field_name + " is not 0 or 1");
  return text == "1";
}

}  // namespace fixture_internal

// Loads one immutable legacy-equivalence fixture for direct processor replay.
ImuProcessorFixture loadImuProcessorFixture(
    const std::string& case_name) {
  using namespace fixture_internal;
  requireFixture(
      case_name == "legacy_stationary_initialization" ||
          case_name == "legacy_motion_nonidentity_extrinsic",
      case_name,
      "unsupported IMU processor fixture");

  ImuProcessorFixture fixture;
  fixture.case_name = case_name;
  loadInputConfiguration(case_name, fixture);
  const core::test::FrontendFixture frontend =
      core::test::loadFrontendFixture(case_name);
  const std::vector<ProcessorCallDescriptor> descriptors =
      loadStepCalls(case_name, fixture.first_lidar_time_seconds);
  const SnapshotMap snapshots = loadFilterSnapshots(case_name);
  const SnapshotBuilder& startup =
      findSnapshot(snapshots, -1, -1, case_name);
  requireFixture(
      startup.stage == "startup",
      case_name,
      "startup snapshot stage changed");
  fixture.expected_startup_filter = startup.snapshot;

  const CloudMap clouds = loadProcessorClouds(case_name);
  assembleCalls(
      case_name,
      frontend,
      descriptors,
      snapshots,
      clouds,
      fixture);
  return fixture;
}

}  // namespace test_support
}  // namespace fast_lio
