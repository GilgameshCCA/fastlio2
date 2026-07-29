#include "sensor_frontend_fixture_data.hpp"

#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace fast_lio {
namespace core {
namespace test {
namespace {

// Stops fixture loading with one case-scoped diagnostic.
void require(
    bool condition,
    const std::string& case_name,
    const std::string& message) {
  if (!condition) {
    throw std::runtime_error(case_name + ": " + message);
  }
}

// Splits one stable tabular fixture row without interpreting quoting.
std::vector<std::string> split(
    const std::string& line, char delimiter) {
  std::vector<std::string> fields;
  std::istringstream stream(line);
  std::string field;
  while (std::getline(stream, field, delimiter)) {
    fields.push_back(field);
  }
  return fields;
}

// Parses one fixture integer into the platform-independent size domain.
std::size_t parseSize(const std::string& text) {
  return static_cast<std::size_t>(std::stoull(text));
}

// Parses one fixture epoch identifier.
std::uint64_t parseEpoch(const std::string& text) {
  return static_cast<std::uint64_t>(std::stoull(text));
}

// Requires a stable row to contain every field used by this replay slice.
void requireFields(
    const std::vector<std::string>& fields,
    std::size_t required,
    const std::string& case_name,
    const std::string& record_name) {
  require(
      fields.size() >= required,
      case_name,
      record_name + " has too few fields");
}

// Returns one empty event with every aggregate field initialized.
FixtureEvent makeEvent(
    FixtureEventKind kind,
    std::size_t event_index,
    std::string source_id) {
  return FixtureEvent{
      kind,
      event_index,
      std::move(source_id),
      Mid360Frame{0.0, {}},
      ImuSample{0.0, {}, {}},
      0,
      {}};
}

// Loads public frontend configuration and ordered input events from one TSV.
FrontendFixture loadInput(const std::string& case_name) {
  const std::string path = case_name + ".input.tsv";
  std::ifstream input(path);
  require(input.is_open(), case_name, "cannot open " + path);

  FrontendFixture fixture{
      SensorFrontendConfig{{false, 4, 0.01, 1}}, {}, {}, {}};
  std::string line;
  while (std::getline(input, line)) {
    const std::vector<std::string> fields = split(line, '\t');
    if (fields.empty()) {
      continue;
    }

    const std::string& record = fields[0];
    if (record == "preprocess") {
      requireFields(fields, 5, case_name, record);
      fixture.config.preprocessing = Mid360PreprocessorConfig{
          parseSize(fields[1]) != 0,
          static_cast<int>(parseSize(fields[2])),
          std::stod(fields[3]),
          static_cast<int>(parseSize(fields[4]))};
      continue;
    }
    if (record == "time") {
      requireFields(fields, 3, case_name, record);
      fixture.config.self_sync_enabled = parseSize(fields[1]) != 0;
      fixture.config.fixed_lidar_to_imu_offset_seconds =
          std::stod(fields[2]);
      continue;
    }
    if (record == "capacity") {
      requireFields(fields, 5, case_name, record);
      fixture.config.max_lidar_frames_including_pending =
          parseSize(fields[1]);
      fixture.config.max_points_per_frame = parseSize(fields[2]);
      fixture.config.max_points_including_pending =
          parseSize(fields[3]);
      fixture.config.max_imu_samples = parseSize(fields[4]);
      continue;
    }
    if (record == "event_lidar") {
      requireFields(fields, 5, case_name, record);
      FixtureEvent event = makeEvent(
          FixtureEventKind::kLidar,
          parseSize(fields[1]),
          fields[2]);
      event.lidar.timestamp_seconds = std::stod(fields[3]);
      event.declared_source_points = parseSize(fields[4]);
      fixture.events.push_back(std::move(event));
      continue;
    }
    if (record == "point") {
      requireFields(fields, 9, case_name, record);
      require(
          !fixture.events.empty() &&
              fixture.events.back().kind == FixtureEventKind::kLidar,
          case_name,
          "point is not attached to a LiDAR event");
      FixtureEvent& event = fixture.events.back();
      require(
          parseSize(fields[1]) == event.lidar.points.size(),
          case_name,
          "LiDAR point index changed");
      event.lidar.points.push_back(Mid360Point{
          static_cast<float>(std::stod(fields[2])),
          static_cast<float>(std::stod(fields[3])),
          static_cast<float>(std::stod(fields[4])),
          static_cast<std::uint8_t>(parseSize(fields[5])),
          static_cast<std::uint8_t>(parseSize(fields[6])),
          static_cast<std::uint8_t>(parseSize(fields[7])),
          static_cast<std::uint32_t>(parseSize(fields[8]))});
      continue;
    }
    if (record == "expected_preprocessed") {
      requireFields(fields, 2, case_name, record);
      require(
          !fixture.events.empty() &&
              fixture.events.back().kind == FixtureEventKind::kLidar,
          case_name,
          "preprocessed indices are not attached to a LiDAR event");
      FixtureEvent& event = fixture.events.back();
      const std::size_t expected_count = parseSize(fields[1]);
      require(
          fields.size() == expected_count + 2,
          case_name,
          "preprocessed point count changed");
      for (std::size_t index = 0; index < expected_count; ++index) {
        const std::size_t source_index = parseSize(fields[index + 2]);
        require(
            source_index < event.lidar.points.size(),
            case_name,
            "preprocessed source index is out of range");
        event.expected_preprocessed_indices.push_back(source_index);
      }
      continue;
    }
    if (record == "event_imu") {
      requireFields(fields, 10, case_name, record);
      FixtureEvent event = makeEvent(
          FixtureEventKind::kImu,
          parseSize(fields[1]),
          fields[2]);
      event.imu = ImuSample{
          std::stod(fields[3]),
          {std::stod(fields[4]), std::stod(fields[5]),
           std::stod(fields[6])},
          {std::stod(fields[7]), std::stod(fields[8]),
           std::stod(fields[9])}};
      fixture.raw_imu_times.emplace(
          event.source_id, event.imu.raw_timestamp_seconds);
      fixture.events.push_back(std::move(event));
      continue;
    }
    if (record == "event_sync") {
      requireFields(fields, 3, case_name, record);
      fixture.events.push_back(makeEvent(
          FixtureEventKind::kSync,
          parseSize(fields[1]),
          fields[2]));
      continue;
    }
    if (record == "end") {
      break;
    }
  }

  for (const FixtureEvent& event : fixture.events) {
    if (event.kind != FixtureEventKind::kLidar) {
      continue;
    }
    require(
        event.lidar.points.size() == event.declared_source_points,
        case_name,
        "LiDAR source-point count changed");
  }
  return fixture;
}

// Loads the frontend-observable columns from the legacy step oracle.
void loadExpectedSyncs(
    const std::string& case_name, FrontendFixture& fixture) {
  const std::string path = case_name + "_steps.csv";
  std::ifstream input(path);
  require(input.is_open(), case_name, "cannot open " + path);

  std::string line;
  require(
      static_cast<bool>(std::getline(input, line)),
      case_name,
      "step oracle has no header");
  while (std::getline(input, line)) {
    const std::vector<std::string> fields = split(line, ',');
    requireFields(fields, 18, case_name, "step");
    require(
        parseSize(fields[0]) == fixture.expected_syncs.size(),
        case_name,
        "sync index is not contiguous");
    fixture.expected_syncs.push_back(ExpectedSync{
        parseSize(fields[1]),
        fields[6] == "1",
        fields[11],
        parseEpoch(fields[13]),
        std::stod(fields[14]),
        std::stod(fields[15]),
        parseSize(fields[16]),
        parseSize(fields[17]),
        {}});
  }
}

// Loads corrected timestamps and IMU payloads for each ready legacy group.
void loadExpectedGroupedImu(
    const std::string& case_name, FrontendFixture& fixture) {
  const std::string path = case_name + "_group_imus.csv";
  std::ifstream input(path);
  require(input.is_open(), case_name, "cannot open " + path);

  std::string line;
  require(
      static_cast<bool>(std::getline(input, line)),
      case_name,
      "grouped-IMU oracle has no header");
  while (std::getline(input, line)) {
    const std::vector<std::string> fields = split(line, ',');
    requireFields(fields, 11, case_name, "grouped IMU");
    const std::size_t sync_index = parseSize(fields[0]);
    require(
        sync_index < fixture.expected_syncs.size(),
        case_name,
        "grouped IMU references an unknown sync");
    ExpectedSync& sync = fixture.expected_syncs[sync_index];
    require(
        parseSize(fields[1]) == sync.event_index,
        case_name,
        "grouped IMU event index changed");
    require(
        parseSize(fields[2]) == sync.imu_samples.size(),
        case_name,
        "grouped IMU index is not contiguous");
    sync.imu_samples.push_back(ExpectedGroupedImu{
        fields[3],
        std::stod(fields[4]),
        {std::stod(fields[5]), std::stod(fields[6]),
         std::stod(fields[7])},
        {std::stod(fields[8]), std::stod(fields[9]),
         std::stod(fields[10])}});
  }

  for (const ExpectedSync& sync : fixture.expected_syncs) {
    require(
        sync.imu_samples.size() == sync.imu_count,
        case_name,
        "step and grouped-IMU counts disagree");
  }
}

}  // namespace

// Loads the complete frontend replay slice for one stable V1 fixture.
FrontendFixture loadFrontendFixture(const std::string& case_name) {
  FrontendFixture fixture = loadInput(case_name);
  loadExpectedSyncs(case_name, fixture);
  loadExpectedGroupedImu(case_name, fixture);
  return fixture;
}

}  // namespace test
}  // namespace core
}  // namespace fast_lio
