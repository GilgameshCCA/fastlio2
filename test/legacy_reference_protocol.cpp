#include "legacy_reference_protocol.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iterator>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

/**
 * Implementation of the strict legacy reference input protocol.
 *
 * This module owns only byte/line/token validation and conversion into
 * test-only value types. It must not call the legacy frontend or write fixture
 * outputs; those responsibilities belong to the runner and output modules.
 */
namespace fast_lio {
namespace test {
namespace {

// One parsed input line with its one-based source line number.
struct ProtocolLine {
  std::size_t number = 0;
  std::vector<std::string> fields;
};

// Adds a line-number prefix to one protocol validation error.
std::runtime_error lineError(
    const ProtocolLine& line,
    const std::string& message) {
  return std::runtime_error(
      "protocol line " + std::to_string(line.number) + ": " + message);
}

// Reports whether a byte string is well-formed UTF-8 without a BOM.
bool isStrictUtf8(const std::string& text) {
  if (text.size() >= 3 &&
      static_cast<unsigned char>(text[0]) == 0xEF &&
      static_cast<unsigned char>(text[1]) == 0xBB &&
      static_cast<unsigned char>(text[2]) == 0xBF) {
    return false;
  }
  std::size_t index = 0;
  while (index < text.size()) {
    const unsigned char lead =
        static_cast<unsigned char>(text[index]);
    if (lead <= 0x7F) {
      ++index;
      continue;
    }

    std::size_t continuation_count = 0;
    std::uint32_t value = 0;
    if (lead >= 0xC2 && lead <= 0xDF) {
      continuation_count = 1;
      value = lead & 0x1F;
    } else if (lead >= 0xE0 && lead <= 0xEF) {
      continuation_count = 2;
      value = lead & 0x0F;
    } else if (lead >= 0xF0 && lead <= 0xF4) {
      continuation_count = 3;
      value = lead & 0x07;
    } else {
      return false;
    }
    if (index + continuation_count >= text.size()) {
      return false;
    }
    for (std::size_t offset = 1;
         offset <= continuation_count;
         ++offset) {
      const unsigned char byte =
          static_cast<unsigned char>(text[index + offset]);
      if ((byte & 0xC0) != 0x80) {
        return false;
      }
      value = (value << 6) | (byte & 0x3F);
    }
    const bool overlong_three_byte =
        continuation_count == 2 && value < 0x800;
    const bool overlong_four_byte =
        continuation_count == 3 && value < 0x10000;
    const bool surrogate =
        value >= 0xD800 && value <= 0xDFFF;
    const bool beyond_unicode =
        continuation_count == 3 && value > 0x10FFFF;
    if (overlong_three_byte || overlong_four_byte ||
        surrogate || beyond_unicode) {
      return false;
    }
    index += continuation_count + 1;
  }
  return true;
}

// Guards the strict UTF-8 validator against overlong and invalid code points.
void verifyUtf8ValidatorContract() {
  const std::string valid_three_byte{"\xE2\x82\xAC", 3};
  const std::string overlong_three_byte{"\xE0\x80\xAF", 3};
  const std::string overlong_four_byte{"\xF0\x80\x80\xAF", 4};
  const std::string surrogate{"\xED\xA0\x80", 3};
  const std::string beyond_unicode{"\xF4\x90\x80\x80", 4};
  if (!isStrictUtf8(valid_three_byte) ||
      isStrictUtf8(overlong_three_byte) ||
      isStrictUtf8(overlong_four_byte) ||
      isStrictUtf8(surrogate) ||
      isStrictUtf8(beyond_unicode)) {
    throw std::logic_error("strict UTF-8 validator invariant failed");
  }
}

// Splits one tab-separated protocol line while preserving empty fields.
std::vector<std::string> splitTabs(const std::string& input) {
  std::vector<std::string> fields;
  std::size_t begin = 0;
  while (true) {
    const std::size_t tab = input.find('\t', begin);
    if (tab == std::string::npos) {
      fields.push_back(input.substr(begin));
      return fields;
    }
    fields.push_back(input.substr(begin, tab - begin));
    begin = tab + 1;
  }
}

// Reads and validates the protocol's encoding and physical line format.
std::vector<ProtocolLine> readProtocolLines(const std::string& path) {
  std::ifstream input(path, std::ios::binary);
  if (!input) {
    throw std::runtime_error("cannot open protocol: " + path);
  }
  const std::string text{
      std::istreambuf_iterator<char>(input),
      std::istreambuf_iterator<char>()};
  if (text.empty() || text.back() != '\n') {
    throw std::runtime_error(
        "protocol must be nonempty and end with LF");
  }
  if (text.find('\r') != std::string::npos) {
    throw std::runtime_error("protocol contains a CR byte");
  }
  if (!isStrictUtf8(text)) {
    throw std::runtime_error(
        "protocol is not strict UTF-8 or contains a BOM");
  }

  std::vector<ProtocolLine> lines;
  std::size_t begin = 0;
  std::size_t line_number = 1;
  while (begin < text.size()) {
    const std::size_t end = text.find('\n', begin);
    const std::string physical = text.substr(begin, end - begin);
    if (physical.empty()) {
      throw std::runtime_error(
          "protocol line " + std::to_string(line_number) +
          ": blank lines are forbidden");
    }
    lines.push_back(
        ProtocolLine{line_number, splitTabs(physical)});
    begin = end + 1;
    ++line_number;
  }
  return lines;
}

// Rejects a record whose name or exact field count differs.
void requireRecord(
    const ProtocolLine& line,
    const std::string& name,
    std::size_t field_count) {
  if (line.fields.size() != field_count ||
      line.fields.front() != name) {
    throw lineError(
        line,
        "expected " + name + " with " +
            std::to_string(field_count) + " fields");
  }
}

// Parses one finite floating-point token using the classic locale.
double parseDouble(
    const ProtocolLine& line,
    std::size_t field_index) {
  const std::string& token = line.fields.at(field_index);
  std::istringstream stream(token);
  stream.imbue(std::locale::classic());
  stream >> std::noskipws;
  double value = 0.0;
  stream >> value;
  if (!stream || stream.peek() != std::char_traits<char>::eof() ||
      !std::isfinite(value)) {
    throw lineError(line, "invalid finite floating-point field");
  }
  return value;
}

// Parses one unsigned integer token with a caller-provided upper bound.
std::uint64_t parseUnsigned(
    const ProtocolLine& line,
    std::size_t field_index,
    std::uint64_t maximum =
        std::numeric_limits<std::uint64_t>::max()) {
  const std::string& token = line.fields.at(field_index);
  if (token.empty() ||
      !std::all_of(
          token.begin(), token.end(),
          [](unsigned char byte) {
            return byte >= '0' && byte <= '9';
          })) {
    throw lineError(line, "invalid unsigned integer field");
  }
  std::istringstream stream(token);
  stream.imbue(std::locale::classic());
  std::uint64_t value = 0;
  stream >> value;
  if (!stream || stream.peek() != std::char_traits<char>::eof() ||
      value > maximum) {
    throw lineError(line, "unsigned integer field is out of range");
  }
  return value;
}

// Parses one nonnegative int token without implementation-dependent overflow.
int parseNonnegativeInt(
    const ProtocolLine& line,
    std::size_t field_index) {
  return static_cast<int>(parseUnsigned(
      line,
      field_index,
      static_cast<std::uint64_t>(
          std::numeric_limits<int>::max())));
}

// Parses one protocol boolean, accepting only exact 0 or 1.
bool parseBool(
    const ProtocolLine& line,
    std::size_t field_index) {
  return parseUnsigned(line, field_index, 1) == 1;
}

// Parses one nonempty identifier; case IDs additionally remain filename-safe.
std::string parseIdentifier(
    const ProtocolLine& line,
    std::size_t field_index,
    bool filename_safe) {
  const std::string& value = line.fields.at(field_index);
  if (value.empty()) {
    throw lineError(line, "identifier must not be empty");
  }
  if (filename_safe &&
      !std::all_of(
          value.begin(), value.end(),
          [](unsigned char byte) {
            return (byte >= 'a' && byte <= 'z') ||
                (byte >= 'A' && byte <= 'Z') ||
                (byte >= '0' && byte <= '9') ||
                byte == '_' || byte == '-';
          })) {
    throw lineError(
        line,
        "case identifier must contain only ASCII letters, digits, _ or -");
  }
  return value;
}

// Parses consecutive finite doubles into one fixed-size destination array.
template <std::size_t Size>
void parseDoubleArray(
    const ProtocolLine& line,
    std::size_t first_field,
    std::array<double, Size>& output) {
  for (std::size_t index = 0; index < Size; ++index) {
    output[index] = parseDouble(line, first_field + index);
  }
}

// Parses one expected observable coordinator action.
LegacyCoordinatorAction parseAction(
    const ProtocolLine& line,
    std::size_t field_index) {
  const std::string& token = line.fields.at(field_index);
  if (token == "not_ready") {
    return LegacyCoordinatorAction::kNotReady;
  }
  if (token == "first_scan_continue") {
    return LegacyCoordinatorAction::kFirstScanContinue;
  }
  if (token == "processor_called") {
    return LegacyCoordinatorAction::kProcessorCalled;
  }
  throw lineError(line, "unknown expected coordinator action");
}

// Parses one finite double whose value can be represented as a float.
float parseFiniteFloat(
    const ProtocolLine& line,
    std::size_t field_index) {
  const double value = parseDouble(line, field_index);
  if (std::abs(value) > std::numeric_limits<float>::max()) {
    throw lineError(line, "floating field exceeds float range");
  }
  return static_cast<float>(value);
}

// Consumes one line or reports an unexpected end of protocol.
const ProtocolLine& takeLine(
    const std::vector<ProtocolLine>& lines,
    std::size_t& cursor) {
  if (cursor >= lines.size()) {
    throw std::runtime_error("unexpected end of protocol");
  }
  return lines[cursor++];
}

// Parses the fixed configuration prefix of one protocol case.
LegacyReferenceProtocolCase parseConfigurationPrefix(
    const std::vector<ProtocolLine>& lines,
    std::size_t& cursor) {
  LegacyReferenceProtocolCase fixture;

  const ProtocolLine& schema = takeLine(lines, cursor);
  requireRecord(schema, "schema", 2);
  if (schema.fields[1] != kLegacyReferenceProtocolSchema) {
    throw lineError(schema, "unsupported schema");
  }

  const ProtocolLine& case_line = takeLine(lines, cursor);
  requireRecord(case_line, "case", 3);
  fixture.case_id = parseIdentifier(case_line, 1, true);
  if (case_line.fields[2] != "legacy_equivalence") {
    throw lineError(
        case_line,
        "legacy runner accepts only legacy_equivalence");
  }

  const ProtocolLine& preprocess = takeLine(lines, cursor);
  requireRecord(preprocess, "preprocess", 5);
  fixture.configuration.preprocess.feature_enabled =
      parseBool(preprocess, 1);
  fixture.configuration.preprocess.scan_lines =
      parseNonnegativeInt(preprocess, 2);
  fixture.configuration.preprocess.blind_metres =
      parseDouble(preprocess, 3);
  fixture.configuration.preprocess.point_filter_num =
      parseNonnegativeInt(preprocess, 4);

  const ProtocolLine& time = takeLine(lines, cursor);
  requireRecord(time, "time", 3);
  fixture.configuration.self_sync_enabled = parseBool(time, 1);
  fixture.configuration.fixed_lidar_to_imu_offset_seconds =
      parseDouble(time, 2);

  const ProtocolLine& capacity = takeLine(lines, cursor);
  requireRecord(capacity, "capacity", 5);
  LegacyCapacityConfiguration& output =
      fixture.configuration.capacity;
  output.lidar_frames_including_pending =
      static_cast<std::size_t>(parseUnsigned(capacity, 1));
  output.points_per_frame =
      static_cast<std::size_t>(parseUnsigned(capacity, 2));
  output.total_points_including_pending =
      static_cast<std::size_t>(parseUnsigned(capacity, 3));
  output.imu_samples =
      static_cast<std::size_t>(parseUnsigned(capacity, 4));

  const ProtocolLine& noise = takeLine(lines, cursor);
  requireRecord(noise, "imu_noise", 13);
  parseDoubleArray(
      noise, 1, fixture.configuration.imu_noise.gyroscope);
  parseDoubleArray(
      noise, 4, fixture.configuration.imu_noise.accelerometer);
  parseDoubleArray(
      noise, 7, fixture.configuration.imu_noise.gyroscope_bias);
  parseDoubleArray(
      noise, 10, fixture.configuration.imu_noise.accelerometer_bias);

  const ProtocolLine& extrinsic = takeLine(lines, cursor);
  requireRecord(extrinsic, "extrinsic", 13);
  parseDoubleArray(
      extrinsic, 1, fixture.configuration.extrinsic_translation);
  parseDoubleArray(
      extrinsic,
      4,
      fixture.configuration.extrinsic_rotation_row_major);

  const ProtocolLine& process_noise = takeLine(lines, cursor);
  requireRecord(
      process_noise,
      "process_noise_diagonal",
      1 + kLegacyProcessNoiseDimension);
  parseDoubleArray(
      process_noise,
      1,
      fixture.configuration.process_noise_diagonal);

  const ProtocolLine& state = takeLine(lines, cursor);
  requireRecord(state, "initial_state", 37);
  std::size_t field = 1;
  parseDoubleArray(
      state, field, fixture.configuration.initial_state.position);
  field += 3;
  parseDoubleArray(
      state,
      field,
      fixture.configuration.initial_state.rotation_row_major);
  field += 9;
  parseDoubleArray(
      state,
      field,
      fixture.configuration.initial_state
          .extrinsic_rotation_row_major);
  field += 9;
  parseDoubleArray(
      state,
      field,
      fixture.configuration.initial_state.extrinsic_translation);
  field += 3;
  parseDoubleArray(
      state, field, fixture.configuration.initial_state.velocity);
  field += 3;
  parseDoubleArray(
      state,
      field,
      fixture.configuration.initial_state.gyroscope_bias);
  field += 3;
  parseDoubleArray(
      state,
      field,
      fixture.configuration.initial_state.accelerometer_bias);
  field += 3;
  parseDoubleArray(
      state, field, fixture.configuration.initial_state.gravity);

  const ProtocolLine& covariance = takeLine(lines, cursor);
  requireRecord(
      covariance,
      "initial_covariance_diagonal",
      1 + kLegacyStateCovarianceDimension);
  parseDoubleArray(
      covariance,
      1,
      fixture.configuration.initial_covariance_diagonal);
  return fixture;
}

// Parses the explicit logical startup state records.
void parseInitialLogicalState(
    const std::vector<ProtocolLine>& lines,
    std::size_t& cursor,
    LegacyReferenceConfiguration& configuration) {
  const ProtocolLine& frontend = takeLine(lines, cursor);
  requireRecord(frontend, "initial_frontend", 16);
  auto& output = configuration.initial_frontend;
  output.lidar_pending = parseBool(frontend, 1);
  output.self_sync_established = parseBool(frontend, 2);
  output.self_sync_offset_seconds = parseDouble(frontend, 3);
  output.last_lidar_time_valid = parseBool(frontend, 4);
  output.last_lidar_time_seconds = parseDouble(frontend, 5);
  output.last_corrected_imu_time_valid = parseBool(frontend, 6);
  output.last_corrected_imu_time_seconds = parseDouble(frontend, 7);
  output.lidar_mean_scan_time_seconds = parseDouble(frontend, 8);
  output.scan_statistics_count = parseNonnegativeInt(frontend, 9);
  output.epoch = parseUnsigned(frontend, 10);
  output.queued_frame_count =
      static_cast<std::size_t>(parseUnsigned(frontend, 11));
  output.queued_point_count =
      static_cast<std::size_t>(parseUnsigned(frontend, 12));
  output.queued_imu_count =
      static_cast<std::size_t>(parseUnsigned(frontend, 13));
  output.lidar_callback_count = parseNonnegativeInt(frontend, 14);
  output.imu_callback_count = parseNonnegativeInt(frontend, 15);

  const ProtocolLine& processor = takeLine(lines, cursor);
  requireRecord(processor, "initial_processor", 21);
  auto& processor_output = configuration.initial_processor;
  processor_output.fresh_instance = parseBool(processor, 1);
  processor_output.needs_initialization = parseBool(processor, 2);
  processor_output.initialization_iteration =
      parseNonnegativeInt(processor, 3);
  parseDoubleArray(
      processor, 4, processor_output.mean_acceleration);
  parseDoubleArray(
      processor, 7, processor_output.mean_angular_velocity);
  parseDoubleArray(
      processor, 10, processor_output.last_angular_velocity);
  parseDoubleArray(
      processor, 13, processor_output.last_scaled_acceleration);
  processor_output.previous_imu_valid = parseBool(processor, 16);
  processor_output.previous_lidar_end_valid =
      parseBool(processor, 17);
  processor_output.pose_count =
      static_cast<std::size_t>(parseUnsigned(processor, 18));
  processor_output.first_lidar_time_valid =
      parseBool(processor, 19);
  processor_output.first_lidar_time_seconds =
      parseDouble(processor, 20);

  const ProtocolLine& coordinator = takeLine(lines, cursor);
  requireRecord(coordinator, "initial_coordinator", 7);
  auto& coordinator_output = configuration.initial_coordinator;
  coordinator_output.first_scan = parseBool(coordinator, 1);
  coordinator_output.first_lidar_time_valid =
      parseBool(coordinator, 2);
  coordinator_output.first_lidar_time_seconds =
      parseDouble(coordinator, 3);
  coordinator_output.processor_call_count =
      static_cast<std::size_t>(parseUnsigned(coordinator, 4));
  coordinator_output.processor_received_group =
      parseBool(coordinator, 5);
  coordinator_output.fault_latched = parseBool(coordinator, 6);
}

// Rejects an event whose explicit index is not the next sequence value.
void requireEventIndex(
    const ProtocolLine& line,
    std::uint64_t actual,
    std::uint64_t expected) {
  if (actual != expected) {
    throw lineError(line, "event_index is not consecutive");
  }
}

// Parses one complete IMU callback event.
LegacyReferenceImuEvent parseImuEvent(
    const ProtocolLine& line,
    std::uint64_t expected_event_index) {
  requireRecord(line, "event_imu", 10);
  LegacyReferenceImuEvent event;
  event.event_index = parseUnsigned(line, 1);
  requireEventIndex(line, event.event_index, expected_event_index);
  event.sample_id = parseIdentifier(line, 2, false);
  event.sample.timestamp_seconds = parseDouble(line, 3);
  parseDoubleArray(
      line, 4, event.sample.linear_acceleration);
  parseDoubleArray(
      line, 7, event.sample.angular_velocity);
  return event;
}

// Parses one raw Mid-360 point at its required source-order index.
LegacyRawMid360Point parseLidarPoint(
    const ProtocolLine& point,
    std::size_t expected_point_index) {
  requireRecord(point, "point", 9);
  if (parseUnsigned(point, 1) != expected_point_index) {
    throw lineError(point, "point_index is not consecutive");
  }
  return LegacyRawMid360Point{
      parseFiniteFloat(point, 2),
      parseFiniteFloat(point, 3),
      parseFiniteFloat(point, 4),
      static_cast<std::uint8_t>(
          parseUnsigned(point, 5, 255)),
      static_cast<std::uint8_t>(
          parseUnsigned(point, 6, 255)),
      static_cast<std::uint8_t>(
          parseUnsigned(point, 7, 255)),
      static_cast<std::uint32_t>(
          parseUnsigned(
              point,
              8,
              std::numeric_limits<std::uint32_t>::max()))};
}

// Parses the nonempty ordered raw-point indices expected after preprocessing.
std::vector<std::size_t> parseExpectedPreprocessed(
    const ProtocolLine& line,
    std::size_t raw_point_count) {
  if (line.fields.size() < 2 ||
      line.fields.front() != "expected_preprocessed") {
    throw lineError(line, "expected expected_preprocessed record");
  }
  const std::size_t expected_count =
      static_cast<std::size_t>(parseUnsigned(
          line,
          1,
          static_cast<std::uint64_t>(
              std::numeric_limits<std::size_t>::max())));
  if (expected_count == 0) {
    throw lineError(
        line, "expected_preprocessed must contain at least one raw index");
  }
  if (expected_count != line.fields.size() - 2) {
    throw lineError(
        line, "expected_preprocessed count differs from its raw indices");
  }
  if (expected_count > raw_point_count) {
    throw lineError(
        line, "expected_preprocessed contains more indices than raw points");
  }

  std::vector<bool> seen(raw_point_count, false);
  std::vector<std::size_t> output;
  output.reserve(expected_count);
  for (std::size_t index = 0; index < expected_count; ++index) {
    const std::uint64_t raw_index = parseUnsigned(line, 2 + index);
    if (raw_index >= raw_point_count) {
      throw lineError(
          line, "expected_preprocessed raw index is out of range");
    }
    if (seen[static_cast<std::size_t>(raw_index)]) {
      throw lineError(
          line, "expected_preprocessed raw indices must be unique");
    }
    seen[static_cast<std::size_t>(raw_index)] = true;
    output.push_back(static_cast<std::size_t>(raw_index));
  }
  return output;
}

// Parses one post-preprocessing normal override at its required index.
std::array<float, 3> parsePointNormal(
    const ProtocolLine& normal,
    std::size_t expected_point_index) {
  requireRecord(normal, "point_override", 5);
  if (parseUnsigned(normal, 1) != expected_point_index) {
    throw lineError(
        normal, "point_override index is not consecutive");
  }
  return {
      parseFiniteFloat(normal, 2),
      parseFiniteFloat(normal, 3),
      parseFiniteFloat(normal, 4)};
}

// Parses the fixed number of normal overrides owned by one cloud override.
std::vector<std::array<float, 3>> parsePointNormals(
    const std::vector<ProtocolLine>& lines,
    std::size_t& cursor,
    std::size_t point_count) {
  std::vector<std::array<float, 3>> normals;
  normals.reserve(point_count);
  for (std::size_t index = 0; index < point_count; ++index) {
    normals.push_back(
        parsePointNormal(takeLine(lines, cursor), index));
  }
  return normals;
}

// Verifies that one serialized PCL quaternion has unit length.
void requireUnitOrientation(
    const ProtocolLine& line,
    const std::array<float, 4>& orientation) {
  double squared_norm = 0.0;
  for (float value : orientation) {
    squared_norm += static_cast<double>(value) * value;
  }
  if (std::abs(squared_norm - 1.0) > 1e-6) {
    throw lineError(
        line, "cloud override orientation must be unit length");
  }
}

// Parses one optional post-preprocessing metadata and normal override.
LegacyPointCloudOverride parseCloudOverride(
    const ProtocolLine& cloud,
    const std::vector<ProtocolLine>& lines,
    std::size_t& cursor) {
  requireRecord(cloud, "cloud_override", 15);
  LegacyPointCloudOverride output;
  output.header_sequence =
      static_cast<std::uint32_t>(parseUnsigned(
          cloud,
          1,
          std::numeric_limits<std::uint32_t>::max()));
  output.header_stamp = parseUnsigned(cloud, 2);
  output.header_frame_id = cloud.fields[3];
  output.width = static_cast<std::uint32_t>(parseUnsigned(
      cloud,
      4,
      std::numeric_limits<std::uint32_t>::max()));
  output.height = static_cast<std::uint32_t>(parseUnsigned(
      cloud,
      5,
      std::numeric_limits<std::uint32_t>::max()));
  output.is_dense = parseBool(cloud, 6);
  for (std::size_t index = 0; index < 4; ++index) {
    output.sensor_origin[index] =
        parseFiniteFloat(cloud, 7 + index);
    output.sensor_orientation_xyzw[index] =
        parseFiniteFloat(cloud, 11 + index);
  }

  const std::uint64_t wide_count =
      static_cast<std::uint64_t>(output.width) * output.height;
  if (wide_count > std::numeric_limits<std::size_t>::max()) {
    throw lineError(cloud, "cloud override point count is too large");
  }
  output.point_normals = parsePointNormals(
      lines, cursor, static_cast<std::size_t>(wide_count));
  requireUnitOrientation(cloud, output.sensor_orientation_xyzw);
  return output;
}

// Consumes a cloud override only when it immediately follows LiDAR points.
std::optional<LegacyPointCloudOverride> parseOptionalCloudOverride(
    const std::vector<ProtocolLine>& lines,
    std::size_t& cursor) {
  if (cursor >= lines.size() ||
      lines[cursor].fields.front() != "cloud_override") {
    return std::nullopt;
  }
  const ProtocolLine& cloud = takeLine(lines, cursor);
  return parseCloudOverride(cloud, lines, cursor);
}

// Parses one LiDAR callback event and all immediately owned child records.
LegacyReferenceLidarEvent parseLidarEvent(
    const ProtocolLine& line,
    const std::vector<ProtocolLine>& lines,
    std::size_t& cursor,
    std::uint64_t expected_event_index) {
  requireRecord(line, "event_lidar", 5);
  LegacyReferenceLidarEvent event;
  event.event_index = parseUnsigned(line, 1);
  requireEventIndex(line, event.event_index, expected_event_index);
  event.frame_id = parseIdentifier(line, 2, false);
  event.timestamp_seconds = parseDouble(line, 3);
  const std::size_t point_count =
      static_cast<std::size_t>(parseUnsigned(line, 4));
  event.points.reserve(point_count);
  for (std::size_t index = 0; index < point_count; ++index) {
    event.points.push_back(
        parseLidarPoint(takeLine(lines, cursor), index));
  }
  event.expected_preprocessed_point_indices =
      parseExpectedPreprocessed(
          takeLine(lines, cursor), event.points.size());
  event.cloud_override =
      parseOptionalCloudOverride(lines, cursor);
  return event;
}

// Parses one explicit sync/coordinator polling event.
LegacyReferenceSyncEvent parseSyncEvent(
    const ProtocolLine& line,
    std::uint64_t expected_event_index) {
  requireRecord(line, "event_sync", 4);
  LegacyReferenceSyncEvent event;
  event.event_index = parseUnsigned(line, 1);
  requireEventIndex(line, event.event_index, expected_event_index);
  event.expected_action = parseAction(line, 2);
  event.expected_output_written = parseBool(line, 3);
  return event;
}

// Appends one non-end event while keeping record dispatch flat.
void appendEvent(
    const ProtocolLine& line,
    const std::vector<ProtocolLine>& lines,
    std::size_t& cursor,
    std::uint64_t expected_event_index,
    std::size_t& sync_count,
    LegacyReferenceProtocolCase& fixture) {
  const std::string& record = line.fields.front();
  if (record == "event_imu") {
    fixture.events.push_back(
        parseImuEvent(line, expected_event_index));
    return;
  }
  if (record == "event_lidar") {
    fixture.events.push_back(
        parseLidarEvent(
            line, lines, cursor, expected_event_index));
    return;
  }
  if (record == "event_sync") {
    fixture.events.push_back(
        parseSyncEvent(line, expected_event_index));
    ++sync_count;
    return;
  }
  throw lineError(line, "unexpected event record");
}

// Validates that end follows a final poll and terminates the unique case.
void validateEndRecord(
    const ProtocolLine& line,
    std::size_t cursor,
    std::size_t line_count,
    std::size_t sync_count,
    bool last_event_was_sync) {
  requireRecord(line, "end", 1);
  if (cursor != line_count) {
    throw lineError(line, "records after end are forbidden");
  }
  if (sync_count == 0) {
    throw lineError(line, "at least one event_sync is required");
  }
  if (!last_event_was_sync) {
    throw lineError(line, "final event must be event_sync");
  }
}

// Parses all ordered events and the unique end record.
void parseEvents(
    const std::vector<ProtocolLine>& lines,
    std::size_t& cursor,
    LegacyReferenceProtocolCase& fixture) {
  std::uint64_t expected_event_index = 0;
  std::size_t sync_count = 0;
  bool last_event_was_sync = false;
  while (cursor < lines.size()) {
    const ProtocolLine& line = takeLine(lines, cursor);
    if (line.fields.front() == "end") {
      validateEndRecord(
          line,
          cursor,
          lines.size(),
          sync_count,
          last_event_was_sync);
      return;
    }
    last_event_was_sync = line.fields.front() == "event_sync";
    appendEvent(
        line,
        lines,
        cursor,
        expected_event_index,
        sync_count,
        fixture);
    ++expected_event_index;
  }
  throw std::runtime_error("protocol is missing the end record");
}

}  // namespace

LegacyReferenceProtocolCase parseLegacyReferenceProtocol(
    const std::string& path) {
  verifyUtf8ValidatorContract();
  const std::vector<ProtocolLine> lines = readProtocolLines(path);
  std::size_t cursor = 0;
  LegacyReferenceProtocolCase fixture =
      parseConfigurationPrefix(lines, cursor);
  parseInitialLogicalState(
      lines, cursor, fixture.configuration);
  parseEvents(lines, cursor, fixture);
  return fixture;
}

}  // namespace test
}  // namespace fast_lio
