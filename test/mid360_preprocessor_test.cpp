#include "fast_lio/core/mid360_preprocessor.hpp"
#include "fast_lio/core/sensor_data.hpp"

#include <chrono>
#include <cfenv>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

namespace fast_lio {
namespace core {

struct Mid360PreprocessorInternalSnapshot {
  std::size_t full_size;
  std::size_t full_capacity;
  std::size_t scan_outer_capacity;
  std::size_t type_outer_capacity;
  std::vector<std::size_t> scan_sizes;
  std::vector<std::size_t> scan_capacities;
  std::vector<std::size_t> type_sizes;
  std::vector<std::size_t> type_capacities;
};

class Mid360PreprocessorTestAccess {
 public:
  static Mid360PreprocessorInternalSnapshot snapshot(
      const Mid360Preprocessor& preprocessor) {
    Mid360PreprocessorInternalSnapshot result;
    result.full_size = preprocessor.full_points_.size();
    result.full_capacity = preprocessor.full_points_.points.capacity();
    result.scan_outer_capacity = preprocessor.scan_points_.capacity();
    result.type_outer_capacity = preprocessor.point_types_.capacity();
    for (const Mid360Preprocessor::PointCloud& scan :
         preprocessor.scan_points_) {
      result.scan_sizes.push_back(scan.size());
      result.scan_capacities.push_back(scan.points.capacity());
    }
    for (const std::vector<Mid360Preprocessor::PointInfo>& types :
         preprocessor.point_types_) {
      result.type_sizes.push_back(types.size());
      result.type_capacities.push_back(types.capacity());
    }
    return result;
  }

  static std::size_t planeJudgeCalls(
      const Mid360Preprocessor& preprocessor) {
    return preprocessor.plane_judge_calls_;
  }

  static std::size_t endExtensionCalls(
      const Mid360Preprocessor& preprocessor) {
    return preprocessor.end_extension_calls_;
  }

  static std::size_t blindNeighborSkips(
      const Mid360Preprocessor& preprocessor) {
    return preprocessor.blind_neighbor_skips_;
  }

  static std::size_t allBlindReturns(
      const Mid360Preprocessor& preprocessor) {
    return preprocessor.all_blind_returns_;
  }

  static std::string featureSequence(
      const Mid360Preprocessor& preprocessor,
      std::size_t line) {
    std::string result;
    for (const Mid360Preprocessor::PointInfo& type :
         preprocessor.point_types_.at(line)) {
      switch (type.feature) {
        case Mid360Preprocessor::kNormal:
          result.push_back('N');
          break;
        case Mid360Preprocessor::kPossiblePlane:
          result.push_back('P');
          break;
        case Mid360Preprocessor::kRealPlane:
          result.push_back('R');
          break;
        case Mid360Preprocessor::kEdgeJump:
          result.push_back('J');
          break;
        case Mid360Preprocessor::kEdgePlane:
          result.push_back('E');
          break;
        case Mid360Preprocessor::kWire:
          result.push_back('W');
          break;
      }
    }
    return result;
  }

  static bool isPreviousEdgeJump(
      const Mid360Preprocessor& preprocessor,
      std::size_t line,
      std::size_t index) {
    const Mid360Preprocessor::PointInfo& type =
        preprocessor.point_types_.at(line).at(index);
    return type.feature == Mid360Preprocessor::kEdgeJump &&
        type.edge_jump[Mid360Preprocessor::kPrevious] ==
            Mid360Preprocessor::kNeighborNormal &&
        type.edge_jump[Mid360Preprocessor::kNext] ==
            Mid360Preprocessor::kNeighborZero;
  }

  static bool isNextEdgeJump(
      const Mid360Preprocessor& preprocessor,
      std::size_t line,
      std::size_t index) {
    const Mid360Preprocessor::PointInfo& type =
        preprocessor.point_types_.at(line).at(index);
    return type.feature == Mid360Preprocessor::kEdgeJump &&
        type.edge_jump[Mid360Preprocessor::kPrevious] ==
            Mid360Preprocessor::kNeighborZero &&
        type.edge_jump[Mid360Preprocessor::kNext] ==
            Mid360Preprocessor::kNeighborNormal;
  }

  // Reports whether all cached feature-geometry values remain finite.
  static bool hasFiniteGeometry(
      const Mid360Preprocessor& preprocessor) {
    for (const std::vector<Mid360Preprocessor::PointInfo>& types :
         preprocessor.point_types_) {
      for (const Mid360Preprocessor::PointInfo& type : types) {
        if (!std::isfinite(type.range) ||
            !std::isfinite(type.distance) ||
            !std::isfinite(
                type.angle[Mid360Preprocessor::kPrevious]) ||
            !std::isfinite(
                type.angle[Mid360Preprocessor::kNext]) ||
            !std::isfinite(type.intersect)) {
          return false;
        }
      }
    }
    return true;
  }
};

}  // namespace core
}  // namespace fast_lio

namespace {

using fast_lio::core::Mid360Frame;
using fast_lio::core::Mid360Point;
using fast_lio::core::Mid360Preprocessor;
using fast_lio::core::Mid360PreprocessorConfig;
using fast_lio::core::Mid360PreprocessorInternalSnapshot;
using fast_lio::core::Mid360PreprocessorTestAccess;
using PointCloud = pcl::PointCloud<pcl::PointXYZINormal>;

static_assert(std::is_same<decltype(Mid360Point::x), float>::value, "");
static_assert(std::is_same<decltype(Mid360Point::y), float>::value, "");
static_assert(std::is_same<decltype(Mid360Point::z), float>::value, "");
static_assert(
    std::is_same<decltype(Mid360Point::reflectivity), std::uint8_t>::value,
    "");
static_assert(
    std::is_same<decltype(Mid360Point::tag), std::uint8_t>::value, "");
static_assert(
    std::is_same<decltype(Mid360Point::line), std::uint8_t>::value, "");
static_assert(
    std::is_same<decltype(Mid360Point::offset_time), std::uint32_t>::value,
    "");
static_assert(
    std::is_same<decltype(Mid360Frame::timestamp_seconds), double>::value,
    "");
static_assert(
    std::is_same<
        decltype(Mid360Frame::points),
        std::vector<Mid360Point>>::value,
    "");

struct ExpectedPoint {
  float x;
  float y;
  float z;
  float intensity;
  float curvature;
};

void require(bool condition, const std::string& message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

std::runtime_error csvError(
    const std::string& path,
    std::size_t line,
    const std::string& message) {
  std::ostringstream error;
  error << path << ':' << line << ": " << message;
  return std::runtime_error(error.str());
}

std::vector<std::string> splitCsv(
    const std::string& path,
    std::size_t line_number,
    const std::string& line,
    std::size_t expected_columns) {
  std::vector<std::string> fields;
  std::size_t begin = 0;
  for (;;) {
    const std::size_t comma = line.find(',', begin);
    fields.push_back(line.substr(begin, comma - begin));
    if (comma == std::string::npos) {
      break;
    }
    begin = comma + 1;
  }
  if (fields.size() != expected_columns) {
    throw csvError(path, line_number, "unexpected column count");
  }
  return fields;
}

float parseFloat(
    const std::string& path,
    std::size_t line_number,
    const std::string& field,
    const char* name) {
  std::istringstream parser(field);
  parser.imbue(std::locale::classic());
  parser >> std::noskipws;
  double value = 0;
  parser >> value;
  if (!parser || !parser.eof() || !std::isfinite(value) ||
      value < -std::numeric_limits<float>::max() ||
      value > std::numeric_limits<float>::max()) {
    throw csvError(path, line_number, std::string("invalid ") + name);
  }
  const float converted = static_cast<float>(value);
  if (!std::isfinite(converted)) {
    throw csvError(path, line_number, std::string("invalid ") + name);
  }
  return converted;
}

std::uint64_t parseUnsigned(
    const std::string& path,
    std::size_t line_number,
    const std::string& field,
    const char* name,
    std::uint64_t maximum) {
  if (field.empty()) {
    throw csvError(path, line_number, std::string("invalid ") + name);
  }
  std::uint64_t value = 0;
  for (char character : field) {
    if (character < '0' || character > '9') {
      throw csvError(path, line_number, std::string("invalid ") + name);
    }
    const std::uint64_t digit =
        static_cast<std::uint64_t>(character - '0');
    if (value > (maximum - digit) / 10) {
      throw csvError(path, line_number, std::string(name) + " out of range");
    }
    value = value * 10 + digit;
  }
  return value;
}

Mid360Frame readInput(const std::string& path) {
  std::ifstream input(path);
  input.imbue(std::locale::classic());
  if (!input) {
    throw std::runtime_error("cannot open input fixture: " + path);
  }

  std::string line;
  if (!std::getline(input, line) ||
      line != "x,y,z,reflectivity,tag,line,offset_time") {
    throw csvError(path, 1, "invalid header");
  }

  Mid360Frame frame{};
  frame.timestamp_seconds = 0;
  std::size_t line_number = 1;
  while (std::getline(input, line)) {
    ++line_number;
    const std::vector<std::string> fields =
        splitCsv(path, line_number, line, 7);
    frame.points.push_back(Mid360Point{
        parseFloat(path, line_number, fields[0], "x"),
        parseFloat(path, line_number, fields[1], "y"),
        parseFloat(path, line_number, fields[2], "z"),
        static_cast<std::uint8_t>(parseUnsigned(
            path, line_number, fields[3], "reflectivity", 255)),
        static_cast<std::uint8_t>(parseUnsigned(
            path, line_number, fields[4], "tag", 255)),
        static_cast<std::uint8_t>(parseUnsigned(
            path, line_number, fields[5], "line", 255)),
        static_cast<std::uint32_t>(parseUnsigned(
            path,
            line_number,
            fields[6],
            "offset_time",
            std::numeric_limits<std::uint32_t>::max()))});
  }
  if (!input.eof()) {
    throw std::runtime_error("failed while reading input fixture: " + path);
  }
  return frame;
}

std::vector<ExpectedPoint> readExpected(const std::string& path) {
  std::ifstream input(path);
  input.imbue(std::locale::classic());
  if (!input) {
    throw std::runtime_error("cannot open expected fixture: " + path);
  }

  std::string line;
  if (!std::getline(input, line) ||
      line != "x,y,z,intensity,curvature") {
    throw csvError(path, 1, "invalid header");
  }

  std::vector<ExpectedPoint> expected;
  std::size_t line_number = 1;
  while (std::getline(input, line)) {
    ++line_number;
    const std::vector<std::string> fields =
        splitCsv(path, line_number, line, 5);
    expected.push_back(ExpectedPoint{
        parseFloat(path, line_number, fields[0], "x"),
        parseFloat(path, line_number, fields[1], "y"),
        parseFloat(path, line_number, fields[2], "z"),
        parseFloat(path, line_number, fields[3], "intensity"),
        parseFloat(path, line_number, fields[4], "curvature")});
  }
  if (!input.eof()) {
    throw std::runtime_error(
        "failed while reading expected fixture: " + path);
  }
  return expected;
}

void requireNear(
    float actual,
    float expected,
    std::size_t index,
    const char* field) {
  if (!std::isfinite(actual) || !std::isfinite(expected) ||
      std::abs(actual - expected) > 1e-6f) {
    std::ostringstream error;
    error << "point " << index << ' ' << field
          << " mismatch: actual=" << actual
          << " expected=" << expected;
    throw std::runtime_error(error.str());
  }
}

void requireMetadata(const PointCloud& cloud) {
  require(
      cloud.width == cloud.points.size(),
      "point cloud width does not match point count");
  require(cloud.height == 1, "point cloud height is not 1");
  require(cloud.is_dense, "point cloud is not dense");
}

void requireEquivalent(
    const PointCloud& actual,
    const std::vector<ExpectedPoint>& expected) {
  require(
      actual.size() == expected.size(),
      "point count differs from golden fixture");
  for (std::size_t index = 0; index < expected.size(); ++index) {
    requireNear(actual[index].x, expected[index].x, index, "x");
    requireNear(actual[index].y, expected[index].y, index, "y");
    requireNear(actual[index].z, expected[index].z, index, "z");
    requireNear(
        actual[index].intensity,
        expected[index].intensity,
        index,
        "intensity");
    requireNear(
        actual[index].curvature,
        expected[index].curvature,
        index,
        "curvature");
    require(actual[index].normal_x == 0, "normal_x is not zero");
    require(actual[index].normal_y == 0, "normal_y is not zero");
    require(actual[index].normal_z == 0, "normal_z is not zero");
  }
  requireMetadata(actual);
}

void requireCloudExact(
    const PointCloud& actual, const PointCloud& expected) {
  require(actual.size() == expected.size(), "repeated output size changed");
  for (std::size_t index = 0; index < expected.size(); ++index) {
    require(actual[index].x == expected[index].x, "repeated x changed");
    require(actual[index].y == expected[index].y, "repeated y changed");
    require(actual[index].z == expected[index].z, "repeated z changed");
    require(
        actual[index].intensity == expected[index].intensity,
        "repeated intensity changed");
    require(
        actual[index].curvature == expected[index].curvature,
        "repeated curvature changed");
    require(actual[index].normal_x == 0, "repeated normal_x changed");
    require(actual[index].normal_y == 0, "repeated normal_y changed");
    require(actual[index].normal_z == 0, "repeated normal_z changed");
  }
  requireMetadata(actual);
}

Mid360Point makePoint(
    float x,
    float y,
    float z,
    std::uint32_t offset_time,
    std::uint8_t line = 0,
    std::uint8_t tag = 1,
    std::uint8_t reflectivity = 1) {
  return Mid360Point{
      x, y, z, reflectivity, tag, line, offset_time};
}

Mid360Frame makePlanarFrame(std::uint8_t line) {
  Mid360Frame frame{};
  frame.points.push_back(makePoint(99, 99, 99, 0));
  for (std::uint32_t index = 0; index < 12; ++index) {
    frame.points.push_back(
        makePoint(10, 0.01f * index, 0, index + 1, line));
  }
  return frame;
}

void testFixtureHashes() {
  const std::string command =
      std::string(FAST_LIO_SHA256SUM_EXECUTABLE) +
      " --check SHA256SUMS";
  require(std::system(command.c_str()) == 0, "fixture SHA-256 check failed");
}

void testDefaultGolden() {
  const Mid360Frame frame = readInput("default_input.csv");
  const std::vector<ExpectedPoint> expected =
      readExpected("default_expected.csv");
  Mid360Preprocessor preprocessor({false, 4, 0.5, 3});
  PointCloud output;
  output.push_back(pcl::PointXYZINormal{});
  preprocessor.process(frame, output);
  requireEquivalent(output, expected);
}

void testDefaultBoundaries() {
  Mid360Frame empty{};
  Mid360Preprocessor no_filter({false, 4, 0, 1});
  PointCloud output;
  output.push_back(pcl::PointXYZINormal{});
  no_filter.process(empty, output);
  require(output.empty(), "empty frame produced output");
  requireMetadata(output);

  Mid360Frame single{};
  single.points.push_back(makePoint(1, 0, 0, 1));
  no_filter.process(single, output);
  require(output.empty(), "single-point frame produced output");
  requireMetadata(output);

  Mid360Frame tags{};
  tags.points.push_back(makePoint(99, 99, 99, 0));
  tags.points.push_back(makePoint(1, 0, 0, 1, 0, 0x0f, 10));
  tags.points.push_back(makePoint(2, 0, 0, 2, 0, 0x1f, 20));
  tags.points.push_back(makePoint(3, 0, 0, 3, 0, 0x20, 30));
  no_filter.process(tags, output);
  require(output.size() == 2, "tag mask or filter=1 behavior changed");
  require(output[0].intensity == 10, "first accepted tag was lost");
  require(output[1].intensity == 20, "second accepted tag was lost");

  Mid360Preprocessor filter_two({false, 4, 0, 2});
  filter_two.process(tags, output);
  require(output.size() == 1, "filter>1 behavior changed");
  require(output[0].intensity == 20, "filter>1 selected wrong point");

  Mid360Frame blind_zero{};
  blind_zero.points.push_back(makePoint(99, 99, 99, 0));
  blind_zero.points.push_back(makePoint(0, 0, 0, 1));
  blind_zero.points.push_back(makePoint(0.1f, 0, 0, 2));
  no_filter.process(blind_zero, output);
  require(output.size() == 1, "blind=0 behavior changed");
  require(output[0].x == 0.1f, "blind=0 selected wrong point");

  Mid360Frame boundary{};
  boundary.points.push_back(makePoint(99, 99, 99, 0));
  boundary.points.push_back(makePoint(0.5f, 0, 0, 1));
  boundary.points.push_back(makePoint(0.500001f, 0, 0, 2));
  Mid360Preprocessor blind_half({false, 4, 0.5, 1});
  blind_half.process(boundary, output);
  require(output.size() == 1, "blind boundary comparison changed");
  require(output[0].x == 0.500001f, "blind boundary selected wrong point");
}

void testFeatureGolden() {
  const Mid360Frame frame = readInput("feature_input.csv");
  const std::vector<ExpectedPoint> expected =
      readExpected("feature_expected.csv");
  Mid360Preprocessor preprocessor({true, 4, 0.5, 3});
  PointCloud output;
  output.push_back(pcl::PointXYZINormal{});
  preprocessor.process(frame, output);
  requireEquivalent(output, expected);
  require(
      Mid360PreprocessorTestAccess::planeJudgeCalls(preprocessor) > 0,
      "feature golden did not enter planeJudge");
}

Mid360Preprocessor runDirectedFeatureGolden(
    const char* input_path,
    const char* expected_path,
    const char* expected_features) {
  Mid360Preprocessor preprocessor({true, 4, 0.5, 3});
  PointCloud output;
  preprocessor.process(readInput(input_path), output);
  requireEquivalent(output, readExpected(expected_path));
  require(
      Mid360PreprocessorTestAccess::featureSequence(preprocessor, 0) ==
          expected_features,
      std::string(input_path) + " feature classification changed");
  return preprocessor;
}

void testPreviousEdgeGolden() {
  const Mid360Preprocessor preprocessor = runDirectedFeatureGolden(
      "feature_previous_edge_input.csv",
      "feature_previous_edge_expected.csv",
      "NNNJNNN");
  require(
      Mid360PreprocessorTestAccess::isPreviousEdgeJump(
          preprocessor, 0, 3),
      "previous-side edgeJumpJudge branch was not accepted");
}

void testNextEdgeGolden() {
  const Mid360Preprocessor preprocessor = runDirectedFeatureGolden(
      "feature_next_edge_input.csv",
      "feature_next_edge_expected.csv",
      "NNNJNNN");
  require(
      Mid360PreprocessorTestAccess::isNextEdgeJump(preprocessor, 0, 3),
      "next-side edgeJumpJudge branch was not accepted");
}

void testWireGolden() {
  runDirectedFeatureGolden(
      "feature_wire_input.csv",
      "feature_wire_expected.csv",
      "NNNWNNN");
}

void testSmallPlaneGolden() {
  runDirectedFeatureGolden(
      "feature_small_plane_input.csv",
      "feature_small_plane_expected.csv",
      "NNRRRNN");
}

// Locks Euclidean distance at the previous-edge 0.10/0.02 threshold.
void testPreviousEdgeDistanceThreshold() {
  PointCloud output;

  Mid360Frame previous_edge{};
  previous_edge.points.push_back(makePoint(99, 99, 99, 0));
  previous_edge.points.push_back(makePoint(10, 0.06f, 0, 1));
  previous_edge.points.push_back(makePoint(10, 0.04f, 0, 2));
  previous_edge.points.push_back(makePoint(10, 0.02f, 0, 3));
  previous_edge.points.push_back(makePoint(10, 0, 0, 4));
  previous_edge.points.push_back(makePoint(10.1f, 0, 0, 5));
  previous_edge.points.push_back(makePoint(12, 1, 0, 6));
  previous_edge.points.push_back(makePoint(13, 0, 0, 7));

  Mid360Preprocessor previous_preprocessor({true, 4, 0.5, 3});
  previous_preprocessor.process(previous_edge, output);
  require(
      Mid360PreprocessorTestAccess::featureSequence(
          previous_preprocessor, 0) == "NNNJNNN",
      "0.10/0.02 previous-edge threshold lost Euclidean semantics");
  require(
      Mid360PreprocessorTestAccess::isPreviousEdgeJump(
          previous_preprocessor, 0, 3),
      "0.10/0.02 previous-edge direction was not accepted");
}

// Locks Euclidean distance at the next-edge 0.10/0.02 threshold.
void testNextEdgeDistanceThreshold() {
  PointCloud output;
  Mid360Frame next_edge{};
  next_edge.points.push_back(makePoint(99, 99, 99, 0));
  next_edge.points.push_back(makePoint(10.3f, 0, 0, 1));
  next_edge.points.push_back(makePoint(10.2f, 0, 0, 2));
  next_edge.points.push_back(makePoint(10.1f, 0, 0, 3));
  next_edge.points.push_back(makePoint(10, 0, 0, 4));
  next_edge.points.push_back(makePoint(10, 0.02f, 0, 5));
  next_edge.points.push_back(makePoint(10, 0.04f, 0, 6));
  next_edge.points.push_back(makePoint(10, 0.06f, 0, 7));

  Mid360Preprocessor next_preprocessor({true, 4, 0.5, 3});
  next_preprocessor.process(next_edge, output);
  require(
      Mid360PreprocessorTestAccess::featureSequence(
          next_preprocessor, 0) == "NNNJNNN",
      "0.10/0.02 next-edge threshold lost Euclidean semantics");
  require(
      Mid360PreprocessorTestAccess::isNextEdgeJump(
          next_preprocessor, 0, 3),
      "0.10/0.02 next-edge direction was not accepted");
}

// Locks Euclidean distance at the small-plane 0.11/0.10 ratio threshold.
void testSmallPlaneDistanceThreshold() {
  PointCloud output;
  Mid360Frame small_plane{};
  small_plane.points.push_back(makePoint(99, 99, 99, 0));
  small_plane.points.push_back(makePoint(10, 0.31f, 0, 1));
  small_plane.points.push_back(makePoint(10, 0.21f, 0, 2));
  small_plane.points.push_back(makePoint(10, 0.11f, 0, 3));
  small_plane.points.push_back(makePoint(10, 0, 0, 4));
  small_plane.points.push_back(makePoint(10, -0.1f, 0, 5));
  small_plane.points.push_back(makePoint(10, -0.2f, 0, 6));
  small_plane.points.push_back(makePoint(10, -0.3f, 0, 7));

  Mid360Preprocessor small_plane_preprocessor({true, 4, 0.5, 3});
  small_plane_preprocessor.process(small_plane, output);
  require(
      Mid360PreprocessorTestAccess::featureSequence(
          small_plane_preprocessor, 0) == "NNRRRNN",
      "0.11/0.10 small-plane threshold lost Euclidean semantics");
  require(
      output.size() == 1,
      "0.11/0.10 small-plane threshold produced the wrong output count");
}

void testPlaneInterruptionGolden() {
  runDirectedFeatureGolden(
      "feature_plane_interruption_input.csv",
      "feature_plane_interruption_expected.csv",
      "PRRRRRRRRRPNNNN");
}

void testFeatureScanBoundaries() {
  PointCloud output;

  Mid360Preprocessor one_scan({true, 1, 0.5, 3});
  one_scan.process(makePlanarFrame(0), output);
  require(!output.empty(), "scan_lines=1 produced no planar output");
  require(
      Mid360PreprocessorTestAccess::planeJudgeCalls(one_scan) > 0,
      "scan_lines=1 did not enter planeJudge");

  Mid360Preprocessor max_scans({true, 128, 0.5, 3});
  max_scans.process(makePlanarFrame(127), output);
  require(!output.empty(), "maximum legal scan line was rejected");
  require(
      Mid360PreprocessorTestAccess::planeJudgeCalls(max_scans) > 0,
      "maximum legal scan line did not enter planeJudge");

  max_scans.process(makePlanarFrame(128), output);
  require(output.empty(), "line equal to scan_lines was accepted");
  require(
      Mid360PreprocessorTestAccess::planeJudgeCalls(max_scans) == 0,
      "invalid scan line entered planeJudge");

  const Mid360Frame feature_frame = readInput("feature_input.csv");
  const std::vector<ExpectedPoint> expected =
      readExpected("feature_expected.csv");
  max_scans.process(feature_frame, output);
  requireEquivalent(output, expected);
}

void testFeatureDefectCases() {
  PointCloud output;

  Mid360Frame all_blind{};
  all_blind.points.push_back(makePoint(99, 99, 99, 0));
  for (std::uint32_t index = 0; index < 12; ++index) {
    all_blind.points.push_back(
        makePoint(0.1f, 0.01f * index, 0, index + 1));
  }
  Mid360Preprocessor preprocessor({true, 4, 0.5, 3});
  preprocessor.process(all_blind, output);
  require(output.empty(), "all-blind frame produced output");
  require(
      Mid360PreprocessorTestAccess::allBlindReturns(preprocessor) > 0,
      "all-blind return path was not executed");

  preprocessor.process(makePlanarFrame(0), output);
  require(!output.empty(), "end-extension frame produced no output");
  require(
      Mid360PreprocessorTestAccess::endExtensionCalls(preprocessor) > 0,
      "end-extension path was not executed");

  Mid360Frame blind_neighbor{};
  blind_neighbor.points.push_back(makePoint(99, 99, 99, 0));
  for (std::uint32_t index = 0; index < 12; ++index) {
    if (index == 5) {
      blind_neighbor.points.push_back(
          makePoint(0.1f, 0.01f, 0, index + 1));
    } else {
      blind_neighbor.points.push_back(
          makePoint(5, 0.05f * index, 0, index + 1));
    }
  }
  preprocessor.process(blind_neighbor, output);
  require(
      Mid360PreprocessorTestAccess::blindNeighborSkips(preprocessor) >= 2,
      "blind-neighbor paths were not executed");
}

// Covers zero-norm and closed-group inputs without floating-point exceptions.
void testFiniteFeatureGeometry() {
  PointCloud output;
  Mid360Preprocessor preprocessor({true, 4, 0, 3});

  Mid360Frame origin{};
  origin.points.push_back(makePoint(99, 99, 99, 0));
  origin.points.push_back(makePoint(-0.3f, 0.05f, 0, 1));
  origin.points.push_back(makePoint(-0.2f, 0.02f, 0, 2));
  origin.points.push_back(makePoint(-0.1f, 0, 0, 3));
  origin.points.push_back(makePoint(0, 0, 0, 4));
  origin.points.push_back(makePoint(0.1f, 0, 0, 5));
  origin.points.push_back(makePoint(0.2f, 0.02f, 0, 6));
  origin.points.push_back(makePoint(0.3f, 0.05f, 0, 7));

  std::feclearexcept(FE_ALL_EXCEPT);
  preprocessor.process(origin, output);
  const int origin_exceptions =
      std::fetestexcept(FE_INVALID | FE_DIVBYZERO);
  const bool origin_is_finite =
      Mid360PreprocessorTestAccess::hasFiniteGeometry(preprocessor);

  Mid360Frame closed_group{};
  closed_group.points.push_back(makePoint(99, 99, 99, 0));
  closed_group.points.push_back(makePoint(10, 0, 0, 1));
  closed_group.points.push_back(makePoint(10.02f, 0, 0, 2));
  closed_group.points.push_back(makePoint(10.04f, 0.01f, 0, 3));
  closed_group.points.push_back(makePoint(10.06f, 0.02f, 0, 4));
  closed_group.points.push_back(makePoint(10.08f, 0.01f, 0, 5));
  closed_group.points.push_back(makePoint(10.1f, 0, 0, 6));
  closed_group.points.push_back(makePoint(10.08f, -0.01f, 0, 7));
  closed_group.points.push_back(makePoint(10.04f, -0.01f, 0, 8));
  closed_group.points.push_back(makePoint(10, 0, 0, 9));

  std::feclearexcept(FE_ALL_EXCEPT);
  preprocessor.process(closed_group, output);
  const int closed_group_exceptions =
      std::fetestexcept(FE_INVALID | FE_DIVBYZERO);
  const bool closed_group_is_finite =
      Mid360PreprocessorTestAccess::hasFiniteGeometry(preprocessor);

  require(
      origin_exceptions == 0,
      "origin feature geometry raised an invalid floating-point operation");
  require(
      origin_is_finite,
      "origin feature geometry produced a non-finite value");
  require(
      closed_group_exceptions == 0,
      "closed feature group raised an invalid floating-point operation");
  require(
      closed_group_is_finite,
      "closed feature group produced a non-finite value");
}

template <typename Factory>
void requireInvalidConfig(Factory factory, const char* description) {
  bool threw = false;
  try {
    factory();
  } catch (const std::invalid_argument&) {
    threw = true;
  }
  require(threw, std::string("accepted invalid config: ") + description);
}

void testConfigValidation() {
  requireInvalidConfig(
      [] { Mid360Preprocessor preprocessor({false, 0, 0.5, 1}); },
      "scan_lines=0");
  requireInvalidConfig(
      [] { Mid360Preprocessor preprocessor({false, 129, 0.5, 1}); },
      "scan_lines=129");
  requireInvalidConfig(
      [] { Mid360Preprocessor preprocessor({false, 4, -0.1, 1}); },
      "negative blind");
  requireInvalidConfig(
      [] {
        Mid360Preprocessor preprocessor(
            {false, 4, std::numeric_limits<double>::quiet_NaN(), 1});
      },
      "NaN blind");
  requireInvalidConfig(
      [] {
        Mid360Preprocessor preprocessor(
            {false, 4, std::numeric_limits<double>::infinity(), 1});
      },
      "positive infinite blind");
  requireInvalidConfig(
      [] {
        Mid360Preprocessor preprocessor(
            {false, 4, -std::numeric_limits<double>::infinity(), 1});
      },
      "negative infinite blind");
  requireInvalidConfig(
      [] { Mid360Preprocessor preprocessor({false, 4, 0.5, 0}); },
      "point_filter_num=0");
}

void requireSameCapacities(
    const Mid360PreprocessorInternalSnapshot& actual,
    const Mid360PreprocessorInternalSnapshot& expected) {
  require(
      actual.full_capacity == expected.full_capacity,
      "full-point capacity grew after warmup");
  require(
      actual.scan_outer_capacity == expected.scan_outer_capacity,
      "scan outer capacity grew after warmup");
  require(
      actual.type_outer_capacity == expected.type_outer_capacity,
      "type outer capacity grew after warmup");
  require(
      actual.scan_capacities == expected.scan_capacities,
      "scan capacity grew after warmup");
  require(
      actual.type_capacities == expected.type_capacities,
      "type capacity grew after warmup");
}

void requireLogicalSizesBounded(
    const Mid360PreprocessorInternalSnapshot& snapshot,
    std::size_t input_size) {
  require(
      snapshot.full_size == input_size,
      "full-point logical size does not match current input");
  for (std::size_t size : snapshot.scan_sizes) {
    require(size <= input_size, "scan logical size exceeds current input");
  }
  for (std::size_t size : snapshot.type_sizes) {
    require(size <= input_size, "type logical size exceeds current input");
  }
}

// Prevents scan-line scratch capacity from scaling as lines times frame size.
void testScanCapacityBound() {
  constexpr std::size_t kPointCount = 4096;
  constexpr std::size_t kScanLines = 128;
  Mid360Frame frame{};
  frame.points.reserve(kPointCount + 1);
  frame.points.push_back(makePoint(99, 99, 99, 0));
  for (std::size_t index = 0; index < kPointCount; ++index) {
    const std::uint8_t line =
        static_cast<std::uint8_t>(index % kScanLines);
    frame.points.push_back(makePoint(
        5.0f + 0.001f * static_cast<float>(index),
        0.01f * static_cast<float>(line),
        0,
        static_cast<std::uint32_t>(index + 1),
        line));
  }

  PointCloud output;
  Mid360Preprocessor default_preprocessor(
      {false, static_cast<int>(kScanLines), 0.5, 3});
  default_preprocessor.process(frame, output);
  const Mid360PreprocessorInternalSnapshot default_snapshot =
      Mid360PreprocessorTestAccess::snapshot(default_preprocessor);
  std::size_t default_scan_capacity = 0;
  for (std::size_t capacity : default_snapshot.scan_capacities) {
    default_scan_capacity += capacity;
  }
  require(
      default_scan_capacity == 0,
      "non-feature path reserved unused per-line point storage");

  Mid360Preprocessor feature_preprocessor(
      {true, static_cast<int>(kScanLines), 0.5, 3});
  feature_preprocessor.process(frame, output);
  const Mid360PreprocessorInternalSnapshot feature_snapshot =
      Mid360PreprocessorTestAccess::snapshot(feature_preprocessor);
  std::size_t feature_scan_capacity = 0;
  for (std::size_t capacity : feature_snapshot.scan_capacities) {
    feature_scan_capacity += capacity;
  }
  require(
      feature_scan_capacity <= 2 * frame.points.size(),
      "feature path retained line-count times frame-size capacity");
}

void testCapacityStability() {
  const Mid360Frame maximum_test_input = readInput("feature_input.csv");
  Mid360Preprocessor preprocessor({true, 4, 0.5, 3});
  PointCloud output;
  preprocessor.process(maximum_test_input, output);
  const PointCloud expected = output;
  const Mid360PreprocessorInternalSnapshot warm_snapshot =
      Mid360PreprocessorTestAccess::snapshot(preprocessor);
  requireLogicalSizesBounded(
      warm_snapshot, maximum_test_input.points.size());

  for (int iteration = 0; iteration < 10000; ++iteration) {
    preprocessor.process(maximum_test_input, output);
    requireCloudExact(output, expected);
    const Mid360PreprocessorInternalSnapshot snapshot =
        Mid360PreprocessorTestAccess::snapshot(preprocessor);
    requireLogicalSizesBounded(snapshot, maximum_test_input.points.size());
    requireSameCapacities(snapshot, warm_snapshot);
  }
}

void testRepresentativeFrameThroughput() {
  constexpr std::size_t kPointCount = 100000;
  Mid360Frame frame{};
  frame.points.reserve(kPointCount + 1);
  frame.points.push_back(makePoint(99, 99, 99, 0));

  std::uint32_t state = 0x12345678u;
  for (std::size_t index = 0; index < kPointCount; ++index) {
    state = state * 1664525u + 1013904223u;
    const float x =
        5.0f + static_cast<float>(state & 0xffffu) / 6553.5f;
    state = state * 1664525u + 1013904223u;
    const float y =
        -5.0f + static_cast<float>(state & 0xffffu) / 6553.5f;
    state = state * 1664525u + 1013904223u;
    const float z =
        -1.0f + static_cast<float>(state & 0xffffu) / 32767.5f;
    frame.points.push_back(makePoint(
        x,
        y,
        z,
        static_cast<std::uint32_t>(index + 1),
        static_cast<std::uint8_t>(index % 4)));
  }

  PointCloud output;
  Mid360Preprocessor default_preprocessor({false, 4, 0.5, 3});
  const auto default_start = std::chrono::steady_clock::now();
  default_preprocessor.process(frame, output);
  const auto default_end = std::chrono::steady_clock::now();
  require(!output.empty(), "representative default frame produced no output");
  requireMetadata(output);

  Mid360Preprocessor feature_preprocessor({true, 4, 0.5, 3});
  const auto feature_start = std::chrono::steady_clock::now();
  feature_preprocessor.process(frame, output);
  const auto feature_end = std::chrono::steady_clock::now();
  requireMetadata(output);

  const double default_milliseconds =
      std::chrono::duration<double, std::milli>(
          default_end - default_start).count();
  const double feature_milliseconds =
      std::chrono::duration<double, std::milli>(
          feature_end - feature_start).count();
  std::cout << "[INFO] " << kPointCount
            << "-point throughput baseline: default="
            << default_milliseconds << " ms, feature="
            << feature_milliseconds << " ms\n";
}

}  // namespace

int main() {
  int failures = 0;
  const auto run = [&failures](const char* name, const auto& test) {
    try {
      test();
      std::cout << "[PASS] " << name << '\n';
    } catch (const std::exception& error) {
      ++failures;
      std::cerr << "[FAIL] " << name << ": " << error.what() << '\n';
    }
  };

  run("fixture hashes", testFixtureHashes);
  run("default golden", testDefaultGolden);
  run("default boundaries", testDefaultBoundaries);
  run("feature golden", testFeatureGolden);
  run("previous-side edge golden", testPreviousEdgeGolden);
  run("next-side edge golden", testNextEdgeGolden);
  run("wire golden", testWireGolden);
  run("small-plane golden", testSmallPlaneGolden);
  run("previous-edge distance threshold",
      testPreviousEdgeDistanceThreshold);
  run("next-edge distance threshold", testNextEdgeDistanceThreshold);
  run("small-plane distance threshold", testSmallPlaneDistanceThreshold);
  run("plane interruption golden", testPlaneInterruptionGolden);
  run("feature scan boundaries", testFeatureScanBoundaries);
  run("feature defect cases", testFeatureDefectCases);
  run("finite feature geometry", testFiniteFeatureGeometry);
  run("config validation", testConfigValidation);
  run("scan capacity bound", testScanCapacityBound);
  run("capacity stability 10000 frames", testCapacityStability);
  run("representative 100000-point throughput",
      testRepresentativeFrameThroughput);

  return failures == 0 ? 0 : 1;
}
