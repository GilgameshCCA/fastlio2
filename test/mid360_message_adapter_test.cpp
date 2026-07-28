#include "ros1/mid360_message_adapter.hpp"
#include "ros1/lidar_buffer_state.hpp"

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <cmath>
#include <cstdint>
#include <deque>
#include <fstream>
#include <iostream>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using fast_lio::core::Mid360Frame;
using fast_lio::core::Mid360Preprocessor;
using fast_lio::core::Mid360PreprocessorConfig;
using PointCloud = pcl::PointCloud<pcl::PointXYZINormal>;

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

livox_ros_driver::CustomMsg readInput(
    const std::string& path, double timestamp_seconds) {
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

  livox_ros_driver::CustomMsg message;
  message.header.stamp.fromSec(timestamp_seconds);
  std::size_t line_number = 1;
  while (std::getline(input, line)) {
    ++line_number;
    const std::vector<std::string> fields =
        splitCsv(path, line_number, line, 7);
    livox_ros_driver::CustomPoint point;
    point.x = parseFloat(path, line_number, fields[0], "x");
    point.y = parseFloat(path, line_number, fields[1], "y");
    point.z = parseFloat(path, line_number, fields[2], "z");
    point.reflectivity = static_cast<std::uint8_t>(parseUnsigned(
        path, line_number, fields[3], "reflectivity", 255));
    point.tag = static_cast<std::uint8_t>(parseUnsigned(
        path, line_number, fields[4], "tag", 255));
    point.line = static_cast<std::uint8_t>(parseUnsigned(
        path, line_number, fields[5], "line", 255));
    point.offset_time = static_cast<std::uint32_t>(parseUnsigned(
        path,
        line_number,
        fields[6],
        "offset_time",
        std::numeric_limits<std::uint32_t>::max()));
    message.points.push_back(point);
  }
  if (!input.eof()) {
    throw std::runtime_error("failed while reading input fixture: " + path);
  }
  message.point_num = static_cast<std::uint32_t>(message.points.size());
  return message;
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
  require(
      actual.width == actual.points.size(),
      "point cloud width does not match point count");
  require(actual.height == 1, "point cloud height is not 1");
  require(actual.is_dense, "point cloud is not dense");
}

livox_ros_driver::CustomPoint makePoint(
    float x,
    float y,
    float z,
    std::uint8_t reflectivity,
    std::uint8_t tag,
    std::uint8_t line,
    std::uint32_t offset_time) {
  livox_ros_driver::CustomPoint point;
  point.x = x;
  point.y = y;
  point.z = z;
  point.reflectivity = reflectivity;
  point.tag = tag;
  point.line = line;
  point.offset_time = offset_time;
  return point;
}

void testValidConversion() {
  livox_ros_driver::CustomMsg message;
  message.header.stamp.fromSec(123.125);
  message.points.push_back(
      makePoint(1, 2, 3, 4, 5, 6, 7));
  message.points.push_back(
      makePoint(-8, -9, -10, 11, 12, 13, 14));
  message.point_num = 2;

  Mid360Frame frame{};
  require(
      fast_lio::ros1::convertMid360Message(message, frame),
      "valid message was rejected");
  require(
      frame.timestamp_seconds == message.header.stamp.toSec(),
      "timestamp was not copied");
  require(frame.points.size() == 2, "point count was not copied");

  require(frame.points[0].x == 1, "first x was not copied");
  require(frame.points[0].y == 2, "first y was not copied");
  require(frame.points[0].z == 3, "first z was not copied");
  require(frame.points[0].reflectivity == 4, "first reflectivity changed");
  require(frame.points[0].tag == 5, "first tag changed");
  require(frame.points[0].line == 6, "first line changed");
  require(frame.points[0].offset_time == 7, "first offset_time changed");

  require(frame.points[1].x == -8, "point order or second x changed");
  require(frame.points[1].y == -9, "second y was not copied");
  require(frame.points[1].z == -10, "second z was not copied");
  require(frame.points[1].reflectivity == 11, "second reflectivity changed");
  require(frame.points[1].tag == 12, "second tag changed");
  require(frame.points[1].line == 13, "second line changed");
  require(frame.points[1].offset_time == 14, "second offset_time changed");
}

void testLengthMismatch() {
  livox_ros_driver::CustomMsg message;
  message.header.stamp.fromSec(1);
  message.points.push_back(makePoint(1, 2, 3, 4, 5, 6, 7));
  message.point_num = 2;

  Mid360Frame frame{};
  frame.timestamp_seconds = 99;
  frame.points.push_back(
      fast_lio::core::Mid360Point{8, 9, 10, 11, 12, 13, 14});
  require(
      !fast_lio::ros1::convertMid360Message(message, frame),
      "length-mismatched message was accepted");
  require(frame.timestamp_seconds == 99, "rejected frame changed timestamp");
  require(frame.points.size() == 1, "rejected frame changed points");
  require(frame.points[0].x == 8, "rejected frame changed point data");
}

void testDefaultParameterMapping() {
  const Mid360PreprocessorConfig config =
      fast_lio::ros1::makeMid360PreprocessorConfig(
          false, 16, 0.01, 2);
  require(!config.feature_enabled, "feature default was not mapped");
  require(config.scan_lines == 16, "scan-line default was not mapped");
  require(config.blind == 0.01, "blind default was not mapped");
  require(
      config.point_filter_num == 2,
      "point-filter default was not mapped");
}

void testTimestampRollbackReset() {
  std::deque<int> lidar_buffer{10, 20};
  std::deque<double> time_buffer{100.0, 200.0};
  bool lidar_pushed = true;

  fast_lio::ros1::resetLidarBufferState(
      lidar_buffer, time_buffer, lidar_pushed);

  require(lidar_buffer.empty(), "rollback left queued point clouds");
  require(time_buffer.empty(), "rollback left queued timestamps");
  require(!lidar_pushed, "rollback left a pending point cloud");

  lidar_buffer.push_back(30);
  time_buffer.push_back(50.0);
  require(
      lidar_buffer.front() == 30 && time_buffer.front() == 50.0,
      "new point cloud and timestamp were not paired after rollback");
}

void testFixture(
    const std::string& input_path,
    const std::string& expected_path,
    bool feature_enabled) {
  const livox_ros_driver::CustomMsg message =
      readInput(input_path, 456.75);
  Mid360Frame frame{};
  require(
      fast_lio::ros1::convertMid360Message(message, frame),
      "fixture message was rejected");
  require(frame.timestamp_seconds == 456.75, "fixture timestamp changed");

  Mid360Preprocessor preprocessor(
      fast_lio::ros1::makeMid360PreprocessorConfig(
          feature_enabled, 4, 0.5, 3));
  PointCloud output;
  output.push_back(pcl::PointXYZINormal{});
  preprocessor.process(frame, output);
  requireEquivalent(output, readExpected(expected_path));
}

void testDefaultFixture() {
  testFixture("default_input.csv", "default_expected.csv", false);
}

void testFeatureFixture() {
  testFixture("feature_input.csv", "feature_expected.csv", true);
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

  run("valid field conversion and order", testValidConversion);
  run("length mismatch rejection", testLengthMismatch);
  run("default parameter mapping", testDefaultParameterMapping);
  run("timestamp rollback resets paired queues", testTimestampRollbackReset);
  run("default fixture through adapter", testDefaultFixture);
  run("feature fixture through adapter", testFeatureFixture);

  return failures == 0 ? 0 : 1;
}
