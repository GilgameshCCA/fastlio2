#include <cerrno>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "preprocess.h"

#ifdef FAST_LIO_LEGACY_BASELINE_TRACE
void fast_lio_legacy_trace_reset();
std::size_t fast_lio_legacy_give_feature_calls();
std::size_t fast_lio_legacy_plane_judge_calls();
std::size_t fast_lio_legacy_end_extension_calls();
std::size_t fast_lio_legacy_blind_neighbor_skips();
std::size_t fast_lio_legacy_all_blind_returns();
#endif

namespace {

const char kInputHeader[] =
    "x,y,z,reflectivity,tag,line,offset_time";
const char kOutputHeader[] =
    "x,y,z,intensity,curvature";

std::runtime_error CsvError(
    const std::string &path, std::size_t line, const std::string &message) {
  std::ostringstream error;
  error << path << ':' << line << ": " << message;
  return std::runtime_error(error.str());
}

std::vector<std::string> SplitCsvRow(
    const std::string &path, std::size_t line_number,
    const std::string &line) {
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
  if (fields.size() != 7) {
    throw CsvError(path, line_number, "expected 7 columns");
  }
  return fields;
}

float ParseCoordinate(
    const std::string &path, std::size_t line_number,
    const std::string &field, const char *name) {
  std::istringstream parser(field);
  parser.imbue(std::locale::classic());
  parser >> std::noskipws;

  double value = 0.0;
  parser >> value;
  if (!parser || !parser.eof() || !std::isfinite(value) ||
      value < -std::numeric_limits<float>::max() ||
      value > std::numeric_limits<float>::max()) {
    throw CsvError(path, line_number, std::string("invalid ") + name);
  }

  const float converted = static_cast<float>(value);
  if (!std::isfinite(converted)) {
    throw CsvError(path, line_number, std::string("invalid ") + name);
  }
  return converted;
}

std::uint64_t ParseUnsigned(
    const std::string &path, std::size_t line_number,
    const std::string &field, const char *name, std::uint64_t maximum) {
  if (field.empty()) {
    throw CsvError(path, line_number, std::string("invalid ") + name);
  }

  std::uint64_t value = 0;
  for (std::string::const_iterator it = field.begin(); it != field.end(); ++it) {
    if (*it < '0' || *it > '9') {
      throw CsvError(path, line_number, std::string("invalid ") + name);
    }
    const std::uint64_t digit = static_cast<std::uint64_t>(*it - '0');
    if (value > (maximum - digit) / 10) {
      throw CsvError(path, line_number, std::string(name) + " out of range");
    }
    value = value * 10 + digit;
  }
  return value;
}

livox_ros_driver::CustomMsg::Ptr ReadInput(const std::string &path) {
  std::ifstream input(path.c_str());
  input.imbue(std::locale::classic());
  if (!input) {
    throw std::runtime_error("cannot open input file: " + path);
  }

  std::string line;
  if (!std::getline(input, line) || line != kInputHeader) {
    throw CsvError(path, 1, "invalid header");
  }

  livox_ros_driver::CustomMsg::Ptr message(
      new livox_ros_driver::CustomMsg);
  std::size_t line_number = 1;
  while (std::getline(input, line)) {
    ++line_number;
    if (line.empty()) {
      throw CsvError(path, line_number, "empty row");
    }

    const std::vector<std::string> fields =
        SplitCsvRow(path, line_number, line);
    livox_ros_driver::CustomPoint point;
    point.x = ParseCoordinate(path, line_number, fields[0], "x");
    point.y = ParseCoordinate(path, line_number, fields[1], "y");
    point.z = ParseCoordinate(path, line_number, fields[2], "z");
    point.reflectivity = static_cast<std::uint8_t>(
        ParseUnsigned(path, line_number, fields[3], "reflectivity", 255));
    point.tag = static_cast<std::uint8_t>(
        ParseUnsigned(path, line_number, fields[4], "tag", 255));
    point.line = static_cast<std::uint8_t>(
        ParseUnsigned(path, line_number, fields[5], "line", 255));
    point.offset_time = static_cast<std::uint32_t>(
        ParseUnsigned(
            path, line_number, fields[6], "offset_time",
            std::numeric_limits<std::uint32_t>::max()));
    message->points.push_back(point);
  }
  if (!input.eof()) {
    throw std::runtime_error("failed while reading input file: " + path);
  }
  if (message->points.size() >
      std::numeric_limits<std::uint32_t>::max()) {
    throw std::runtime_error("too many points in input file: " + path);
  }

  message->point_num =
      static_cast<std::uint32_t>(message->points.size());
  return message;
}

void WriteOutput(
    const std::string &path, const PointCloudXYZI &cloud) {
  std::ofstream output(path.c_str());
  output.imbue(std::locale::classic());
  if (!output) {
    throw std::runtime_error("cannot open output file: " + path);
  }

  output << kOutputHeader << '\n';
  output << std::setprecision(std::numeric_limits<float>::max_digits10);
  for (PointCloudXYZI::const_iterator point = cloud.begin();
       point != cloud.end(); ++point) {
    output << point->x << ',' << point->y << ',' << point->z << ','
           << point->intensity << ',' << point->curvature << '\n';
  }
  if (!output) {
    throw std::runtime_error("failed while writing output file: " + path);
  }
}

bool ParseFeatureFlag(const std::string &value) {
  if (value == "0") {
    return false;
  }
  if (value == "1") {
    return true;
  }
  throw std::runtime_error("feature flag must be 0 or 1");
}

livox_ros_driver::CustomPoint MakePoint(
    float x, float y, float z, std::uint32_t offset_time) {
  livox_ros_driver::CustomPoint point;
  point.x = x;
  point.y = y;
  point.z = z;
  point.reflectivity = 1;
  point.tag = 1;
  point.line = 0;
  point.offset_time = offset_time;
  return point;
}

PointCloudXYZI RunFeatureFrame(
    const livox_ros_driver::CustomMsg::Ptr &message) {
  message->point_num =
      static_cast<std::uint32_t>(message->points.size());

  Preprocess preprocessor;
  preprocessor.N_SCANS = 4;
  preprocessor.set(true, AVIA, 0.5, 3);

  PointCloudXYZI::Ptr output(new PointCloudXYZI);
  const livox_ros_driver::CustomMsg::ConstPtr const_message(message);
  preprocessor.process(const_message, output);
  return *output;
}

void Require(bool condition, const std::string &message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

void RunDefectCases() {
#ifdef FAST_LIO_LEGACY_BASELINE_TRACE
  livox_ros_driver::CustomMsg::Ptr all_blind(
      new livox_ros_driver::CustomMsg);
  all_blind->points.push_back(MakePoint(99, 99, 99, 0));
  for (std::uint32_t index = 0; index < 12; ++index) {
    all_blind->points.push_back(
        MakePoint(0.1f, 0.01f * index, 0, index + 1));
  }
  fast_lio_legacy_trace_reset();
  const PointCloudXYZI all_blind_output = RunFeatureFrame(all_blind);
  Require(all_blind_output.empty(), "all-blind case produced output");
  Require(
      fast_lio_legacy_all_blind_returns() > 0,
      "all-blind return path was not executed");

  livox_ros_driver::CustomMsg::Ptr end_extension(
      new livox_ros_driver::CustomMsg);
  end_extension->points.push_back(MakePoint(99, 99, 99, 0));
  for (std::uint32_t index = 0; index < 12; ++index) {
    end_extension->points.push_back(
        MakePoint(10, 0.01f * index, 0, index + 1));
  }
  fast_lio_legacy_trace_reset();
  const PointCloudXYZI end_extension_output =
      RunFeatureFrame(end_extension);
  Require(
      !end_extension_output.empty(),
      "end-extension case produced no planar output");
  Require(
      fast_lio_legacy_plane_judge_calls() > 0,
      "end-extension case did not enter plane_judge");
  Require(
      fast_lio_legacy_end_extension_calls() > 0,
      "end-extension path was not executed");

  livox_ros_driver::CustomMsg::Ptr blind_neighbor(
      new livox_ros_driver::CustomMsg);
  blind_neighbor->points.push_back(MakePoint(99, 99, 99, 0));
  for (std::uint32_t index = 0; index < 12; ++index) {
    if (index == 5) {
      blind_neighbor->points.push_back(
          MakePoint(0.1f, 0.01f, 0, index + 1));
    } else {
      blind_neighbor->points.push_back(
          MakePoint(5, 0.05f * index, 0, index + 1));
    }
  }
  fast_lio_legacy_trace_reset();
  RunFeatureFrame(blind_neighbor);
  Require(
      fast_lio_legacy_blind_neighbor_skips() >= 2,
      "blind-neighbor paths were not executed");

  std::cerr << "defect cases passed: all_blind=1 end_extension=1"
            << " blind_neighbor=2\n";
#else
  throw std::runtime_error("defect cases require trace instrumentation");
#endif
}

}  // namespace

int main(int argc, char **argv) {
  if (argc == 2 && std::string(argv[1]) == "--run-defect-cases") {
    try {
      RunDefectCases();
    } catch (const std::exception &error) {
      std::cerr << error.what() << '\n';
      return 1;
    }
    return 0;
  }

  if (argc != 4) {
    std::cerr << "usage: " << argv[0]
              << " <feature:0|1> <input.csv> <output.csv>\n";
    return 2;
  }

  try {
    const bool feature_enabled = ParseFeatureFlag(argv[1]);
    const livox_ros_driver::CustomMsg::Ptr message = ReadInput(argv[2]);

    Preprocess preprocessor;
    preprocessor.N_SCANS = 4;
    preprocessor.set(feature_enabled, AVIA, 0.5, 3);

    PointCloudXYZI::Ptr output(new PointCloudXYZI);
    const livox_ros_driver::CustomMsg::ConstPtr const_message(message);
#ifdef FAST_LIO_LEGACY_BASELINE_TRACE
    fast_lio_legacy_trace_reset();
#endif
    preprocessor.process(const_message, output);
    WriteOutput(argv[3], *output);
#ifdef FAST_LIO_LEGACY_BASELINE_TRACE
    std::cerr << "legacy trace: give_feature="
              << fast_lio_legacy_give_feature_calls()
              << " plane_judge=" << fast_lio_legacy_plane_judge_calls()
              << " end_extension="
              << fast_lio_legacy_end_extension_calls()
              << " blind_neighbor="
              << fast_lio_legacy_blind_neighbor_skips()
              << " all_blind="
              << fast_lio_legacy_all_blind_returns() << '\n';
#endif
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }

  return 0;
}
