#include "mapping_fixture_support.hpp"

#include <boost/property_tree/json_parser.hpp>

#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace fast_lio {
namespace test_support {
namespace {

// Splits one unquoted stable TSV row.
MappingFixtureRow splitTabRow(const std::string& line) {
  MappingFixtureRow fields;
  std::istringstream stream(line);
  std::string field;
  while (std::getline(stream, field, '\t')) {
    fields.push_back(field);
  }
  return fields;
}

// Returns a required named case subtree.
const boost::property_tree::ptree& caseTree(
    const boost::property_tree::ptree& root,
    const std::string& case_name) {
  return root.get_child("cases." + case_name);
}

// Converts one eight-value JSON array into the frozen point representation.
core::mapping::Point parsePoint(
    const boost::property_tree::ptree& values,
    const std::string& field_name) {
  std::array<float, 8> fields{};
  std::size_t index = 0;
  for (const auto& value : values) {
    requireMappingFixture(
        index < fields.size(),
        field_name + " point has too many fields");
    fields[index++] = static_cast<float>(
        value.second.get_value<double>());
  }
  requireMappingFixture(
      index == fields.size(),
      field_name + " point field count changed");

  core::mapping::Point point;
  point.x = fields[0];
  point.y = fields[1];
  point.z = fields[2];
  point.intensity = fields[3];
  point.normal_x = fields[4];
  point.normal_y = fields[5];
  point.normal_z = fields[6];
  point.curvature = fields[7];
  return point;
}

// Converts one three-value JSON array into a world position.
std::array<double, 3> parsePosition(
    const boost::property_tree::ptree& values,
    const std::string& field_name) {
  std::array<double, 3> position{};
  std::size_t index = 0;
  for (const auto& value : values) {
    requireMappingFixture(
        index < position.size(),
        field_name + " position has too many fields");
    position[index++] = value.second.get_value<double>();
  }
  requireMappingFixture(
      index == position.size(),
      field_name + " position field count changed");
  return position;
}

// Appends every nonempty row from one required frozen expected table.
void loadExpectedFile(
    const std::string& file_name,
    std::map<std::string, std::vector<MappingFixtureRow>>& rows) {
  std::ifstream input(file_name);
  requireMappingFixture(
      input.is_open(),
      "cannot open " + file_name);
  std::string line;
  while (std::getline(input, line)) {
    if (line.empty()) {
      continue;
    }
    MappingFixtureRow row = splitTabRow(line);
    requireMappingFixture(
        !row.empty() && !row.front().empty(),
        file_name + " contains an empty expected record name");
    rows[row.front()].push_back(std::move(row));
  }
}

}  // namespace

// Loads the frozen JSON input and every expected-table contract.
MappingFixture::MappingFixture() {
  boost::property_tree::read_json(
      "normal_equivalence_input.json",
      root_);

  const std::array<const char*, 3> expected_files{
      "legacy_equivalence_expected.tsv",
      "legacy_control_flow_expected.tsv",
      "d3_contract_expected.tsv"};
  for (const char* file_name : expected_files) {
    loadExpectedFile(file_name, expected_rows_);
  }
}

// Loads every point from one required case array.
core::mapping::PointVector MappingFixture::points(
    const std::string& case_name,
    const std::string& field_name) const {
  core::mapping::PointVector result;
  const auto& values =
      caseTree(root_, case_name).get_child(field_name);
  result.reserve(values.size());
  for (const auto& value : values) {
    result.push_back(parsePoint(
        value.second,
        case_name + "." + field_name));
  }
  return result;
}

// Loads one required case point.
core::mapping::Point MappingFixture::point(
    const std::string& case_name,
    const std::string& field_name) const {
  return parsePoint(
      caseTree(root_, case_name).get_child(field_name),
      case_name + "." + field_name);
}

// Loads one required array while rejecting non-finite numeric fields.
std::vector<double> MappingFixture::numbers(
    const std::string& case_name,
    const std::string& field_name) const {
  std::vector<double> result;
  const auto& values =
      caseTree(root_, case_name).get_child(field_name);
  result.reserve(values.size());
  for (const auto& value : values) {
    const double number = value.second.get_value<double>();
    requireMappingFixture(
        std::isfinite(number),
        case_name + "." + field_name + " is not finite");
    result.push_back(number);
  }
  return result;
}

// Builds one complete cloud from case points and shared metadata fields.
MappingDownsampleInput MappingFixture::downsampleInput(
    const std::string& case_name) const {
  MappingDownsampleInput result;
  const auto& input_case = caseTree(root_, case_name);
  const auto explicit_points =
      input_case.get_child_optional("points");
  if (explicit_points.has_value()) {
    result.cloud.points.reserve(explicit_points->size());
    for (const auto& value : *explicit_points) {
      result.cloud.points.push_back(parsePoint(
          value.second, case_name + ".points"));
    }
  } else {
    requireMappingFixture(
        input_case.get<std::string>("generator") == "repeat_point",
        case_name + " has an unknown point generator");
    const std::size_t count =
        input_case.get<std::size_t>("count");
    const core::mapping::Point point = parsePoint(
        input_case.get_child("point"),
        case_name + ".point");
    result.cloud.points.assign(count, point);
  }

  const auto& shared = root_.get_child("shared");
  const auto& leaf_values =
      shared.get_child("scan_voxel_leaf_size");
  std::array<double, 3> leaf{};
  std::size_t leaf_index = 0;
  for (const auto& value : leaf_values) {
    requireMappingFixture(
        leaf_index < leaf.size(),
        "shared scan voxel leaf has too many fields");
    leaf[leaf_index++] = value.second.get_value<double>();
  }
  requireMappingFixture(
      leaf_index == leaf.size() &&
          leaf[0] == leaf[1] &&
          leaf[1] == leaf[2] &&
          std::isfinite(leaf[0]) &&
          leaf[0] > 0.0,
      "shared scan voxel leaf is not finite, positive, and uniform");
  result.voxel_leaf_size = leaf[0];

  const auto& metadata = shared.get_child("cloud_metadata");
  const std::uint32_t sequence =
      input_case.get<std::uint32_t>("metadata_sequence");
  result.cloud.header.seq = sequence;
  requireMappingFixture(
      metadata.get<std::string>("stamp_formula") ==
          "1000000 + metadata_sequence",
      "shared cloud stamp formula changed");
  result.cloud.header.stamp = 1000000ULL + sequence;
  result.cloud.header.frame_id =
      metadata.get<std::string>("frame_id");
  result.cloud.width =
      static_cast<std::uint32_t>(result.cloud.size());
  result.cloud.height =
      metadata.get<std::uint32_t>("height");
  result.cloud.is_dense =
      metadata.get<bool>("is_dense");

  const auto& origin_values =
      metadata.get_child("sensor_origin");
  std::size_t origin_index = 0;
  for (const auto& value : origin_values) {
    requireMappingFixture(
        origin_index < 4,
        "shared sensor origin has too many fields");
    result.cloud.sensor_origin_[
        static_cast<Eigen::Index>(origin_index++)] =
        value.second.get_value<float>();
  }
  requireMappingFixture(
      origin_index == 4,
      "shared sensor origin field count changed");

  const auto& orientation_values =
      metadata.get_child("sensor_orientation_xyzw_source");
  std::array<float, 4> orientation{};
  std::size_t orientation_index = 0;
  for (const auto& value : orientation_values) {
    requireMappingFixture(
        orientation_index < orientation.size(),
        "shared sensor orientation has too many fields");
    orientation[orientation_index++] =
        value.second.get_value<float>();
  }
  requireMappingFixture(
      orientation_index == orientation.size() &&
          metadata.get<bool>("sensor_orientation_normalized"),
      "shared sensor orientation contract changed");
  result.cloud.sensor_orientation_ = Eigen::Quaternionf(
      orientation[3],
      orientation[0],
      orientation[1],
      orientation[2]).normalized();
  return result;
}

// Loads every position from one required case array.
std::vector<std::array<double, 3>> MappingFixture::positions(
    const std::string& case_name,
    const std::string& field_name) const {
  std::vector<std::array<double, 3>> result;
  const auto& values =
      caseTree(root_, case_name).get_child(field_name);
  result.reserve(values.size());
  for (const auto& value : values) {
    result.push_back(parsePosition(
        value.second,
        case_name + "." + field_name));
  }
  return result;
}

// Loads and validates one finite numeric case field.
double MappingFixture::number(
    const std::string& case_name,
    const std::string& field_name) const {
  const double value =
      caseTree(root_, case_name).get<double>(field_name);
  requireMappingFixture(
      std::isfinite(value),
      case_name + "." + field_name + " is not finite");
  return value;
}

// Loads one exact JSON boolean case field.
bool MappingFixture::boolean(
    const std::string& case_name,
    const std::string& field_name) const {
  return caseTree(root_, case_name).get<bool>(field_name);
}

// Loads one exact string case field.
std::string MappingFixture::text(
    const std::string& case_name,
    const std::string& field_name) const {
  return caseTree(root_, case_name).get<std::string>(field_name);
}

// Returns required expected rows without permitting an absent oracle record.
const std::vector<MappingFixtureRow>& MappingFixture::expected(
    const std::string& record_name) const {
  const auto found = expected_rows_.find(record_name);
  requireMappingFixture(
      found != expected_rows_.end(),
      "missing expected record " + record_name);
  return found->second;
}

// Throws one stable runtime error when a fixture assertion fails.
void requireMappingFixture(
    bool condition,
    const std::string& message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

// Parses one expected-table finite scalar.
double mappingFixtureDouble(
    const std::string& text,
    const std::string& field_name) {
  const double value = std::stod(text);
  requireMappingFixture(
      std::isfinite(value),
      field_name + " is not finite");
  return value;
}

// Parses one expected-table nonnegative size.
std::size_t mappingFixtureSize(
    const std::string& text,
    const std::string& field_name) {
  try {
    return static_cast<std::size_t>(std::stoull(text));
  } catch (const std::exception&) {
    throw std::runtime_error(
        field_name + " is not a nonnegative size");
  }
}

}  // namespace test_support
}  // namespace fast_lio
