#ifndef FAST_LIO_TEST_MAPPING_FIXTURE_SUPPORT_HPP
#define FAST_LIO_TEST_MAPPING_FIXTURE_SUPPORT_HPP

#include "mapping_math.hpp"

#include <boost/property_tree/ptree.hpp>
#include <pcl/point_cloud.h>

#include <array>
#include <cstddef>
#include <map>
#include <string>
#include <vector>

namespace fast_lio {
namespace test_support {

// One split row from a frozen mapping TSV oracle.
using MappingFixtureRow = std::vector<std::string>;

// Complete input value for one frozen PCL downsampling case.
struct MappingDownsampleInput {
  // Source cloud including all metadata consumed by PCL.
  pcl::PointCloud<core::mapping::Point> cloud;
  // Uniform legacy x/y/z voxel leaf size.
  double voxel_leaf_size = 0.0;
};

/**
 * Strict reader for the frozen third-phase mapping input and expected tables.
 *
 * Tests run with test/data/mapping_engine as their working directory. This
 * reader exposes copied scalar/point/position values and exact TSV rows; it
 * performs no production mutation and must not synthesize missing fields.
 */
class MappingFixture {
 public:
  // Loads the mapping input and all three frozen expected TSV tables.
  MappingFixture();

  // Loads one named array of full PointXYZINormal fixture values.
  core::mapping::PointVector points(
      const std::string& case_name,
      const std::string& field_name) const;

  // Loads one named full PointXYZINormal fixture value.
  core::mapping::Point point(
      const std::string& case_name,
      const std::string& field_name) const;

  // Loads one named finite numeric array.
  std::vector<double> numbers(
      const std::string& case_name,
      const std::string& field_name) const;

  // Builds one explicit or procedural scan with shared frozen metadata.
  MappingDownsampleInput downsampleInput(
      const std::string& case_name) const;

  // Loads one named sequence of x/y/z positions.
  std::vector<std::array<double, 3>> positions(
      const std::string& case_name,
      const std::string& field_name) const;

  // Loads one finite numeric value from a named case field.
  double number(
      const std::string& case_name,
      const std::string& field_name) const;

  // Loads one exact boolean from a named case field.
  bool boolean(
      const std::string& case_name,
      const std::string& field_name) const;

  // Loads one required string from a named case field.
  std::string text(
      const std::string& case_name,
      const std::string& field_name) const;

  // Returns all exact expected rows with one record name.
  const std::vector<MappingFixtureRow>& expected(
      const std::string& record_name) const;

 private:
  boost::property_tree::ptree root_;
  std::map<std::string, std::vector<MappingFixtureRow>>
      expected_rows_;
};

// Stops a fixture test with one precise diagnostic.
void requireMappingFixture(
    bool condition,
    const std::string& message);

// Parses one finite fixture scalar.
double mappingFixtureDouble(
    const std::string& text,
    const std::string& field_name);

// Parses one nonnegative fixture size.
std::size_t mappingFixtureSize(
    const std::string& text,
    const std::string& field_name);

}  // namespace test_support
}  // namespace fast_lio

#endif  // FAST_LIO_TEST_MAPPING_FIXTURE_SUPPORT_HPP
