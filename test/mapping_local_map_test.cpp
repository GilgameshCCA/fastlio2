#include "local_map.hpp"
#include "local_map_test_access.hpp"
#include "mapping_fixture_support.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

namespace {

using fast_lio::core::LocalMap;
using fast_lio::core::LocalMapBox;
using fast_lio::core::LocalMapInitializationStatus;
using fast_lio::core::LocalMapNeighbors;
using fast_lio::core::LocalMapStatistics;
using fast_lio::core::LocalMapTestAccess;
using fast_lio::core::LocalMapUpdate;
using fast_lio::core::mapping::Point;
using fast_lio::core::mapping::PointVector;
using fast_lio::test_support::MappingFixture;
using fast_lio::test_support::MappingFixtureRow;
using fast_lio::test_support::mappingFixtureDouble;
using fast_lio::test_support::mappingFixtureSize;
using fast_lio::test_support::requireMappingFixture;

// Copies one fixture neighbor list into the production fixed-prefix value.
LocalMapNeighbors fixedNeighbors(const PointVector& points) {
  requireMappingFixture(
      points.size() <=
          static_cast<std::size_t>(
              fast_lio::core::mapping::kNearestNeighborCount),
      "fixture neighbor count exceeds the production fixed prefix");
  LocalMapNeighbors result;
  result.size = points.size();
  std::copy(points.begin(), points.end(), result.points.begin());
  return result;
}

// Uses the frozen point-field tolerance for one scalar.
void requireNear(
    double actual,
    double expected,
    const std::string& field_name) {
  const double difference = std::fabs(actual - expected);
  const double scale =
      std::max(std::fabs(actual), std::fabs(expected));
  requireMappingFixture(
      difference <= 1e-6 + 1e-6 * scale,
      field_name + " differs from the legacy fixture");
}

// Compares every PointXYZINormal field with one expected TSV point row.
void requirePoint(
    const Point& actual,
    const MappingFixtureRow& expected,
    const std::string& field_name) {
  requireMappingFixture(
      expected.size() == 10,
      field_name + " expected point schema changed");
  const std::array<float, 8> fields{
      actual.x,
      actual.y,
      actual.z,
      actual.intensity,
      actual.normal_x,
      actual.normal_y,
      actual.normal_z,
      actual.curvature};
  for (std::size_t index = 0; index < fields.size(); ++index) {
    requireNear(
        fields[index],
        mappingFixtureDouble(
            expected[index + 2],
            field_name),
        field_name);
  }
}

// Defines the canonical full-point ordering used by the frozen oracle.
bool pointLess(const Point& left, const Point& right) {
  return std::tie(
             left.x,
             left.y,
             left.z,
             left.intensity,
             left.normal_x,
             left.normal_y,
             left.normal_z,
             left.curvature) <
      std::tie(
             right.x,
             right.y,
             right.z,
             right.intensity,
             right.normal_x,
             right.normal_y,
             right.normal_z,
             right.curvature);
}

// Compares one copied valid tree with its canonical expected point rows.
void requireTree(
    LocalMap& map,
    const MappingFixture& fixture,
    const std::string& prefix) {
  PointVector actual =
      LocalMapTestAccess::copyValidPoints(map);
  std::sort(actual.begin(), actual.end(), pointLess);
  const auto& expected_points = fixture.expected(prefix);
  requireMappingFixture(
      actual.size() == expected_points.size(),
      prefix + " valid point count differs");
  for (std::size_t index = 0; index < actual.size(); ++index) {
    requireMappingFixture(
        mappingFixtureSize(
            expected_points[index][1],
            prefix + " point index") == index,
        prefix + " expected point order changed");
    requirePoint(
        actual[index],
        expected_points[index],
        prefix + " point");
  }
}

// Compares current total/valid counts with a frozen count row.
void requireTreeCounts(
    LocalMap& map,
    const MappingFixture& fixture,
    const std::string& record_name) {
  const auto& rows = fixture.expected(record_name);
  requireMappingFixture(
      rows.size() == 1 && rows[0].size() == 4,
      record_name + " count schema changed");
  const LocalMapStatistics statistics = map.statistics();
  requireMappingFixture(
      statistics.total_point_count ==
          mappingFixtureSize(rows[0][1], record_name) &&
      statistics.valid_point_count ==
          mappingFixtureSize(rows[0][2], record_name),
      record_name + " tree counts differ");
  requireMappingFixture(
      LocalMapTestAccess::copyValidPoints(map).size() ==
          mappingFixtureSize(rows[0][3], record_name),
      record_name + " flattened count differs");
}

// Compares one current local cube with the frozen alternating min/max row.
void requireLocalBox(
    const LocalMapBox& actual,
    const MappingFixtureRow& expected,
    const std::string& field_name) {
  requireMappingFixture(
      expected.size() == 8,
      field_name + " box schema changed");
  for (std::size_t axis = 0; axis < 3; ++axis) {
    requireNear(
        actual.minimum[axis],
        mappingFixtureDouble(
            expected[axis * 2 + 2],
            field_name),
        field_name);
    requireNear(
        actual.maximum[axis],
        mappingFixtureDouble(
            expected[axis * 2 + 3],
            field_name),
        field_name);
  }
}

// Compares one FOV update, current box, counts, and valid tree contents.
void requireLocalStep(
    LocalMap& map,
    const LocalMapUpdate& update,
    const MappingFixture& fixture,
    const std::string& prefix) {
  const auto& summary = fixture.expected(prefix + "_summary");
  requireMappingFixture(
      summary.size() == 1 && summary[0].size() == 3,
      prefix + " summary schema changed");
  requireMappingFixture(
      update.deleted_point_count ==
          mappingFixtureSize(summary[0][1], prefix) &&
      update.deletion_boxes.size() ==
          mappingFixtureSize(summary[0][2], prefix),
      prefix + " deletion summary differs");

  const LocalMapStatistics statistics = map.statistics();
  requireMappingFixture(
      statistics.box_initialized,
      prefix + " local box was not initialized");
  requireLocalBox(
      statistics.local_box,
      fixture.expected(prefix + "_local_box")[0],
      prefix + " local box");

  const auto delete_record = prefix + "_delete_box";
  if (!update.deletion_boxes.empty()) {
    const auto& expected_boxes = fixture.expected(delete_record);
    requireMappingFixture(
        expected_boxes.size() == update.deletion_boxes.size(),
        prefix + " deletion box count differs");
    for (std::size_t index = 0;
         index < update.deletion_boxes.size();
         ++index) {
      requireLocalBox(
          update.deletion_boxes[index],
          expected_boxes[index],
          prefix + " deletion box");
    }
  }
  requireTreeCounts(
      map,
      fixture,
      prefix + "_tree_counts");
  requireTree(
      map,
      fixture,
      prefix + "_tree");
}

// Replays one frozen local-cube path and compares every recorded position.
void replayLocalCase(
    const MappingFixture& fixture,
    const std::string& case_name,
    const std::vector<std::string>& record_prefixes) {
  const double cube_length =
      fixture.number(case_name, "cube_length");
  const double detection_range =
      fixture.number(case_name, "detection_range");
  LocalMap map(0.5, cube_length, detection_range);
  requireMappingFixture(
      map.initialize(
          fixture.points(case_name, "initial_points")) ==
          LocalMapInitializationStatus::kInitialized,
      case_name + " initial tree was not built");

  for (const auto& position :
       fixture.positions(case_name, "warmup_positions")) {
    map.updateFieldOfView(position);
  }
  const auto recorded =
      fixture.positions(case_name, "recorded_positions");
  requireMappingFixture(
      recorded.size() == record_prefixes.size(),
      case_name + " recorded step count changed");
  for (std::size_t index = 0; index < recorded.size(); ++index) {
    requireLocalStep(
        map,
        map.updateFieldOfView(recorded[index]),
        fixture,
        record_prefixes[index]);
  }
}

// Verifies guarded construction, direct query order, and repeated Build cleanup.
void verifyTreeBoundary(const MappingFixture& fixture) {
  LocalMap map(0.5, 1000.0, 100.0);
  PointVector five(
      static_cast<std::size_t>(
          fast_lio::core::mapping::kNearestNeighborCount));
  requireMappingFixture(
      map.initialize(five) ==
          LocalMapInitializationStatus::kDeferred &&
      !map.statistics().tree_initialized,
      "five-point map initialization did not defer");

  const PointVector build_points =
      fixture.points("tree_sequence", "build_points");
  requireMappingFixture(
      map.initialize(build_points) ==
          LocalMapInitializationStatus::kInitialized &&
      map.initialize(build_points) ==
          LocalMapInitializationStatus::kAlreadyInitialized,
      "first-map construction status differs");
  requireTreeCounts(map, fixture, "tree_build_counts");
  requireTree(map, fixture, "tree_build");
  const LocalMapStatistics stable_statistics = map.statistics();
  LocalMapTestAccess::makeNextValidPointCountUnavailable(map);
  const LocalMapStatistics unavailable_statistics = map.statistics();
  requireMappingFixture(
      stable_statistics.valid_point_count_is_fresh &&
          !unavailable_statistics.valid_point_count_is_fresh &&
          unavailable_statistics.valid_point_count ==
              stable_statistics.valid_point_count,
      "unavailable valid count did not return the nonblocking snapshot");

  const LocalMapNeighbors nearest =
      map.nearest(fixture.point("tree_sequence", "query"));
  const auto& expected_points =
      fixture.expected("tree_query");
  const auto& expected_distances =
      fixture.expected("tree_query_distance");
  requireMappingFixture(
      nearest.size == expected_points.size() &&
      nearest.size == expected_distances.size(),
      "tree query result count differs");
  for (std::size_t index = 0; index < nearest.size; ++index) {
    requirePoint(
        nearest.points[index],
        expected_points[index],
        "tree query point");
    requireNear(
        nearest.squared_distances[index],
        mappingFixtureDouble(
            expected_distances[index][2],
            "tree query distance"),
        "tree query distance");
  }

  LocalMapTestAccess::rebuildUnchecked(map, build_points);
  LocalMapTestAccess::rebuildUnchecked(map, build_points);
  requireTree(map, fixture, "tree_build");
}

// Proves both test faults occur only after their real Add_Points mutation.
void verifyInsertionFaultLocations(const MappingFixture& fixture) {
  const PointVector build_points =
      fixture.points("tree_sequence", "build_points");

  {
    LocalMap downsampled_map(0.5, 1000.0, 100.0);
    LocalMapTestAccess::rebuildUnchecked(
        downsampled_map, build_points);
    Point downsampled_point;
    downsampled_point.x = 60.0F;
    downsampled_point.y = 61.0F;
    downsampled_point.z = 62.0F;
    LocalMapTestAccess::failNextInsertAfterDownsampledAdd(
        downsampled_map);
    bool downsampled_fault = false;
    try {
      (void)downsampled_map.insert(
          {downsampled_point},
          {LocalMapNeighbors{}},
          false);
    } catch (const std::runtime_error&) {
      downsampled_fault = true;
    }
    requireMappingFixture(
        downsampled_fault &&
            LocalMapTestAccess::copyValidPoints(
                downsampled_map).size() >
                build_points.size(),
        "downsampled insertion fault did not follow a real mutation");
  }

  {
    LocalMap direct_map(0.5, 1000.0, 100.0);
    LocalMapTestAccess::rebuildUnchecked(
        direct_map, build_points);
    Point direct_point;
    direct_point.x = 70.0F;
    direct_point.y = 71.0F;
    direct_point.z = 72.0F;
    Point distant_neighbor;
    distant_neighbor.x = -70.0F;
    distant_neighbor.y = -71.0F;
    distant_neighbor.z = -72.0F;
    LocalMapTestAccess::failNextInsertAfterDirectAdd(direct_map);
    bool direct_fault = false;
    try {
      (void)direct_map.insert(
          {direct_point},
          {fixedNeighbors(PointVector{distant_neighbor})},
          true);
    } catch (const std::runtime_error&) {
      direct_fault = true;
    }
    requireMappingFixture(
        direct_fault &&
            LocalMapTestAccess::copyValidPoints(direct_map).size() >
                build_points.size(),
        "direct insertion fault did not follow a real mutation");
  }
}

// Replays one frozen incremental insertion case.
void verifyInsertionCase(
    const MappingFixture& fixture,
    const std::string& case_name) {
  const double leaf =
      fixture.number(case_name, "filter_size_map");
  LocalMap map(leaf, 1000.0, 100.0);
  LocalMapTestAccess::rebuildUnchecked(
      map,
      fixture.points(case_name, "initial_points"));

  PointVector world_points{
      fixture.point(case_name, "scan_point")};
  std::vector<LocalMapNeighbors> neighbors{
      fixedNeighbors(fixture.points(case_name, "neighbors"))};
  const auto insertion = map.insert(
      world_points,
      neighbors,
      fixture.boolean(case_name, "ekf_initialized"));
  const auto& summary =
      fixture.expected(case_name + "_summary");
  requireMappingFixture(
      summary.size() == 1 &&
      insertion.insertedPointCount() ==
          mappingFixtureSize(summary[0][1], case_name),
      case_name + " insertion count differs");
  requireTreeCounts(
      map,
      fixture,
      case_name + "_tree_counts");
  requireTree(
      map,
      fixture,
      case_name + "_tree");
}

}  // namespace

// Replays frozen task-3 local-map fixtures through the production component.
void verifyLocalMapContract() {
  const MappingFixture fixture;
  verifyTreeBoundary(fixture);
  verifyInsertionFaultLocations(fixture);
  replayLocalCase(
      fixture,
      "local_initialize",
      {"local_initialize"});
  replayLocalCase(
      fixture,
      "local_no_move",
      {"local_no_move"});
  replayLocalCase(
      fixture,
      "local_single_axis",
      {"local_single_axis"});
  replayLocalCase(
      fixture,
      "local_multi_axis",
      {"local_multi_axis"});
  replayLocalCase(
      fixture,
      "local_round_trip",
      {"local_round_trip_out", "local_round_trip_home"});
  verifyInsertionCase(fixture, "incremental_downsample");
  verifyInsertionCase(fixture, "incremental_no_downsample");
}
