#include "local_map.hpp"
#include "local_map_test_access.hpp"
#include "mapping_engine_test_access.hpp"
#include "mapping_fixture_support.hpp"
#include "scan_to_map.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using fast_lio::core::LocalMap;
using fast_lio::core::LocalMapTestAccess;
using fast_lio::core::MappingEngineTestAccess;
using fast_lio::core::ImuPointCloud;
using fast_lio::core::ScanToMap;
using fast_lio::core::ScanToMapPointSnapshot;
using fast_lio::core::kMaximumMappingSourcePoints;
using fast_lio::core::mapping::Point;
using fast_lio::core::mapping::PointVector;
using fast_lio::test_support::MappingFixture;
using fast_lio::test_support::MappingDownsampleInput;
using fast_lio::test_support::MappingFixtureRow;
using fast_lio::test_support::mappingFixtureDouble;
using fast_lio::test_support::mappingFixtureSize;
using fast_lio::test_support::requireMappingFixture;

// Uses the frozen point/formula tolerance for one scalar.
void requireMeasurementNear(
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

// Compares all eight point fields with one expected row.
void requireMeasurementPoint(
    const Point& actual,
    const MappingFixtureRow& expected,
    const std::string& field_name) {
  requireMappingFixture(
      expected.size() == 10,
      field_name + " point schema changed");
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
    requireMeasurementNear(
        fields[index],
        mappingFixtureDouble(
            expected[index + 2],
            field_name),
        field_name);
  }
}

// Compares the model's valid/effective/diagnostic and matrix dimensions.
void requireMeasurementResult(
    const MappingFixture& fixture,
    const std::string& case_name,
    const ScanToMap& matcher,
    const esekfom::dyn_share_datastruct<double>& data) {
  const auto& rows =
      fixture.expected(case_name + "_result");
  requireMappingFixture(
      rows.size() == 1 && rows[0].size() == 7,
      case_name + " result schema changed");
  const auto statistics = matcher.statistics();
  requireMappingFixture(
      data.valid ==
          (mappingFixtureSize(rows[0][1], case_name) != 0) &&
      statistics.effective_point_count ==
          mappingFixtureSize(rows[0][2], case_name) &&
      statistics.no_effective_point_diagnostic_count ==
          mappingFixtureSize(rows[0][3], case_name) &&
      static_cast<std::size_t>(data.h.size()) ==
          mappingFixtureSize(rows[0][4], case_name) &&
      static_cast<std::size_t>(data.h_x.rows()) ==
          mappingFixtureSize(rows[0][5], case_name) &&
      static_cast<std::size_t>(data.h_x.cols()) ==
          mappingFixtureSize(rows[0][6], case_name),
      case_name + " result dimensions differ");
}

// Compares all per-index world, selection, neighbor, and distance values.
void requirePerPointResults(
    const MappingFixture& fixture,
    const std::string& case_name,
    const std::vector<ScanToMapPointSnapshot>& snapshots) {
  const auto& world_rows =
      fixture.expected(case_name + "_world");
  const auto& selected_rows =
      fixture.expected(case_name + "_selected");
  const auto& distance_rows =
      fixture.expected(case_name + "_query_distance");
  requireMappingFixture(
      snapshots.size() == world_rows.size() &&
      snapshots.size() == selected_rows.size(),
      case_name + " per-point result count differs");

  std::size_t distance_row = 0;
  for (std::size_t index = 0; index < snapshots.size(); ++index) {
    requireMeasurementPoint(
        snapshots[index].world_point,
        world_rows[index],
        case_name + " world point");
    requireMappingFixture(
        snapshots[index].selected ==
            (mappingFixtureSize(
                 selected_rows[index][2],
                 case_name) != 0),
        case_name + " selection differs");

    const auto& neighbor_rows = fixture.expected(
        case_name + "_nearest_" +
        std::to_string(index));
    requireMappingFixture(
        snapshots[index].neighbors.size() ==
            neighbor_rows.size() &&
        snapshots[index].squared_distances.size() ==
            neighbor_rows.size(),
        case_name + " neighbor count differs");
    for (std::size_t neighbor = 0;
         neighbor < neighbor_rows.size();
         ++neighbor) {
      requireMeasurementPoint(
          snapshots[index].neighbors[neighbor],
          neighbor_rows[neighbor],
          case_name + " neighbor");
      requireMappingFixture(
          distance_row < distance_rows.size(),
          case_name + " distance rows ended early");
      requireMeasurementNear(
          snapshots[index].squared_distances[neighbor],
          mappingFixtureDouble(
              distance_rows[distance_row][3],
              case_name + " distance"),
          case_name + " neighbor distance");
      ++distance_row;
    }
  }
  requireMappingFixture(
      distance_row == distance_rows.size(),
      case_name + " distance row count differs");
}

// Compares the compressed effective points and normals.
void requireEffectiveResults(
    const MappingFixture& fixture,
    const std::string& case_name,
    const ScanToMap& matcher) {
  const PointVector effective =
      matcher.effectiveBodyPoints();
  const PointVector normals =
      matcher.effectiveNormals();
  if (effective.empty()) {
    return;
  }
  const auto& effective_rows =
      fixture.expected(case_name + "_effective");
  const auto& normal_rows =
      fixture.expected(case_name + "_normal");
  requireMappingFixture(
      effective.size() == effective_rows.size() &&
      normals.size() == normal_rows.size(),
      case_name + " effective count differs");
  for (std::size_t index = 0; index < effective.size(); ++index) {
    requireMeasurementPoint(
        effective[index],
        effective_rows[index],
        case_name + " effective point");
    requireMeasurementPoint(
        normals[index],
        normal_rows[index],
        case_name + " effective normal");
  }
}

// Compares every dynamic measurement and Jacobian scalar.
void requireMeasurementMatrices(
    const MappingFixture& fixture,
    const std::string& case_name,
    const esekfom::dyn_share_datastruct<double>& data) {
  if (!data.valid) {
    return;
  }
  const auto& h_rows =
      fixture.expected(case_name + "_h");
  const auto& hx_rows =
      fixture.expected(case_name + "_hx");
  requireMappingFixture(
      h_rows.size() ==
          static_cast<std::size_t>(data.h.size()) &&
      hx_rows.size() ==
          static_cast<std::size_t>(
              data.h_x.rows() * data.h_x.cols()),
      case_name + " matrix scalar count differs");
  for (const auto& row : h_rows) {
    const std::size_t index =
        mappingFixtureSize(row[1], case_name);
    requireMeasurementNear(
        data.h(static_cast<Eigen::Index>(index)),
        mappingFixtureDouble(row[2], case_name),
        case_name + " h");
  }
  for (const auto& row : hx_rows) {
    const std::size_t result_row =
        mappingFixtureSize(row[1], case_name);
    const std::size_t column =
        mappingFixtureSize(row[2], case_name);
    requireMeasurementNear(
        data.h_x(
            static_cast<Eigen::Index>(result_row),
            static_cast<Eigen::Index>(column)),
        mappingFixtureDouble(row[3], case_name),
        case_name + " h_x");
  }
}

// Converts one frozen row-major rotation array into an Eigen matrix.
Eigen::Matrix3d fixtureRotation(
    const std::vector<double>& values,
    const std::string& field_name) {
  requireMappingFixture(
      values.size() == 9,
      field_name + " rotation field count changed");
  Eigen::Matrix3d result;
  result <<
      values[0], values[1], values[2],
      values[3], values[4], values[5],
      values[6], values[7], values[8];
  return result;
}

// Replays all transform and exact pose fields from the frozen output case.
void verifyTransformOutputCase(const MappingFixture& fixture) {
  const std::string case_name = "transform_nonidentity";
  const std::vector<double> position =
      fixture.numbers(case_name, "state.position");
  const std::vector<double> translation =
      fixture.numbers(
          case_name, "state.extrinsic_translation");
  requireMappingFixture(
      position.size() == 3 && translation.size() == 3,
      "transform state vector field count changed");

  state_ikfom state;
  state.pos = Eigen::Vector3d(
      position[0], position[1], position[2]);
  state.rot = fixtureRotation(
      fixture.numbers(
          case_name, "state.rotation_row_major"),
      "transform body");
  state.offset_T_L_I = Eigen::Vector3d(
      translation[0], translation[1], translation[2]);
  state.offset_R_L_I = fixtureRotation(
      fixture.numbers(
          case_name,
          "state.extrinsic_rotation_row_major"),
      "transform extrinsic");
  const Point source = fixture.point(case_name, "point");

  const Point direct =
      fast_lio::core::transformLidarPointToWorld(source, state);
  requireMeasurementPoint(
      direct,
      fixture.expected("transform_direct").front(),
      "transform direct");
  requireMeasurementPoint(
      direct,
      fixture.expected("transform_global").front(),
      "transform global");
  const Point body =
      fast_lio::core::transformLidarPointToImu(source, state);
  requireMeasurementPoint(
      body,
      fixture.expected("transform_body_cloud").front(),
      "transform body");

  LocalMap map(0.5, 1000.0, 100.0);
  ScanToMap matcher(map, true);
  matcher.setDownsampledPointsForTesting({source});
  const auto& world_cloud =
      matcher.transformDownsampledToWorld(state);
  requireMeasurementPoint(
      world_cloud.front(),
      fixture.expected("transform_world_cloud").front(),
      "transform world cloud");

  const auto snapshot =
      MappingEngineTestAccess::snapshotState(state);
  const auto& pose = fixture.expected("transform_pose").front();
  requireMappingFixture(
      pose.size() == 8,
      "transform pose schema changed");
  for (std::size_t index = 0; index < 3; ++index) {
    requireMeasurementNear(
        snapshot.position[index],
        mappingFixtureDouble(
            pose[index + 1], "transform pose position"),
        "transform pose position");
  }
  for (std::size_t index = 0; index < 4; ++index) {
    requireMeasurementNear(
        snapshot.orientation_quaternion[index],
        mappingFixtureDouble(
            pose[index + 4], "transform pose quaternion"),
        "transform pose quaternion");
  }
}

// Compares all PCL metadata fields frozen for one downsample output.
void requireDownsampleMetadata(
    const ImuPointCloud& cloud,
    const MappingFixtureRow& expected,
    const std::string& case_name) {
  requireMappingFixture(
      expected.size() == 15,
      case_name + " metadata schema changed");
  requireMappingFixture(
      cloud.header.seq ==
          mappingFixtureSize(expected[1], case_name) &&
      cloud.header.stamp ==
          mappingFixtureSize(expected[2], case_name) &&
      cloud.header.frame_id == expected[3] &&
      cloud.width ==
          mappingFixtureSize(expected[4], case_name) &&
      cloud.height ==
          mappingFixtureSize(expected[5], case_name) &&
      cloud.is_dense ==
          (mappingFixtureSize(expected[6], case_name) != 0),
      case_name + " discrete metadata changed");
  for (std::size_t index = 0; index < 4; ++index) {
    requireMeasurementNear(
        cloud.sensor_origin_[static_cast<Eigen::Index>(index)],
        mappingFixtureDouble(expected[index + 7], case_name),
        case_name + " sensor origin");
  }
  const std::array<float, 4> orientation{
      cloud.sensor_orientation_.x(),
      cloud.sensor_orientation_.y(),
      cloud.sensor_orientation_.z(),
      cloud.sensor_orientation_.w()};
  for (std::size_t index = 0; index < orientation.size(); ++index) {
    requireMeasurementNear(
        orientation[index],
        mappingFixtureDouble(expected[index + 11], case_name),
        case_name + " sensor orientation");
  }
}

// Replays one PCL voxel case and compares count, points, order, and metadata.
void replayDownsampleCase(
    const MappingFixture& fixture,
    const std::string& case_name,
    const std::string& expected_prefix) {
  const MappingDownsampleInput input =
      fixture.downsampleInput(case_name);
  LocalMap map(0.5, 1000.0, 100.0);
  ScanToMap matcher(map, true);
  matcher.reserve(80000);
  matcher.downsample(input.cloud, input.voxel_leaf_size);
  const ImuPointCloud& actual = matcher.downsampledBody();

  const auto& counts =
      fixture.expected(expected_prefix + "_counts");
  requireMappingFixture(
      counts.size() == 1 &&
          counts[0].size() == 3 &&
          input.cloud.size() ==
              mappingFixtureSize(counts[0][1], case_name) &&
          actual.size() ==
              mappingFixtureSize(counts[0][2], case_name),
      case_name + " downsample counts changed");
  const auto& expected_points =
      fixture.expected(expected_prefix);
  requireMappingFixture(
      actual.size() == expected_points.size(),
      case_name + " downsample point count changed");
  for (std::size_t index = 0; index < actual.size(); ++index) {
    requireMeasurementPoint(
        actual[index],
        expected_points[index],
        case_name + " downsample point");
  }
  requireDownsampleMetadata(
      actual,
      fixture.expected(expected_prefix + "_metadata").front(),
      case_name);
}

// Replays one direct measurement callback through an isolated map/matcher.
void replayMeasurementCase(
    const MappingFixture& fixture,
    const std::string& case_name) {
  LocalMap map(0.5, 1000.0, 100.0);
  LocalMapTestAccess::rebuildUnchecked(
      map,
      fixture.points(case_name, "map_points"));
  const bool estimate_extrinsics =
      fixture.boolean(case_name, "estimate_extrinsic");
  ScanToMap matcher(map, estimate_extrinsics);
  matcher.reserve(80000);
  matcher.setDownsampledPointsForTesting(
      fixture.points(case_name, "scan_points"));

  state_ikfom state;
  esekfom::dyn_share_datastruct<double> data;
  data.valid = true;
  data.converge = true;
  matcher.evaluate(state, data);

  requireMeasurementResult(
      fixture, case_name, matcher, data);
  requirePerPointResults(
      fixture,
      case_name,
      matcher.pointSnapshots());
  requireEffectiveResults(
      fixture, case_name, matcher);
  requireMeasurementMatrices(
      fixture, case_name, data);
}

// Free-function callback used to verify IKFoM source compatibility.
void compatibleFreeMeasurementModel(
    state_ikfom&,
    esekfom::dyn_share_datastruct<double>& data) {
  data.valid = false;
}

// Verifies free-function conversion and independent capturing callables.
void verifyCallableOwnership() {
  double limits[23]{};
  fast_lio::core::ImuFilter compatible;
  compatible.init_dyn_share(
      get_f,
      df_dx,
      df_dw,
      compatibleFreeMeasurementModel,
      1,
      limits);

  int first_calls = 0;
  int second_calls = 0;
  fast_lio::core::ImuFilter first;
  fast_lio::core::ImuFilter second;
  first.init_dyn_share(
      get_f,
      df_dx,
      df_dw,
      [&first_calls](
          state_ikfom&,
          esekfom::dyn_share_datastruct<double>& data) {
        ++first_calls;
        data.valid = false;
      },
      0,
      limits);
  second.init_dyn_share(
      get_f,
      df_dx,
      df_dw,
      [&second_calls](
          state_ikfom&,
          esekfom::dyn_share_datastruct<double>& data) {
        ++second_calls;
        data.valid = false;
      },
      0,
      limits);
  double solve_time = 0.0;
  first.update_iterated_dyn_share_modified(
      fast_lio::core::mapping::kLaserPointCovariance,
      solve_time);
  second.update_iterated_dyn_share_modified(
      fast_lio::core::mapping::kLaserPointCovariance,
      solve_time);
  requireMappingFixture(
      first_calls == 1 && second_calls == 1,
      "IKFoM instance callables crossed owners");
}

// Requires every direct ScanToMap entry to preserve the source-point cap.
void verifySourcePointCapacity() {
  LocalMap map(0.5, 1000.0, 100.0);
  ScanToMap matcher(map, true);
  bool reserve_rejected = false;
  try {
    matcher.reserve(kMaximumMappingSourcePoints + 1U);
  } catch (const std::invalid_argument&) {
    reserve_rejected = true;
  }
  requireMappingFixture(
      reserve_rejected,
      "scan-to-map reserve accepted an oversized source domain");

  ImuPointCloud oversized;
  oversized.resize(kMaximumMappingSourcePoints + 1U);
  bool downsample_rejected = false;
  try {
    matcher.downsample(oversized, 0.5);
  } catch (const std::invalid_argument&) {
    downsample_rejected = true;
  }
  requireMappingFixture(
      downsample_rejected,
      "scan-to-map downsample accepted an oversized source cloud");

  bool fixture_rejected = false;
  try {
    matcher.setDownsampledPointsForTesting(oversized.points);
  } catch (const std::invalid_argument&) {
    fixture_rejected = true;
  }
  requireMappingFixture(
      fixture_rejected,
      "scan-to-map fixture accepted an oversized source cloud");
}

}  // namespace

// Replays every measurement branch and verifies instance-safe IKFoM callables.
void verifyScanToMapContract() {
  const MappingFixture fixture;
  verifyTransformOutputCase(fixture);
  replayDownsampleCase(
      fixture, "scan_below_five", "downsample_below_five");
  replayDownsampleCase(
      fixture, "scan_equal_five", "downsample_equal_five");
  replayDownsampleCase(
      fixture, "scan_ordinary", "downsample_ordinary");
  replayDownsampleCase(
      fixture, "scan_near_capacity", "downsample_near_capacity");
  replayMeasurementCase(
      fixture, "measurement_neighbor_insufficient");
  replayMeasurementCase(
      fixture, "measurement_distance_reject");
  replayMeasurementCase(
      fixture, "measurement_plane_reject");
  replayMeasurementCase(
      fixture, "measurement_weight_reject");
  replayMeasurementCase(
      fixture, "measurement_valid_extrinsic_on");
  replayMeasurementCase(
      fixture, "measurement_valid_extrinsic_off");
  verifyCallableOwnership();
  verifySourcePointCapacity();
}
