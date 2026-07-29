#include "local_map.hpp"
#include "local_map_test_access.hpp"
#include "mapping_engine_test_access.hpp"
#include "mapping_fixture_support.hpp"
#include "scan_to_map.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <string>

namespace {

using fast_lio::core::ImuFilter;
using fast_lio::core::LocalMap;
using fast_lio::core::LocalMapTestAccess;
using fast_lio::core::MappingEngineTestAccess;
using fast_lio::core::ScanToMap;
using fast_lio::test_support::MappingFixture;
using fast_lio::test_support::mappingFixtureDouble;
using fast_lio::test_support::mappingFixtureSize;
using fast_lio::test_support::requireMappingFixture;

// Uses the frozen state/covariance tolerance for one scalar.
void requireIekfNear(
    double actual,
    double expected,
    const std::string& field_name) {
  const double difference = std::fabs(actual - expected);
  const double scale =
      std::max(std::fabs(actual), std::fabs(expected));
  requireMappingFixture(
      difference <= 1e-9 + 1e-9 * scale,
      field_name + " differs from the legacy fixture");
}

// Compares one three-component MTK state value.
template <typename Vector>
void requireIekfVector(
    const MappingFixture& fixture,
    const std::string& record_name,
    const Vector& actual) {
  const auto& rows = fixture.expected(record_name);
  requireMappingFixture(
      rows.size() == 3,
      record_name + " vector size changed");
  for (std::size_t index = 0; index < 3; ++index) {
    requireMappingFixture(
        mappingFixtureSize(
            rows[index][1],
            record_name) == index,
        record_name + " vector order changed");
    requireIekfNear(
        actual[static_cast<int>(index)],
        mappingFixtureDouble(
            rows[index][2],
            record_name),
        record_name);
  }
}

// Compares one row-major SO3 state matrix.
template <typename Rotation>
void requireIekfRotation(
    const MappingFixture& fixture,
    const std::string& record_name,
    const Rotation& actual) {
  const auto& rows = fixture.expected(record_name);
  requireMappingFixture(
      rows.size() == 9,
      record_name + " rotation size changed");
  const Eigen::Matrix3d matrix =
      actual.toRotationMatrix();
  for (const auto& row : rows) {
    const std::size_t matrix_row =
        mappingFixtureSize(row[1], record_name);
    const std::size_t column =
        mappingFixtureSize(row[2], record_name);
    requireIekfNear(
        matrix(
            static_cast<Eigen::Index>(matrix_row),
            static_cast<Eigen::Index>(column)),
        mappingFixtureDouble(row[3], record_name),
        record_name);
  }
}

// Compares all state fields frozen by the IEKF fixture.
void requireIekfState(
    const MappingFixture& fixture,
    const std::string& prefix,
    const state_ikfom& state) {
  requireIekfVector(
      fixture, prefix + "_state_pos", state.pos);
  requireIekfVector(
      fixture, prefix + "_state_vel", state.vel);
  requireIekfVector(
      fixture, prefix + "_state_bg", state.bg);
  requireIekfVector(
      fixture, prefix + "_state_ba", state.ba);
  requireIekfVector(
      fixture, prefix + "_state_grav", state.grav);
  requireIekfVector(
      fixture,
      prefix + "_state_extrinsic_pos",
      state.offset_T_L_I);
  requireIekfRotation(
      fixture, prefix + "_state_rot", state.rot);
  requireIekfRotation(
      fixture,
      prefix + "_state_extrinsic_rot",
      state.offset_R_L_I);
}

// Compares every element of the full 23x23 covariance.
void requireIekfCovariance(
    const MappingFixture& fixture,
    const std::string& record_name,
    const ImuFilter::cov& covariance) {
  const auto& rows = fixture.expected(record_name);
  requireMappingFixture(
      rows.size() == 23 * 23,
      record_name + " covariance size changed");
  for (const auto& row : rows) {
    const std::size_t matrix_row =
        mappingFixtureSize(row[1], record_name);
    const std::size_t column =
        mappingFixtureSize(row[2], record_name);
    requireIekfNear(
        covariance(
            static_cast<Eigen::Index>(matrix_row),
            static_cast<Eigen::Index>(column)),
        mappingFixtureDouble(row[3], record_name),
        record_name);
  }
}

// Compares the production ROS covariance projection with the D3 oracle.
void requireCurrentOdometryCovariance(
    const MappingFixture& fixture,
    const std::string& case_name,
    const ImuFilter& filter) {
  const std::string record_name =
      "d3_current_covariance_" + case_name;
  const auto& rows = fixture.expected(record_name);
  const std::array<double, 36> actual =
      MappingEngineTestAccess::snapshotOdometryCovariance(filter);
  requireMappingFixture(
      rows.size() == actual.size(),
      record_name + " covariance size changed");
  for (std::size_t index = 0; index < actual.size(); ++index) {
    requireMappingFixture(
        mappingFixtureSize(rows[index][1], record_name) == index,
        record_name + " covariance order changed");
    requireIekfNear(
        actual[index],
        mappingFixtureDouble(rows[index][2], record_name),
        record_name);
  }
}

// Builds the fixture's diagonal initial covariance.
ImuFilter::cov makeInitialCovariance(
    const MappingFixture& fixture,
    const std::string& case_name) {
  const double start = fixture.number(
      case_name,
      "initial_covariance.diagonal_start");
  const double step = fixture.number(
      case_name,
      "initial_covariance.diagonal_step");
  ImuFilter::cov covariance =
      ImuFilter::cov::Zero();
  for (Eigen::Index index = 0; index < 23; ++index) {
    covariance(index, index) =
        start + step * static_cast<double>(index);
  }
  return covariance;
}

// Recreates the reference harness's explicit identity mapping state.
state_ikfom makeIdentityMappingState() {
  state_ikfom state;
  state.pos = Eigen::Vector3d::Zero();
  state.rot = Eigen::Matrix3d::Identity();
  state.offset_R_L_I = Eigen::Matrix3d::Identity();
  state.offset_T_L_I = Eigen::Vector3d::Zero();
  state.vel = Eigen::Vector3d::Zero();
  state.bg = Eigen::Vector3d::Zero();
  state.ba = Eigen::Vector3d::Zero();
  state.grav = S2(Eigen::Vector3d(0.0, 0.0, -9.81));
  return state;
}

// Replays one complete IKFoM update against frozen x/P and callback counts.
void replayIekfCase(
    const MappingFixture& fixture,
    const std::string& case_name) {
  const std::string measurement_case =
      fixture.text(case_name, "measurement_input_case");
  LocalMap map(0.5, 1000.0, 100.0);
  LocalMapTestAccess::rebuildUnchecked(
      map,
      fixture.points(measurement_case, "map_points"));
  ScanToMap matcher(
      map,
      fixture.boolean(
          measurement_case,
          "estimate_extrinsic"));
  matcher.reserve(80000);
  matcher.setDownsampledPointsForTesting(
      fixture.points(measurement_case, "scan_points"));

  ImuFilter filter;
  double limits[23];
  std::fill(
      std::begin(limits),
      std::end(limits),
      fixture.number(
          case_name,
          "convergence_limit_all_23"));
  filter.init_dyn_share(
      get_f,
      df_dx,
      df_dw,
      [&matcher](
          state_ikfom& state,
          esekfom::dyn_share_datastruct<double>& data) {
        matcher.evaluate(state, data);
      },
      static_cast<int>(
          fixture.number(
              case_name,
              "maximum_iterations")),
      limits);
  state_ikfom initial_state =
      makeIdentityMappingState();
  filter.change_x(initial_state);
  ImuFilter::cov initial =
      makeInitialCovariance(fixture, case_name);
  filter.change_P(initial);
  requireIekfState(
      fixture,
      case_name + "_before",
      filter.get_x());
  requireIekfCovariance(
      fixture,
      case_name + "_before_covariance",
      filter.get_P());

  double solve_time = 0.0;
  filter.update_iterated_dyn_share_modified(
      fixture.number(
          case_name,
          "measurement_covariance"),
      solve_time);
  requireIekfState(
      fixture,
      case_name + "_after",
      filter.get_x());
  requireIekfCovariance(
      fixture,
      case_name + "_after_covariance",
      filter.get_P());
  if (case_name != "iekf_no_effective") {
    requireCurrentOdometryCovariance(
        fixture, case_name, filter);
  }

  const auto& summary =
      fixture.expected(case_name + "_summary");
  const auto statistics = matcher.statistics();
  requireMappingFixture(
      summary.size() == 1 &&
      statistics.callback_count ==
          mappingFixtureSize(
              summary[0][1], case_name) &&
      statistics.effective_point_count ==
          mappingFixtureSize(
              summary[0][2], case_name) &&
      statistics.no_effective_point_diagnostic_count ==
          mappingFixtureSize(
              summary[0][3], case_name),
      case_name + " callback summary differs");
}

}  // namespace

// Replays all frozen IEKF iteration/invalid-measurement paths.
void verifyMappingIekfContract() {
  const MappingFixture fixture;
  replayIekfCase(fixture, "iekf_single_call");
  replayIekfCase(fixture, "iekf_converged");
  replayIekfCase(fixture, "iekf_max_iterations");
  replayIekfCase(fixture, "iekf_no_effective");
}
