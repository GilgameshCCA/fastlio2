/**
 * Point-to-plane and IEKF reference cases for the temporary harness.
 *
 * The direct cases expose every rejection stage and the extrinsic switch.
 * Update cases serialize complete state/covariance for convergence and maximum
 * iteration paths.  No alternate measurement formula is implemented.
 */

namespace {

int measurement_callback_count = 0;

// Builds an asymmetric z=1 plane with unambiguous nearest-neighbor order.
PointVector makeMeasurementMap() {
  PointVector points;
  const std::array<float, 5> x_values{
      -0.82F, -0.31F, 0.07F, 0.56F, 1.18F};
  const std::array<float, 4> y_values{
      -0.73F, -0.16F, 0.28F, 0.91F};
  for (float x : x_values) {
    for (float y : y_values) {
      points.push_back(makePoint(x, y, 1.0F, x + 2.0F * y));
    }
  }
  return points;
}

// Initializes global point scratch for one direct measurement call.
void prepareMeasurement(
    const PointVector& map_points,
    const PointVector& scan_points,
    bool estimate_extrinsic) {
  setIdentityState();
  PointVector build_points = map_points;
  ikdtree.Build(build_points);
  feats_down_body->points = scan_points;
  feats_down_body->width =
      static_cast<std::uint32_t>(scan_points.size());
  feats_down_body->height = 1;
  feats_down_size = static_cast<int>(scan_points.size());
  feats_down_world->resize(scan_points.size());
  normvec->resize(scan_points.size());
  Nearest_Points.assign(scan_points.size(), PointVector{});
  std::fill(
      std::begin(point_selected_surf),
      std::end(point_selected_surf),
      false);
  extrinsic_est_en = estimate_extrinsic;
  legacy_warning_count = 0;
}

// Writes the query and plane/weight precursor for one scan point.
void writeMeasurementPrecursor(
    std::ostream& output,
    const std::string& name,
    std::size_t point_index,
    const PointType& body_point) {
  PointVector nearest;
  std::vector<float> distances;
  ikdtree.Nearest_Search(body_point, 5, nearest, distances);
  output << name << "_query_summary\t"
         << point_index << '\t' << nearest.size() << '\n';
  for (std::size_t index = 0; index < nearest.size(); ++index) {
    writePoint(
        output,
        name + "_query_point_" + std::to_string(point_index),
        index,
        nearest[index]);
    output << name << "_query_distance\t"
           << point_index << '\t' << index
           << '\t' << distances[index] << '\n';
  }
  if (nearest.size() < 5) {
    output << name << "_plane\t"
           << point_index << "\tnot_attempted\n";
    return;
  }

  VF(4) plane;
  const bool plane_valid = esti_plane(plane, nearest, 0.1F);
  output << name << "_plane\t" << point_index
         << '\t' << plane_valid;
  for (int index = 0; index < 4; ++index) {
    output << '\t' << plane[index];
  }
  const float residual =
      plane[0] * body_point.x +
      plane[1] * body_point.y +
      plane[2] * body_point.z +
      plane[3];
  const float weight =
      1.0F -
      0.9F * std::fabs(residual) /
          std::sqrt(
              Eigen::Vector3d(
                  body_point.x, body_point.y, body_point.z)
                  .norm());
  output << '\t' << residual << '\t' << weight << '\n';
}

// Writes one direct h_share_model result including h/h_x and scratch state.
void writeMeasurementProbe(
    std::ostream& output,
    const std::string& name,
    const PointVector& map_points,
    const PointVector& scan_points,
    bool estimate_extrinsic) {
  prepareMeasurement(map_points, scan_points, estimate_extrinsic);
  for (std::size_t index = 0; index < scan_points.size(); ++index) {
    writeMeasurementPrecursor(
        output, name, index, scan_points[index]);
  }

  esekfom::dyn_share_datastruct<double> data{};
  data.valid = true;
  data.converge = true;
  h_share_model(state_point, data);
  output << name << "_result\t"
         << data.valid << '\t'
         << effct_feat_num << '\t'
         << legacy_warning_count << '\t'
         << data.h.rows() << '\t'
         << data.h_x.rows() << '\t'
         << data.h_x.cols() << '\n';
  for (int index = 0; index < feats_down_size; ++index) {
    writePoint(
        output,
        name + "_world",
        static_cast<std::size_t>(index),
        feats_down_world->points[static_cast<std::size_t>(index)]);
    output << name << "_selected\t" << index
           << '\t' << point_selected_surf[index] << '\n';
    const PointVector& nearest =
        Nearest_Points[static_cast<std::size_t>(index)];
    for (std::size_t neighbor = 0;
         neighbor < nearest.size();
         ++neighbor) {
      writePoint(
          output,
          name + "_nearest_" + std::to_string(index),
          neighbor,
          nearest[neighbor]);
    }
  }
  for (int row = 0; row < data.h.rows(); ++row) {
    output << name << "_h\t" << row
           << '\t' << data.h[row] << '\n';
    for (int column = 0; column < data.h_x.cols(); ++column) {
      output << name << "_hx\t"
             << row << '\t' << column
             << '\t' << data.h_x(row, column) << '\n';
    }
  }
  for (int index = 0; index < effct_feat_num; ++index) {
    writePoint(
        output,
        name + "_effective",
        static_cast<std::size_t>(index),
        laserCloudOri->points[static_cast<std::size_t>(index)]);
    writePoint(
        output,
        name + "_normal",
        static_cast<std::size_t>(index),
        corr_normvect->points[static_cast<std::size_t>(index)]);
  }
}

// Covers all nearest, plane, weight, valid, and extrinsic branches.
void writeMeasurementModelCases(std::ostream& output) {
  const PointVector plane = makeMeasurementMap();
  writeMeasurementProbe(
      output,
      "measurement_neighbor_insufficient",
      PointVector{
          makePoint(-0.2F, -0.2F, 1.0F),
          makePoint(0.2F, -0.2F, 1.0F),
          makePoint(-0.2F, 0.2F, 1.0F),
          makePoint(0.2F, 0.2F, 1.0F)},
      PointVector{makePoint(0.1F, 0.1F, 0.98F, 1.0F)},
      true);
  writeMeasurementProbe(
      output,
      "measurement_distance_reject",
      plane,
      PointVector{makePoint(10.0F, 10.0F, 10.0F, 2.0F)},
      true);
  writeMeasurementProbe(
      output,
      "measurement_plane_reject",
      PointVector{
          makePoint(-0.6F, -0.5F, 0.6F),
          makePoint(0.6F, -0.4F, 1.5F),
          makePoint(-0.5F, 0.6F, 1.7F),
          makePoint(0.5F, 0.5F, 0.5F),
          makePoint(0.0F, 0.0F, 1.9F)},
      PointVector{makePoint(0.1F, 0.1F, 1.0F, 3.0F)},
      true);
  writeMeasurementProbe(
      output,
      "measurement_weight_reject",
      plane,
      PointVector{makePoint(0.1F, 0.1F, 1.5F, 4.0F)},
      true);
  const PointVector valid_scan{
      makePoint(0.11F, 0.08F, 0.98F, 10.0F),
      makePoint(-0.27F, 0.19F, 1.03F, 11.0F),
      makePoint(0.49F, -0.12F, 0.96F, 12.0F),
  };
  writeMeasurementProbe(
      output,
      "measurement_valid_extrinsic_on",
      plane,
      valid_scan,
      true);
  writeMeasurementProbe(
      output,
      "measurement_valid_extrinsic_off",
      plane,
      valid_scan,
      false);
}

// Counts an otherwise unchanged legacy callback invocation.
void countedMeasurementModel(
    state_ikfom& state,
    esekfom::dyn_share_datastruct<double>& data) {
  ++measurement_callback_count;
  h_share_model(state, data);
}

// Initializes IKFoM callbacks, limits, state, and a recognizable full P.
void initializeFilter(int maximum_iterations, double limit) {
  double limits[23];
  std::fill(std::begin(limits), std::end(limits), limit);
  kf.init_dyn_share(
      get_f,
      df_dx,
      df_dw,
      countedMeasurementModel,
      maximum_iterations,
      limits);
  kf.change_x(state_point);
  auto covariance = kf.get_P();
  covariance.setZero();
  for (int index = 0; index < covariance.rows(); ++index) {
    covariance(index, index) =
        0.01 + static_cast<double>(index) * 0.0001;
  }
  kf.change_P(covariance);
}

// Runs and writes one complete IEKF update result.
void writeMeasurementUpdateCase(
    std::ostream& output,
    const std::string& name,
    int maximum_iterations,
    double limit) {
  const PointVector scan{
      makePoint(0.11F, 0.08F, 0.98F, 10.0F),
      makePoint(-0.27F, 0.19F, 1.03F, 11.0F),
      makePoint(0.49F, -0.12F, 0.96F, 12.0F),
  };
  prepareMeasurement(makeMeasurementMap(), scan, true);
  measurement_callback_count = 0;
  initializeFilter(maximum_iterations, limit);
  writeState(output, name + "_before_state", kf.get_x());
  writeCovariance(
      output, name + "_before_covariance", kf.get_P());
  double solve_h_time = 0.0;
  kf.update_iterated_dyn_share_modified(0.001, solve_h_time);
  state_point = kf.get_x();
  output << name << "_summary\t"
         << measurement_callback_count << '\t'
         << effct_feat_num << '\t'
         << legacy_warning_count << '\n';
  writeState(output, name + "_after_state", kf.get_x());
  writeCovariance(
      output, name + "_after_covariance", kf.get_P());

  const std::array<double, 36> odometry_covariance =
      currentOdometryCovariance();
  for (std::size_t index = 0;
       index < odometry_covariance.size();
       ++index) {
    output << "d3_current_covariance_" << name << '\t'
           << index << '\t'
           << odometry_covariance[index] << '\n';
  }
}

// Runs one invalid IEKF callback and records the unchanged complete x/P.
void writeNoEffectiveMeasurementUpdateCase(std::ostream& output) {
  prepareMeasurement(
      PointVector{
          makePoint(-0.2F, -0.2F, 1.0F),
          makePoint(0.2F, -0.2F, 1.0F),
          makePoint(-0.2F, 0.2F, 1.0F),
          makePoint(0.2F, 0.2F, 1.0F)},
      PointVector{makePoint(0.1F, 0.1F, 0.98F, 1.0F)},
      true);
  measurement_callback_count = 0;
  initializeFilter(0, 1.0);
  writeState(output, "iekf_no_effective_before_state", kf.get_x());
  writeCovariance(
      output, "iekf_no_effective_before_covariance", kf.get_P());
  double solve_h_time = 0.0;
  kf.update_iterated_dyn_share_modified(0.001, solve_h_time);
  output << "iekf_no_effective_summary\t"
         << measurement_callback_count << '\t'
         << effct_feat_num << '\t'
         << legacy_warning_count << '\n';
  writeState(output, "iekf_no_effective_after_state", kf.get_x());
  writeCovariance(
      output, "iekf_no_effective_after_covariance", kf.get_P());
}

// Covers one/multiple calls, invalid diagnostics, and both stop conditions.
void writeMeasurementUpdateCases(std::ostream& output) {
  writeMeasurementUpdateCase(
      output, "iekf_single_call", 0, 0.0);
  writeMeasurementUpdateCase(
      output, "iekf_converged", 4, 1.0);
  writeMeasurementUpdateCase(
      output, "iekf_max_iterations", 2, 0.0);
  writeNoEffectiveMeasurementUpdateCase(output);
}

}  // namespace
