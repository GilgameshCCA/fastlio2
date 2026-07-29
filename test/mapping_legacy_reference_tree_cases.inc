/**
 * Transform, downsampling, local-map, ikd-Tree, and insertion reference cases.
 *
 * Cases call the locked legacy functions or the exact PCL filter used by the
 * node.  They serialize values only and must not introduce alternative map
 * or downsampling algorithms.
 */

namespace {

// Writes world/body transform outputs for one nonidentity state.
void writeTransformCases(std::ostream& output) {
  state_ikfom transform_state{};
  Eigen::Matrix3d body_rotation;
  body_rotation <<
      0.0, -1.0, 0.0,
      1.0, 0.0, 0.0,
      0.0, 0.0, 1.0;
  Eigen::Matrix3d extrinsic_rotation;
  extrinsic_rotation <<
      1.0, 0.0, 0.0,
      0.0, 0.0, -1.0,
      0.0, 1.0, 0.0;
  transform_state.rot = body_rotation;
  transform_state.offset_R_L_I = extrinsic_rotation;
  transform_state.offset_T_L_I =
      Eigen::Vector3d(0.2, -0.3, 0.4);
  transform_state.pos = Eigen::Vector3d(1.0, 2.0, 3.0);
  state_point = transform_state;

  const PointType input =
      makePoint(0.4F, -0.2F, 1.1F, 7.0F);
  PointType direct{};
  PointType global{};
  PointType world{};
  PointType body{};
  pointBodyToWorld_ikfom(&input, &direct, transform_state);
  pointBodyToWorld(&input, &global);
  RGBpointBodyToWorld(&input, &world);
  RGBpointBodyLidarToIMU(&input, &body);
  writePoint(output, "transform_direct", 0, direct);
  writePoint(output, "transform_global", 0, global);
  writePoint(output, "transform_world_cloud", 0, world);
  writePoint(output, "transform_body_cloud", 0, body);

  const Eigen::Quaterniond quaternion(body_rotation);
  output << "transform_pose\t"
         << transform_state.pos[0] << '\t'
         << transform_state.pos[1] << '\t'
         << transform_state.pos[2] << '\t'
         << quaternion.x() << '\t'
         << quaternion.y() << '\t'
         << quaternion.z() << '\t'
         << quaternion.w() << '\n';
}

// Runs one exact PCL VoxelGrid case and writes points plus metadata.
void writeDownsamplingCase(
    std::ostream& output,
    const std::string& name,
    const PointCloudXYZI::Ptr& input,
    std::uint32_t sequence) {
  setCloudMetadata(*input, sequence);
  pcl::VoxelGrid<PointType> filter;
  filter.setLeafSize(0.5F, 0.5F, 0.5F);
  filter.setInputCloud(input);
  PointCloudXYZI result;
  filter.filter(result);
  output << name << "_counts\t"
         << input->size() << '\t' << result.size() << '\n';
  writeCloudMetadata(output, name, result);
  for (std::size_t index = 0; index < result.size(); ++index) {
    writePoint(output, name, index, result[index]);
  }
}

// Covers below-five, equal-five, ordinary, and near-capacity scans.
void writeDownsamplingCases(std::ostream& output) {
  PointCloudXYZI::Ptr below(new PointCloudXYZI());
  for (int index = 0; index < 4; ++index) {
    below->push_back(makePoint(
        static_cast<float>(index), 0.1F, 0.2F,
        static_cast<float>(index + 1)));
  }
  writeDownsamplingCase(output, "downsample_below_five", below, 101);

  PointCloudXYZI::Ptr equal(new PointCloudXYZI());
  for (int index = 0; index < 5; ++index) {
    equal->push_back(makePoint(
        static_cast<float>(index), 0.6F, 0.7F,
        static_cast<float>(index + 11)));
  }
  writeDownsamplingCase(output, "downsample_equal_five", equal, 102);

  PointCloudXYZI::Ptr ordinary(new PointCloudXYZI());
  ordinary->push_back(makePoint(0.05F, 0.05F, 0.05F, 1.0F));
  ordinary->push_back(makePoint(0.15F, 0.10F, 0.20F, 3.0F));
  ordinary->push_back(makePoint(0.70F, 0.60F, 0.55F, 5.0F));
  ordinary->push_back(makePoint(0.80F, 0.65F, 0.60F, 7.0F));
  ordinary->push_back(makePoint(-0.70F, -0.60F, 0.10F, 9.0F));
  ordinary->push_back(makePoint(1.30F, -0.20F, 0.40F, 11.0F));
  ordinary->push_back(makePoint(1.35F, -0.10F, 0.45F, 13.0F));
  ordinary->push_back(makePoint(2.10F, 0.20F, -0.30F, 15.0F));
  writeDownsamplingCase(
      output, "downsample_ordinary", ordinary, 103);

  PointCloudXYZI::Ptr near_capacity(new PointCloudXYZI());
  near_capacity->resize(79999, makePoint(1.1F, 2.1F, 3.1F, 4.0F));
  writeDownsamplingCase(
      output, "downsample_near_capacity", near_capacity, 104);
}

// Exercises deterministic ikd-Tree build, query, delete, and insertion.
void writeTreeSequence(std::ostream& output) {
  PointVector points{
      makePoint(-2.0F, 0.0F, 1.0F, 1.0F),
      makePoint(-1.1F, 0.2F, 1.1F, 2.0F),
      makePoint(-0.2F, -0.1F, 1.2F, 3.0F),
      makePoint(0.4F, 0.3F, 1.3F, 4.0F),
      makePoint(1.3F, -0.4F, 1.4F, 5.0F),
      makePoint(2.5F, 0.5F, 1.5F, 6.0F),
      makePoint(3.7F, -0.6F, 1.6F, 7.0F),
  };
  ikdtree.set_downsample_param(0.5F);
  ikdtree.Build(points);
  writeTree(output, "tree_build");

  PointVector nearest;
  std::vector<float> distances;
  ikdtree.Nearest_Search(
      makePoint(0.1F, 0.05F, 1.0F), 5, nearest, distances);
  output << "tree_query_count\t" << nearest.size() << '\n';
  for (std::size_t index = 0; index < nearest.size(); ++index) {
    writePoint(output, "tree_query", index, nearest[index]);
    output << "tree_query_distance\t" << index
           << '\t' << distances[index] << '\n';
  }

  BoxPointType deletion{};
  deletion.vertex_min[0] = -1.5F;
  deletion.vertex_min[1] = -1.0F;
  deletion.vertex_min[2] = 0.0F;
  deletion.vertex_max[0] = 0.0F;
  deletion.vertex_max[1] = 1.0F;
  deletion.vertex_max[2] = 2.0F;
  std::vector<BoxPointType> boxes{deletion};
  const int deleted = ikdtree.Delete_Point_Boxes(boxes);
  output << "tree_deleted\t" << deleted << '\n';
  writeTree(output, "tree_after_delete");

  PointVector additions{
      makePoint(4.8F, 0.7F, 1.7F, 8.0F),
      makePoint(6.2F, -0.8F, 1.8F, 9.0F),
  };
  const int downsample_replacements =
      ikdtree.Add_Points(additions, false);
  output << "tree_add_return\t"
         << downsample_replacements << '\n';
  writeTree(output, "tree_after_add");
}

// Writes one FOV step including ordered deletion boxes and resulting bounds.
void writeLocalMapStep(
    std::ostream& output,
    const std::string& name,
    const Eigen::Vector3d& position) {
  pos_lid = position;
  lasermap_fov_segment();
  output << name << "_summary\t"
         << kdtree_delete_counter << '\t'
         << cub_needrm.size() << '\n';
  writeBox(output, name + "_local_box", 0, LocalMap_Points);
  for (std::size_t index = 0; index < cub_needrm.size(); ++index) {
    writeBox(
        output, name + "_delete_box", index, cub_needrm[index]);
  }
  writeTree(output, name + "_tree");
}

// Covers initialization, no move, single/multi-axis, and round-trip movement.
void writeLocalMapCases(std::ostream& output) {
  setIdentityState();
  PointVector points{
      makePoint(-400.0F, -400.0F, -400.0F),
      makePoint(-250.0F, 250.0F, -250.0F),
      makePoint(0.0F, 0.0F, 0.0F),
      makePoint(250.0F, -250.0F, 250.0F),
      makePoint(400.0F, 400.0F, 400.0F),
      makePoint(-400.0F, 400.0F, 400.0F),
      makePoint(400.0F, -400.0F, -400.0F),
  };
  ikdtree.Build(points);
  Localmap_Initialized = false;
  cube_len = 1000.0;
  DET_RANGE = 100.0F;
  writeLocalMapStep(
      output, "local_initialize", Eigen::Vector3d::Zero());
  writeLocalMapStep(
      output, "local_no_move", Eigen::Vector3d::Zero());
  writeLocalMapStep(
      output, "local_single_axis",
      Eigen::Vector3d(400.0, 0.0, 0.0));
  writeLocalMapStep(
      output, "local_multi_axis",
      Eigen::Vector3d(400.0, 400.0, -400.0));
  writeLocalMapStep(
      output, "local_round_trip_out",
      Eigen::Vector3d(-400.0, -400.0, 400.0));
  writeLocalMapStep(
      output, "local_round_trip_home",
      Eigen::Vector3d::Zero());
}

// Runs one legacy incremental insertion case with supplied neighbor scratch.
void writeIncrementalCase(
    std::ostream& output,
    const std::string& name,
    const PointVector& initial,
    const PointType& scan_point,
    const PointVector& neighbors) {
  setIdentityState();
  PointVector build_points = initial;
  ikdtree.Build(build_points);
  feats_down_body->clear();
  feats_down_body->push_back(scan_point);
  feats_down_size = 1;
  feats_down_world->resize(1);
  Nearest_Points.assign(1, neighbors);
  flg_EKF_inited = true;
  filter_size_map_min = 0.5;
  ikdtree.set_downsample_param(0.5F);
  map_incremental();
  output << name << "_summary\t" << add_point_size << '\n';
  writePoint(output, name + "_world", 0, feats_down_world->front());
  writeTree(output, name + "_tree");
}

// Covers the downsampled and explicit no-downsample insertion paths.
void writeIncrementalCases(std::ostream& output) {
  const PointType downsample_neighbor =
      makePoint(2.05F, 0.05F, 1.05F, 31.0F);
  writeIncrementalCase(
      output,
      "incremental_downsample",
      PointVector{downsample_neighbor},
      makePoint(2.24F, 0.24F, 1.24F, 32.0F),
      PointVector{downsample_neighbor});

  const PointType distant_neighbor =
      makePoint(3.0F, 1.0F, 2.0F, 41.0F);
  writeIncrementalCase(
      output,
      "incremental_no_downsample",
      PointVector{distant_neighbor},
      makePoint(2.2F, 0.1F, 1.1F, 42.0F),
      PointVector{distant_neighbor});
}

}  // namespace
