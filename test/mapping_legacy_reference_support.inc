/**
 * Shared state and serialization support for the temporary reference harness.
 *
 * This file deliberately mirrors only globals required by extracted legacy
 * functions.  It must be included once, before case modules, and must not
 * become a production state container or public test API.
 */

double kdtree_incremental_time = 0.0;
double kdtree_search_time = 0.0;
double kdtree_delete_time = 0.0;
double match_time = 0.0;
double solve_time = 0.0;
int add_point_size = 0;
int kdtree_delete_counter = 0;
float res_last[100000] = {0.0F};
float DET_RANGE = 300.0F;
const float MOV_THRESHOLD = 1.5F;
double res_mean_last = 0.05;
double total_residual = 0.0;
double filter_size_map_min = 0.5;
double cube_len = 1000.0;
int effct_feat_num = 0;
int feats_down_size = 0;
int NUM_MAX_ITERATIONS = 2;
bool point_selected_surf[100000] = {false};
bool flg_EKF_inited = true;
bool extrinsic_est_en = true;
std::vector<BoxPointType> cub_needrm;
std::vector<PointVector> Nearest_Points;
PointCloudXYZI::Ptr feats_down_body(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_down_world(new PointCloudXYZI());
PointCloudXYZI::Ptr normvec(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr laserCloudOri(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr corr_normvect(new PointCloudXYZI(100000, 1));
KD_TREE<PointType> ikdtree;
V3F XAxisPoint_body(LIDAR_SP_LEN, 0.0F, 0.0F);
V3F XAxisPoint_world(LIDAR_SP_LEN, 0.0F, 0.0F);
state_ikfom state_point;
vect3 pos_lid;
esekfom::esekf<state_ikfom, 12, input_ikfom> kf;
BoxPointType LocalMap_Points;
bool Localmap_Initialized = false;
int legacy_warning_count = 0;

#ifdef ROS_WARN
#undef ROS_WARN
#endif
#define ROS_WARN(...) (++legacy_warning_count)
#include "mapping_legacy_functions.inc"
#undef ROS_WARN

namespace {

constexpr char kPlanningBaseline[] =
    "e780358802570641fdc8cfe1e3c03ad7e95429fe";

// Constructs one fully initialized PCL point for deterministic serialization.
PointType makePoint(
    float x,
    float y,
    float z,
    float intensity = 0.0F) {
  PointType point{};
  point.x = x;
  point.y = y;
  point.z = z;
  point.intensity = intensity;
  return point;
}

// Writes every algorithm-relevant point field in a fixed textual format.
void writePoint(
    std::ostream& output,
    const std::string& section,
    std::size_t index,
    const PointType& point) {
  output << section << '\t' << index
         << '\t' << point.x
         << '\t' << point.y
         << '\t' << point.z
         << '\t' << point.intensity
         << '\t' << point.normal_x
         << '\t' << point.normal_y
         << '\t' << point.normal_z
         << '\t' << point.curvature << '\n';
}

// Writes PCL metadata that is part of the normal-equivalence comparison.
void writeCloudMetadata(
    std::ostream& output,
    const std::string& section,
    const PointCloudXYZI& cloud) {
  output << section << "_metadata"
         << '\t' << cloud.header.seq
         << '\t' << cloud.header.stamp
         << '\t' << cloud.header.frame_id
         << '\t' << cloud.width
         << '\t' << cloud.height
         << '\t' << cloud.is_dense;
  for (int index = 0; index < 4; ++index) {
    output << '\t' << cloud.sensor_origin_[index];
  }
  output << '\t' << cloud.sensor_orientation_.x()
         << '\t' << cloud.sensor_orientation_.y()
         << '\t' << cloud.sensor_orientation_.z()
         << '\t' << cloud.sensor_orientation_.w() << '\n';
}

// Assigns recognizable metadata before one downsampling reference case.
void setCloudMetadata(PointCloudXYZI& cloud, std::uint32_t sequence) {
  cloud.header.seq = sequence;
  cloud.header.stamp = 1000000ULL + sequence;
  cloud.header.frame_id = "mapping_reference";
  cloud.width = static_cast<std::uint32_t>(cloud.size());
  cloud.height = 1;
  cloud.is_dense = true;
  cloud.sensor_origin_ =
      Eigen::Vector4f(0.25F, -0.5F, 0.75F, 1.0F);
  cloud.sensor_orientation_ =
      Eigen::Quaternionf(0.9F, 0.1F, -0.2F, 0.3F).normalized();
}

// Returns points sorted only for stable whole-tree state serialization.
PointVector sortedPoints(PointVector points) {
  std::sort(
      points.begin(),
      points.end(),
      [](const PointType& left, const PointType& right) {
        return std::tie(left.x, left.y, left.z, left.intensity) <
               std::tie(right.x, right.y, right.z, right.intensity);
      });
  return points;
}

// Writes valid tree points in canonical order without changing query order.
void writeTree(std::ostream& output, const std::string& section) {
  PointVector points;
  ikdtree.flatten(ikdtree.Root_Node, points, NOT_RECORD);
  points = sortedPoints(std::move(points));
  output << section << "_counts\t" << ikdtree.size()
         << '\t' << ikdtree.validnum()
         << '\t' << points.size() << '\n';
  for (std::size_t index = 0; index < points.size(); ++index) {
    writePoint(output, section, index, points[index]);
  }
}

// Writes one local-map or deletion box in axis order.
void writeBox(
    std::ostream& output,
    const std::string& section,
    std::size_t index,
    const BoxPointType& box) {
  output << section << '\t' << index;
  for (int axis = 0; axis < 3; ++axis) {
    output << '\t' << box.vertex_min[axis]
           << '\t' << box.vertex_max[axis];
  }
  output << '\n';
}

// Sets one explicit identity state before map and measurement probes.
void setIdentityState() {
  state_point = state_ikfom{};
  state_point.pos = Eigen::Vector3d::Zero();
  state_point.rot = Eigen::Matrix3d::Identity();
  state_point.offset_R_L_I = Eigen::Matrix3d::Identity();
  state_point.offset_T_L_I = Eigen::Vector3d::Zero();
  state_point.vel = Eigen::Vector3d::Zero();
  state_point.bg = Eigen::Vector3d::Zero();
  state_point.ba = Eigen::Vector3d::Zero();
  state_point.grav = S2(Eigen::Vector3d(0.0, 0.0, -9.81));
  pos_lid = Eigen::Vector3d::Zero();
}

// Writes one MTK vector field as three stable scalar rows.
template <typename Vector>
void writeVector3(
    std::ostream& output,
    const std::string& section,
    const Vector& vector) {
  for (int index = 0; index < 3; ++index) {
    output << section << '\t' << index
           << '\t' << vector[index] << '\n';
  }
}

// Writes the complete state fields required by the fixture contract.
void writeState(
    std::ostream& output,
    const std::string& section,
    const state_ikfom& state) {
  writeVector3(output, section + "_pos", state.pos);
  writeVector3(output, section + "_vel", state.vel);
  writeVector3(output, section + "_bg", state.bg);
  writeVector3(output, section + "_ba", state.ba);
  writeVector3(output, section + "_grav", state.grav);
  writeVector3(
      output, section + "_extrinsic_pos", state.offset_T_L_I);
  const Eigen::Matrix3d rotation = state.rot.toRotationMatrix();
  const Eigen::Matrix3d extrinsic =
      state.offset_R_L_I.toRotationMatrix();
  for (int row = 0; row < 3; ++row) {
    for (int column = 0; column < 3; ++column) {
      output << section << "_rot\t" << row << '\t' << column
             << '\t' << rotation(row, column) << '\n';
      output << section << "_extrinsic_rot\t"
             << row << '\t' << column
             << '\t' << extrinsic(row, column) << '\n';
    }
  }
}

// Writes the full 23x23 covariance in fixed row-major record order.
void writeCovariance(
    std::ostream& output,
    const std::string& section,
    const decltype(kf.get_P())& covariance) {
  for (int row = 0; row < covariance.rows(); ++row) {
    for (int column = 0; column < covariance.cols(); ++column) {
      output << section << '\t' << row << '\t' << column
             << '\t' << covariance(row, column) << '\n';
    }
  }
}

// Maps the current P to ROS 6x6 order using the guarded legacy formula.
std::array<double, 36> currentOdometryCovariance() {
  std::array<double, 36> covariance{};
  const auto& filter_covariance = kf.get_P();
  for (int row = 0; row < 6; ++row) {
    const int source_row = row < 3 ? row + 3 : row - 3;
    covariance[static_cast<std::size_t>(row * 6 + 0)] =
        filter_covariance(source_row, 3);
    covariance[static_cast<std::size_t>(row * 6 + 1)] =
        filter_covariance(source_row, 4);
    covariance[static_cast<std::size_t>(row * 6 + 2)] =
        filter_covariance(source_row, 5);
    covariance[static_cast<std::size_t>(row * 6 + 3)] =
        filter_covariance(source_row, 0);
    covariance[static_cast<std::size_t>(row * 6 + 4)] =
        filter_covariance(source_row, 1);
    covariance[static_cast<std::size_t>(row * 6 + 5)] =
        filter_covariance(source_row, 2);
  }
  return covariance;
}

}  // namespace
