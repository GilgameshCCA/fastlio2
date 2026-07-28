#ifndef FAST_LIO_CORE_MID360_PREPROCESSOR_HPP
#define FAST_LIO_CORE_MID360_PREPROCESSOR_HPP

#include <Eigen/Core>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <cstddef>
#include <vector>

#include "fast_lio/core/sensor_data.hpp"

namespace fast_lio {
namespace core {

class Mid360PreprocessorTestAccess;

struct Mid360PreprocessorConfig {
  bool feature_enabled;
  int scan_lines;
  double blind;
  int point_filter_num;
};

class Mid360Preprocessor {
 public:
  explicit Mid360Preprocessor(Mid360PreprocessorConfig config);

  void process(
      const Mid360Frame& frame,
      pcl::PointCloud<pcl::PointXYZINormal>& output);

 private:
  friend class Mid360PreprocessorTestAccess;

  using PointType = pcl::PointXYZINormal;
  using PointCloud = pcl::PointCloud<PointType>;

  enum FeatureType {
    kNormal,
    kPossiblePlane,
    kRealPlane,
    kEdgeJump,
    kEdgePlane,
    kWire
  };

  enum Surround {
    kPrevious,
    kNext
  };

  enum EdgeJumpType {
    kNeighborNormal,
    kNeighborZero,
    kNeighbor180,
    kNeighborInfinite,
    kNeighborBlind
  };

  struct PointInfo {
    double range = 0;
    double squared_distance = 0;
    double angle[2] = {0, 0};
    double intersect = 2;
    EdgeJumpType edge_jump[2] = {kNeighborNormal, kNeighborNormal};
    FeatureType feature = kNormal;
  };

  static bool hasValidTag(std::uint8_t tag);
  static bool differs(const PointType& lhs, const PointType& rhs);
  static PointType convertPoint(const Mid360Point& input);

  void processDefault(const Mid360Frame& frame, PointCloud& output);
  void processFeatures(const Mid360Frame& frame, PointCloud& output);
  void giveFeatures(
      const PointCloud& points,
      std::vector<PointInfo>& types,
      PointCloud& output);
  int planeJudge(
      const PointCloud& points,
      std::vector<PointInfo>& types,
      std::size_t current,
      std::size_t& next,
      Eigen::Vector3d& direction);
  bool edgeJumpJudge(
      const PointCloud& points,
      const std::vector<PointInfo>& types,
      std::size_t index,
      Surround direction) const;

  Mid360PreprocessorConfig config_;
  PointCloud full_points_;
  std::vector<PointCloud> scan_points_;
  std::vector<std::vector<PointInfo>> point_types_;
  std::size_t plane_judge_calls_ = 0;
  std::size_t end_extension_calls_ = 0;
  std::size_t blind_neighbor_skips_ = 0;
  std::size_t all_blind_returns_ = 0;
};

}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_CORE_MID360_PREPROCESSOR_HPP
