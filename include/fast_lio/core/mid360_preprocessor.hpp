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

/**
 * Configuration for Mid360Preprocessor.
 *
 * scan_lines must be in [1, 128], blind is a finite non-negative distance in
 * metres, and point_filter_num must be at least one.
 */
struct Mid360PreprocessorConfig {
  // Enables the feature-extraction path; false selects uniform filtering.
  bool feature_enabled = false;
  // Number of zero-based scan lines accepted from each frame.
  int scan_lines = 4;
  // Points closer than this distance in metres are ignored.
  double blind = 0.01;
  // Sampling interval for default points and feature-path surface points.
  int point_filter_num = 1;
};

/**
 * Stateful ROS-independent Mid-360 point-cloud preprocessor.
 *
 * Contract:
 * - Construction validates Mid360PreprocessorConfig and throws
 *   std::invalid_argument for an invalid scan-line count, blind distance, or
 *   filter interval.
 * - process() replaces the supplied output with one unorganized cloud. Point
 *   coordinates remain metres in the LiDAR frame and curvature stores each
 *   point's offset time in milliseconds.
 * - Input order, Livox tag filtering, feature thresholds, and classification
 *   order are algorithm behavior and must remain baseline-equivalent during
 *   refactoring.
 *
 * Example:
 *   Mid360Preprocessor preprocessor({false, 4, 0.01, 3});
 *   preprocessor.process(frame, cloud);
 *
 * An instance reuses internal scratch storage and is not thread-safe. ROS
 * conversion, queue synchronization, and timestamp policy belong outside this
 * module; callers must not share one instance across concurrent callbacks.
 */
class Mid360Preprocessor {
 public:
  // Validates config and prepares per-scan scratch storage.
  explicit Mid360Preprocessor(Mid360PreprocessorConfig config);

  // Replaces output with the filtered or feature-selected points from frame.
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
    double distance = 0;
    double angle[2] = {0, 0};
    double intersect = 2;
    EdgeJumpType edge_jump[2] = {kNeighborNormal, kNeighborNormal};
    FeatureType feature = kNormal;
  };

  // Returns whether the Livox return tag is accepted by the baseline filter.
  static bool hasValidTag(std::uint8_t tag);

  // Returns whether two points differ by more than the duplicate tolerance.
  static bool differs(const PointType& lhs, const PointType& rhs);

  // Converts one core point and changes offset time from nanoseconds to ms.
  static PointType convertPoint(const Mid360Point& input);

  // Runs baseline uniform filtering without feature classification.
  void processDefault(const Mid360Frame& frame, PointCloud& output);

  // Groups valid points by scan line and runs feature classification.
  void processFeatures(const Mid360Frame& frame, PointCloud& output);

  // Classifies one scan line and appends its sampled surface points.
  void giveFeatures(
      const PointCloud& points,
      std::vector<PointInfo>& types,
      PointCloud& output);

  // Classifies a candidate plane group; sets next/direction on success.
  // Returns 1 for a plane, 2 when interrupted by a blind point, or 0 otherwise.
  int planeJudge(
      const PointCloud& points,
      std::vector<PointInfo>& types,
      std::size_t current,
      std::size_t& next,
      Eigen::Vector3d& direction);

  // Tests whether the requested neighbor geometry supports an edge jump.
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
