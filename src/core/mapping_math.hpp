#ifndef FAST_LIO_CORE_MAPPING_MATH_HPP
#define FAST_LIO_CORE_MAPPING_MATH_HPP

#include <Eigen/Core>
#include <Eigen/QR>
#include <pcl/point_types.h>

#include <cstddef>
#include <cmath>
#include <vector>

namespace fast_lio {
namespace core {
namespace mapping {

/**
 * ROS-free point and formula boundary shared by the mapping implementation.
 *
 * Point preserves the existing PCL PointXYZINormal layout and float precision;
 * PointVector preserves Eigen alignment. Constants and formulas below are the
 * mechanically separated values from common_lib.h. This internal header owns
 * no state, performs no map/filter mutation, and must not include ROS, Livox,
 * TF, runtime paths, IKFoM, or ikd-Tree.
 *
 * Example:
 *   Plane plane;
 *   if (estimatePlane(plane, five_neighbors, kPlaneThreshold)) {
 *     const float distance = squaredDistance(a, b);
 *   }
 *
 * Callers must provide at least kNearestNeighborCount points to
 * estimatePlane(); enforcing nearest-neighbor eligibility remains the
 * measurement model's responsibility.
 */

// Existing mapping point type and aligned neighbor container.
using Point = pcl::PointXYZINormal;
using PointVector =
    std::vector<Point, Eigen::aligned_allocator<Point>>;

// Existing fixed numeric constants used by downstream mapping formulas.
inline constexpr double kPi = 3.14159265358;
inline constexpr double kGravityMetresPerSecondSquared = 9.81;
inline constexpr int kNearestNeighborCount = 5;
inline constexpr float kMaximumNeighborSquaredDistance = 5.0F;
inline constexpr float kPlaneThreshold = 0.1F;
inline constexpr float kResidualWeightThreshold = 0.9F;
inline constexpr double kLaserPointCovariance = 0.001;
inline constexpr double kInitializationDurationSeconds = 0.1;
inline constexpr float kLocalMapMoveThreshold = 1.5F;
inline constexpr float kLidarAxisDisplayLength = 2.0F;

// Existing four-coefficient normalized plane representation.
template <typename Scalar>
using Plane = Eigen::Matrix<Scalar, 4, 1>;

// Converts radians to degrees using the existing PI_M precision.
template <typename Scalar>
inline Scalar radiansToDegrees(Scalar radians) {
  return radians * static_cast<Scalar>(180.0 / kPi);
}

// Converts degrees to radians using the existing PI_M precision.
template <typename Scalar>
inline Scalar degreesToRadians(Scalar degrees) {
  return degrees * static_cast<Scalar>(kPi / 180.0);
}

// Returns the existing float squared Euclidean point distance.
inline float squaredDistance(const Point& left, const Point& right) {
  return
      (left.x - right.x) * (left.x - right.x) +
      (left.y - right.y) * (left.y - right.y) +
      (left.z - right.z) * (left.z - right.z);
}

/**
 * Fits the existing five-point plane and applies its per-neighbor threshold.
 *
 * The solve, normalization, threshold comparison, point order, float/double
 * template precision, and strict greater-than rejection are unchanged.
 * points.size() >= kNearestNeighborCount is a caller precondition.
 */
template <typename Scalar, typename PointContainer>
inline bool estimatePlane(
    Plane<Scalar>& result,
    const PointContainer& points,
    const Scalar& threshold) {
  Eigen::Matrix<Scalar, kNearestNeighborCount, 3> coefficients;
  Eigen::Matrix<Scalar, kNearestNeighborCount, 1> right_hand_side;
  coefficients.setZero();
  right_hand_side.setOnes();
  right_hand_side *= static_cast<Scalar>(-1.0F);

  for (int row = 0; row < kNearestNeighborCount; ++row) {
    coefficients(row, 0) = points[static_cast<std::size_t>(row)].x;
    coefficients(row, 1) = points[static_cast<std::size_t>(row)].y;
    coefficients(row, 2) = points[static_cast<std::size_t>(row)].z;
  }

  const Eigen::Matrix<Scalar, 3, 1> normal =
      coefficients.colPivHouseholderQr().solve(right_hand_side);
  const Scalar norm = normal.norm();
  result(0) = normal(0) / norm;
  result(1) = normal(1) / norm;
  result(2) = normal(2) / norm;
  result(3) = static_cast<Scalar>(1.0) / norm;

  for (int row = 0; row < kNearestNeighborCount; ++row) {
    const Point& point = points[static_cast<std::size_t>(row)];
    const Scalar residual =
        result(0) * point.x +
        result(1) * point.y +
        result(2) * point.z +
        result(3);
    if (std::fabs(residual) > threshold) {
      return false;
    }
  }
  return true;
}

}  // namespace mapping
}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_CORE_MAPPING_MATH_HPP
