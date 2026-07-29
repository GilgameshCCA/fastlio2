#include "mapping_math.hpp"

#include <cmath>
#include <stdexcept>
#include <string>
#include <type_traits>

// Calls the same inline formula from the ODR probe translation unit.
float mappingMathOdrProbe(
    const fast_lio::core::mapping::Point& left,
    const fast_lio::core::mapping::Point& right);

namespace {

namespace mapping = fast_lio::core::mapping;

// Stops the math contract test with one precise diagnostic.
void require(bool condition, const std::string& message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

// Constructs one fully initialized mapping point.
mapping::Point makePoint(float x, float y, float z) {
  mapping::Point point{};
  point.x = x;
  point.y = y;
  point.z = z;
  return point;
}

// Compares one float/double formula result at fixture precision.
void requireNear(
    double actual,
    double expected,
    double tolerance,
    const std::string& message) {
  require(
      std::fabs(actual - expected) <= tolerance,
      message);
}

}  // namespace

// Verifies separated aliases, constants, distance, plane, and ODR behavior.
void verifyMappingMathContract() {
  static_assert(std::is_same_v<mapping::Point, pcl::PointXYZINormal>);
  static_assert(mapping::kNearestNeighborCount == 5);

  const mapping::Point left = makePoint(1.0F, -2.0F, 3.0F);
  const mapping::Point right = makePoint(-1.0F, 1.0F, 5.0F);
  const float expected_distance = 17.0F;
  require(
      mapping::squaredDistance(left, right) == expected_distance,
      "mapping squared-distance formula changed");
  require(
      mappingMathOdrProbe(left, right) == expected_distance,
      "mapping formula differs between translation units");

  mapping::PointVector plane_points{
      makePoint(-0.82F, -0.73F, 1.0F),
      makePoint(-0.31F, -0.16F, 1.0F),
      makePoint(0.07F, 0.28F, 1.0F),
      makePoint(0.56F, 0.91F, 1.0F),
      makePoint(1.18F, -0.16F, 1.0F),
  };
  mapping::Plane<float> plane;
  require(
      mapping::estimatePlane(
          plane, plane_points, mapping::kPlaneThreshold),
      "mapping plane fixture was rejected");
  requireNear(plane[0], 0.0, 1e-6, "plane A changed");
  requireNear(plane[1], 0.0, 1e-6, "plane B changed");
  requireNear(plane[2], -1.0, 1e-6, "plane C changed");
  requireNear(plane[3], 1.0, 1e-6, "plane D changed");

  requireNear(
      mapping::radiansToDegrees(mapping::kPi),
      180.0,
      1e-12,
      "radian conversion changed");
  requireNear(
      mapping::degreesToRadians(180.0),
      mapping::kPi,
      1e-12,
      "degree conversion changed");
}
