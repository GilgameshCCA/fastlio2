#include "mapping_math.hpp"

// Calls the inline mapping formula from a second translation unit.
float mappingMathOdrProbe(
    const fast_lio::core::mapping::Point& left,
    const fast_lio::core::mapping::Point& right) {
  return fast_lio::core::mapping::squaredDistance(left, right);
}
