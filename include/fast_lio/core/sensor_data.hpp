#ifndef FAST_LIO_CORE_SENSOR_DATA_HPP
#define FAST_LIO_CORE_SENSOR_DATA_HPP

#include <cstdint>
#include <vector>

namespace fast_lio {
namespace core {

struct Mid360Point {
  float x;
  float y;
  float z;
  std::uint8_t reflectivity;
  std::uint8_t tag;
  std::uint8_t line;
  std::uint32_t offset_time;
};

struct Mid360Frame {
  double timestamp_seconds;
  std::vector<Mid360Point> points;
};

}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_CORE_SENSOR_DATA_HPP
