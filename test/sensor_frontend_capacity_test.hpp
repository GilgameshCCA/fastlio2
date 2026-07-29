#ifndef FAST_LIO_TEST_SENSOR_FRONTEND_CAPACITY_TEST_HPP
#define FAST_LIO_TEST_SENSOR_FRONTEND_CAPACITY_TEST_HPP

namespace fast_lio {
namespace core {
namespace test {

/**
 * Runs the task-3.3 LiDAR/IMU capacity and eviction contracts.
 *
 * The cases use only the public frontend API plus the read-only test observer.
 * They must not reproduce production queue or trimming decisions.
 */
void runSensorFrontendCapacityTests();

}  // namespace test
}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_TEST_SENSOR_FRONTEND_CAPACITY_TEST_HPP
