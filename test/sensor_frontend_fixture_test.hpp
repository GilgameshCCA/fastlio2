#ifndef FAST_LIO_TEST_SENSOR_FRONTEND_FIXTURE_TEST_HPP
#define FAST_LIO_TEST_SENSOR_FRONTEND_FIXTURE_TEST_HPP

namespace fast_lio {
namespace core {
namespace test {

/**
 * Replays the stable legacy-equivalence frontend fixture slice.
 *
 * The fixture input drives SensorFrontend through public push/acquire calls,
 * while the matching steps and grouped-IMU files are the comparison oracle.
 * Call runSensorFrontendFixtureTests() from the sensor_frontend_test binary.
 *
 * This test-only module covers preprocessing-to-grouping behavior; it does not
 * emulate the legacy harness, processor, coordinator, EKF, or output writer.
 * It must not generate, rewrite, or relax the archived fixture data.
 */
void runSensorFrontendFixtureTests();

}  // namespace test
}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_TEST_SENSOR_FRONTEND_FIXTURE_TEST_HPP
