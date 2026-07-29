#ifndef FAST_LIO_TEST_SENSOR_FRONTEND_EPOCH_TEST_HPP
#define FAST_LIO_TEST_SENSOR_FRONTEND_EPOCH_TEST_HPP

namespace fast_lio {
namespace core {
namespace test {

/**
 * Runs task-3.3 raw-time, reset-reason, and epoch-isolation contracts.
 *
 * The cases drive only public pushes/acquisition and read copied test state.
 * Coordinator X latching and processor state are outside this module.
 */
void runSensorFrontendEpochTests();

}  // namespace test
}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_TEST_SENSOR_FRONTEND_EPOCH_TEST_HPP
