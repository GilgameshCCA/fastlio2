#ifndef FAST_LIO_TEST_SENSOR_FRONTEND_RESET_TEST_HPP
#define FAST_LIO_TEST_SENSOR_FRONTEND_RESET_TEST_HPP

namespace fast_lio {
namespace core {
namespace test {

/**
 * Runs task-3.3 resets that leave an established automatic time domain.
 *
 * The cases verify rollback, gap, and capacity F without implementing
 * downstream coordinator X policy or exposing mutable frontend state.
 */
void runSensorFrontendResetTests();

}  // namespace test
}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_TEST_SENSOR_FRONTEND_RESET_TEST_HPP
