#ifndef FAST_LIO_TEST_SENSOR_FRONTEND_VALIDATION_TEST_HPP
#define FAST_LIO_TEST_SENSOR_FRONTEND_VALIDATION_TEST_HPP

namespace fast_lio {
namespace core {
namespace test {

/**
 * Runs task-3.3 non-finite input and rejection-counter contracts.
 *
 * These tests verify public push results and copied observer state only. They
 * must not call preprocessing directly or duplicate frontend mutation logic.
 */
void runSensorFrontendValidationTests();

}  // namespace test
}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_TEST_SENSOR_FRONTEND_VALIDATION_TEST_HPP
