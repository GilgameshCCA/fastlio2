#ifndef FAST_LIO_TEST_SENSOR_FRONTEND_LONG_RUN_TEST_HPP
#define FAST_LIO_TEST_SENSOR_FRONTEND_LONG_RUN_TEST_HPP

namespace fast_lio {
namespace core {
namespace test {

/**
 * Runs the task-3.4 frontend warm-up and 10000-frame storage contract.
 *
 * The test uses only the public frontend API plus the read-only test observer.
 * It must not infer process RSS, total allocation counts, or mutable access.
 */
void runSensorFrontendLongRunTests();

}  // namespace test
}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_TEST_SENSOR_FRONTEND_LONG_RUN_TEST_HPP
