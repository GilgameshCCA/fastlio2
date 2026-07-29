#ifndef FAST_LIO_TEST_SENSOR_FRONTEND_GROUPING_TEST_HPP
#define FAST_LIO_TEST_SENSOR_FRONTEND_GROUPING_TEST_HPP

namespace fast_lio {
namespace core {
namespace test {

/**
 * Runs the task-3.2 public measurement-grouping behavior checks.
 *
 * The checks exercise SensorFrontend only through its public push/acquisition
 * API, except for the existing read-only snapshot used for storage-retention
 * assertions. The caller reports thrown diagnostics.
 *
 * Example:
 *   fast_lio::core::test::runSensorFrontendGroupingTests();
 *
 * This test module must not duplicate production grouping logic, expose
 * mutable frontend storage, or become part of an installed target.
 */
void runSensorFrontendGroupingTests();

}  // namespace test
}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_TEST_SENSOR_FRONTEND_GROUPING_TEST_HPP
