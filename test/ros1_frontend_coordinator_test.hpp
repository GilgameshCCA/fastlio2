#ifndef FAST_LIO_TEST_ROS1_FRONTEND_COORDINATOR_TEST_HPP
#define FAST_LIO_TEST_ROS1_FRONTEND_COORDINATOR_TEST_HPP

/**
 * Focused task-5.1 tests for the production ROS 1 frontend seam.
 *
 * Public test interface:
 * - runRos1FrontendCoordinatorTests() verifies parameter mapping, same-spin
 *   event reduction, first-group handling, processor-start tracking, and
 *   immediate IMU completion validation.
 *
 * The tests call the production seam directly. They do not copy callback
 * coordination rules, emulate the processor, or enter mapping/publishing.
 */

// Runs all focused production coordinator tests or throws on the first fault.
void runRos1FrontendCoordinatorTests();

#endif  // FAST_LIO_TEST_ROS1_FRONTEND_COORDINATOR_TEST_HPP
