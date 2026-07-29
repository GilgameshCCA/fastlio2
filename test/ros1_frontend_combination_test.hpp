#ifndef FAST_LIO_TEST_ROS1_FRONTEND_COMBINATION_TEST_HPP
#define FAST_LIO_TEST_ROS1_FRONTEND_COMBINATION_TEST_HPP

/**
 * Deterministic task-5.3 ROS 1 frontend combination tests.
 *
 * Public test interface:
 * - runRos1FrontendCombinationTests() sends synthetic Livox and IMU messages
 *   through both production adapters, SensorFrontend, the production epoch
 *   coordinator, and both direct ImuProcessor/IKFoM and MappingEngine paths.
 *
 * The tests cover only parameter mapping, adaptation, grouping, first-frame
 * handling, processor outcomes, real matching/map outcomes, and epoch
 * coordination. They do not copy production coordination rules, publish ROS
 * messages, provide recovery APIs, or register another xUnit executable.
 */

// Runs all deterministic ROS 1 combination cases or throws on the first fault.
void runRos1FrontendCombinationTests();

#endif  // FAST_LIO_TEST_ROS1_FRONTEND_COMBINATION_TEST_HPP
