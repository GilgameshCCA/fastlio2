#ifndef FAST_LIO_TEST_IMU_PROCESSOR_PROPAGATION_TEST_HPP
#define FAST_LIO_TEST_IMU_PROCESSOR_PROPAGATION_TEST_HPP

/**
 * Task-4.3 propagation boundary tests for the internal IMU processor.
 *
 * verifyImuProcessorPropagationBoundaries() exercises the real processor with
 * retained/current IMU pairs, including the D2-6 single-sample, zero-dt,
 * zero-point-cloud, invalid-interval, and D2-8 stable-sort cases.
 *
 * This module does not reproduce prediction formulas, inspect mutable
 * processor storage, register a separate executable, or coordinate ROS/X.
 */

// Verifies propagation interval, commit, empty-cloud, and stable-sort rules.
void verifyImuProcessorPropagationBoundaries();

#endif  // FAST_LIO_TEST_IMU_PROCESSOR_PROPAGATION_TEST_HPP
