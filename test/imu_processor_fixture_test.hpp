#ifndef FAST_LIO_TEST_IMU_PROCESSOR_FIXTURE_TEST_HPP
#define FAST_LIO_TEST_IMU_PROCESSOR_FIXTURE_TEST_HPP

/**
 * Fixed task-4.3 numerical-equivalence tests for the internal IMU processor.
 *
 * verifyImuProcessorFixtureEquivalence() replays the two immutable legacy
 * cases through ImuProcessor and compares complete X/P, point semantics, PCL
 * metadata, results, and committed anchors.
 *
 * This module performs no frontend replay, ROS coordination, fixture writes,
 * formula duplication, or registration of another test executable.
 */

// Replays both fixed legacy-equivalence IMU processor cases.
void verifyImuProcessorFixtureEquivalence();

#endif  // FAST_LIO_TEST_IMU_PROCESSOR_FIXTURE_TEST_HPP
