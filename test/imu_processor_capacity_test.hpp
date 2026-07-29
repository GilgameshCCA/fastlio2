#ifndef FAST_LIO_TEST_IMU_PROCESSOR_CAPACITY_TEST_HPP
#define FAST_LIO_TEST_IMU_PROCESSOR_CAPACITY_TEST_HPP

/**
 * Task-4.4 retained-storage and long-run contract for ImuProcessor.
 *
 * The test warms only processor-owned reusable pose/output scratch, then
 * checks their actual capacities across 10000 ordinary groups. It does not
 * constrain input groups, caller output, local prediction objects, RSS, or
 * total allocation counts.
 */

// Verifies maximum-path warm-up and 10000-group capacity stability.
void verifyImuProcessorCapacityStability();

#endif  // FAST_LIO_TEST_IMU_PROCESSOR_CAPACITY_TEST_HPP
