#ifndef FAST_LIO_TEST_IMU_PROCESSOR_INITIALIZATION_TEST_HPP
#define FAST_LIO_TEST_IMU_PROCESSOR_INITIALIZATION_TEST_HPP

/**
 * Task-4.2 initialization and result-protocol test module.
 *
 * Public interface: verifyImuProcessorInitialization() runs deterministic
 * first-initialization, threshold, and atomic-fault checks against the real
 * internal ImuProcessor and IKFoM filter.
 *
 * This test module does not emulate production initialization, expose mutable
 * processor storage, register another test executable, or lock task-4.3 point
 * compensation behavior.
 */

// Verifies the D2-6 initialization state machine and three-state result.
void verifyImuProcessorInitialization();

// Verifies task-4.2 input, configuration, and state fault atomicity.
void verifyImuProcessorInitializationFaults();

// Verifies configuration and caller-EKF preflight fault atomicity.
void verifyImuProcessorConfigurationFaults();

#endif  // FAST_LIO_TEST_IMU_PROCESSOR_INITIALIZATION_TEST_HPP
