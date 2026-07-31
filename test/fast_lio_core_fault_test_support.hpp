#ifndef FAST_LIO_TEST_FAST_LIO_CORE_FAULT_TEST_SUPPORT_HPP
#define FAST_LIO_TEST_FAST_LIO_CORE_FAULT_TEST_SUPPORT_HPP

#include "fast_lio/core/fast_lio_core.hpp"
#include "fast_lio_core_lifecycle_test_support.hpp"

namespace fast_lio {
namespace core {
namespace test {

// Returns one nine-point plane frame that reaches mapping insertion.
Mid360Frame makeFaultMappingFrame(double timestamp_seconds);

// Returns one finite stationary native-unit IMU value.
ImuSample makeFaultImu(double timestamp_seconds);

// Starts and anchors one fault-test core in session 1.
void startAndAnchorFaultCore(
    FastLioCore& core,
    EventRecorder& events);

// Submits one complete zero-duration group at the supplied timestamp.
void submitFaultGroup(
    FastLioCore& core,
    double timestamp_seconds);

// Verifies one terminal event/state and then safely stops the core.
void requireTerminalFault(
    FastLioCore& core,
    EventRecorder& events,
    TerminalFaultReason reason);

}  // namespace test
}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_TEST_FAST_LIO_CORE_FAULT_TEST_SUPPORT_HPP
