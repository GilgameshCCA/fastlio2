#ifndef FAST_LIO_TEST_FAST_LIO_CORE_SESSION_TEST_SUPPORT_HPP
#define FAST_LIO_TEST_FAST_LIO_CORE_SESSION_TEST_SUPPORT_HPP

#include "fast_lio/core/fast_lio_core.hpp"
#include "fast_lio_core_lifecycle_test_support.hpp"

#include <cstdint>

namespace fast_lio {
namespace core {
namespace test {

// Returns one finite frame that preprocesses to one zero-duration point.
Mid360Frame makeSessionFrame(double timestamp_seconds);

// Returns one finite native-unit IMU sample.
ImuSample makeSessionImu(double timestamp_seconds);

// Starts one core and waits for SessionStarted(1).
void startSessionCore(FastLioCore& core, EventRecorder& events);

// Submits and waits for the first ready group to commit the time anchor.
void anchorSession(FastLioCore& core);

// Verifies the exact old/new transition event order and reason.
void requireSessionTransition(
    const EventRecorder& events,
    std::uint64_t old_session_id,
    std::uint64_t new_session_id,
    SessionInterruptionReason reason);

// Waits until the public session identifier equals the requested value.
void waitForSessionId(
    const FastLioCore& core,
    std::uint64_t session_id);

}  // namespace test
}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_TEST_FAST_LIO_CORE_SESSION_TEST_SUPPORT_HPP
