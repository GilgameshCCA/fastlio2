#ifndef FAST_LIO_TEST_FAST_LIO_CORE_LIFECYCLE_TEST_SUPPORT_HPP
#define FAST_LIO_TEST_FAST_LIO_CORE_LIFECYCLE_TEST_SUPPORT_HPP

#include "fast_lio/core/fast_lio_core.hpp"

#include <condition_variable>
#include <cstddef>
#include <mutex>
#include <string>
#include <vector>

namespace fast_lio {
namespace core {
namespace test {

// Stops one lifecycle test with a precise diagnostic when condition is false.
void require(bool condition, const std::string& message);

// Returns the smallest valid configuration used by lifecycle-only tests.
FastLioCoreConfig makeValidCoreConfig();

// Installs both required callbacks, recording events and discarding no results.
void registerRequiredCallbacks(
    FastLioCore& core,
    const EventCallback& event_callback);

// Waits with a bounded deadline for one public lifecycle value.
void waitForLifecycle(
    const FastLioCore& core,
    CoreLifecycle expected);

/**
 * Thread-safe recorder for ordered control-event attempts.
 */
class EventRecorder {
 public:
  // Records one immutable callback value and wakes bounded waiters.
  void record(const ControlEvent& event);

  // Waits until at least expected events have been recorded.
  void waitForCount(std::size_t expected);

  // Returns the current number of recorded events.
  std::size_t count() const;

  // Returns whether the first event is SessionStarted with expected ID.
  bool firstIsSessionStarted(std::uint64_t expected_session_id) const;

  // Returns a value copy of all events in callback order.
  std::vector<ControlEvent> snapshot() const;

 private:
  mutable std::mutex mutex_;
  std::condition_variable condition_;
  std::vector<ControlEvent> events_;
};

/**
 * Deterministic callback gate used to cross stop with one active callback.
 */
class CallbackGate {
 public:
  // Marks entry, waits for release, then returns from the callback.
  void invoke(const ControlEvent& event);

  // Waits until the callback has entered the gate.
  void waitUntilEntered();

  // Allows the blocked callback to return.
  void release();

  // Returns the exact number of callback entries.
  std::size_t entryCount() const;

 private:
  mutable std::mutex mutex_;
  std::condition_variable condition_;
  bool entered_ = false;
  bool released_ = false;
  std::size_t entry_count_ = 0;
};

}  // namespace test
}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_TEST_FAST_LIO_CORE_LIFECYCLE_TEST_SUPPORT_HPP
