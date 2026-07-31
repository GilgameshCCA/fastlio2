#include "fast_lio_core_lifecycle_test_support.hpp"

#include <chrono>
#include <stdexcept>
#include <thread>
#include <variant>

namespace fast_lio {
namespace core {
namespace test {

namespace {
constexpr auto kTestTimeout = std::chrono::seconds(5);
}  // namespace

// Stops one lifecycle test with a precise diagnostic when condition is false.
void require(bool condition, const std::string& message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

// Returns the smallest valid configuration used by lifecycle-only tests.
FastLioCoreConfig makeValidCoreConfig() {
  FastLioCoreConfig config{};
  config.frontend.preprocessing = {false, 4, 0.01, 1};
  return config;
}

// Installs both required callbacks, recording events and discarding no results.
void registerRequiredCallbacks(
    FastLioCore& core,
    const EventCallback& event_callback) {
  require(
      core.setResultCallback([](FrameResultLease&&) {}),
      "result callback registration failed");
  require(
      core.setEventCallback(event_callback),
      "event callback registration failed");
}

// Waits with a bounded deadline for one public lifecycle value.
void waitForLifecycle(
    const FastLioCore& core,
    CoreLifecycle expected) {
  const auto deadline = std::chrono::steady_clock::now() + kTestTimeout;
  while (core.state().lifecycle != expected) {
    require(
        std::chrono::steady_clock::now() < deadline,
        "lifecycle transition timed out");
    std::this_thread::yield();
  }
}

// Records one immutable callback value and wakes bounded waiters.
void EventRecorder::record(const ControlEvent& event) {
  std::lock_guard<std::mutex> lock(mutex_);
  events_.push_back(event);
  condition_.notify_all();
}

// Waits until at least expected events have been recorded.
void EventRecorder::waitForCount(std::size_t expected) {
  std::unique_lock<std::mutex> lock(mutex_);
  require(
      condition_.wait_until(
          lock,
          std::chrono::system_clock::now() + kTestTimeout,
          [this, expected] { return events_.size() >= expected; }),
      "control-event callback timed out");
}

// Returns the current number of recorded events.
std::size_t EventRecorder::count() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return events_.size();
}

// Returns whether the first event is SessionStarted with expected ID.
bool EventRecorder::firstIsSessionStarted(
    std::uint64_t expected_session_id) const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (events_.empty() ||
      !std::holds_alternative<SessionStarted>(events_.front())) {
    return false;
  }
  return std::get<SessionStarted>(events_.front()).session_id ==
      expected_session_id;
}

// Returns a value copy of all events in callback order.
std::vector<ControlEvent> EventRecorder::snapshot() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return events_;
}

// Marks entry, waits for release, then returns from the callback.
void CallbackGate::invoke(const ControlEvent&) {
  std::unique_lock<std::mutex> lock(mutex_);
  entered_ = true;
  ++entry_count_;
  condition_.notify_all();
  require(
      condition_.wait_until(
          lock,
          std::chrono::system_clock::now() + kTestTimeout,
          [this] { return released_; }),
      "callback release timed out");
}

// Waits until the callback has entered the gate.
void CallbackGate::waitUntilEntered() {
  std::unique_lock<std::mutex> lock(mutex_);
  require(
      condition_.wait_until(
          lock,
          std::chrono::system_clock::now() + kTestTimeout,
          [this] { return entered_; }),
      "callback entry timed out");
}

// Allows the blocked callback to return.
void CallbackGate::release() {
  std::lock_guard<std::mutex> lock(mutex_);
  released_ = true;
  condition_.notify_all();
}

// Returns the exact number of callback entries.
std::size_t CallbackGate::entryCount() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return entry_count_;
}

}  // namespace test
}  // namespace core
}  // namespace fast_lio
