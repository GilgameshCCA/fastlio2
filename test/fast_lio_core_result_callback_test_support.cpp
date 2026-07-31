#include "fast_lio_core_result_callback_test_support.hpp"

#include "fast_lio_core_fault_test_support.hpp"
#include "fast_lio_core_session_test_support.hpp"
#include "fast_lio_core_test_access.hpp"

#include <chrono>
#include <stdexcept>
#include <thread>
#include <utility>

namespace fast_lio {
namespace core {
namespace test {
namespace {

constexpr auto kResultTimeout = std::chrono::seconds(5);

}  // namespace

// Creates one positive-capacity caller queue.
BoundedLeaseQueue::BoundedLeaseQueue(std::size_t capacity)
    : capacity_(capacity) {
  if (capacity_ == 0) {
    throw std::invalid_argument(
        "bounded result queue capacity must be positive");
  }
}

// Moves one lease in, dropping the caller's oldest lease when full.
void BoundedLeaseQueue::push(FrameResultLease&& lease) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (leases_.size() == capacity_) {
    leases_.pop_front();
    ++dropped_oldest_count_;
  }
  leases_.push_back(std::move(lease));
}

// Returns the current caller-owned lease count.
std::size_t BoundedLeaseQueue::size() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return leases_.size();
}

// Returns the caller's independent drop-oldest count.
std::uint64_t BoundedLeaseQueue::droppedOldestCount() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return dropped_oldest_count_;
}

// Releases one oldest caller-held lease.
void BoundedLeaseQueue::releaseOldest() {
  std::lock_guard<std::mutex> lock(mutex_);
  require(!leases_.empty(), "caller queue has no lease to release");
  leases_.pop_front();
}

// Releases every caller-held lease.
void BoundedLeaseQueue::clear() {
  std::lock_guard<std::mutex> lock(mutex_);
  leases_.clear();
}

// Moves the lease in, blocks until release, then returns its slot.
void ResultCallbackGate::invoke(FrameResultLease&& lease) {
  std::unique_lock<std::mutex> lock(mutex_);
  held_ = std::move(lease);
  entered_ = true;
  ++entry_count_;
  condition_.notify_all();
  require(
      condition_.wait_until(
          lock,
          std::chrono::system_clock::now() + kResultTimeout,
          [this] { return released_; }),
      "result callback release timed out");
  held_ = {};
}

// Waits with a bounded timeout until the callback is active.
void ResultCallbackGate::waitUntilEntered() {
  std::unique_lock<std::mutex> lock(mutex_);
  require(
      condition_.wait_until(
          lock,
          std::chrono::system_clock::now() + kResultTimeout,
          [this] { return entered_; }),
      "result callback entry timed out");
}

// Allows the active result callback to release its lease and return.
void ResultCallbackGate::release() {
  std::lock_guard<std::mutex> lock(mutex_);
  released_ = true;
  condition_.notify_all();
}

// Returns the exact number of result callback entries.
std::size_t ResultCallbackGate::entryCount() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return entry_count_;
}

// Registers callbacks, starts, and waits for a settled anchored session.
void startAnchoredOutputCore(
    FastLioCore& core,
    EventRecorder& events,
    ResultCallback result_callback,
    EventCallback event_callback) {
  require(
      core.setResultCallback(std::move(result_callback)),
      "output-test result callback registration failed");
  require(
      core.setEventCallback(std::move(event_callback)),
      "output-test event callback registration failed");
  require(
      core.start().status == StartStatus::kSuccess,
      "output-test core did not start");
  events.waitForCount(1);
  testing::waitForWorkerIdle();
  const std::uint64_t prior_idle_waits =
      testing::workerIdleWaitCount();
  anchorSession(core);
  const auto deadline =
      std::chrono::steady_clock::now() + kResultTimeout;
  while (testing::workerIdleWaitCount() == prior_idle_waits) {
    require(
        std::chrono::steady_clock::now() < deadline,
        "anchored output worker did not settle");
    std::this_thread::yield();
  }
}

// Feeds serial groups until a predicate succeeds or a bounded limit expires.
void driveCoreUntil(
    FastLioCore& core,
    std::size_t& group_index,
    const std::function<bool()>& predicate) {
  for (; group_index < 100 && !predicate(); ++group_index) {
    const std::uint64_t prior_idle_waits =
        testing::workerIdleWaitCount();
    submitFaultGroup(
        core, static_cast<double>(group_index + 1) * 0.01);
    const auto deadline =
        std::chrono::steady_clock::now() + kResultTimeout;
    while (!predicate() &&
           core.state().lifecycle == CoreLifecycle::kRunning &&
           testing::workerIdleWaitCount() == prior_idle_waits) {
      require(
          std::chrono::steady_clock::now() < deadline,
          "output-test group did not settle");
      std::this_thread::yield();
    }
  }
  require(predicate(), "output-test predicate was not reached");
}

}  // namespace test
}  // namespace core
}  // namespace fast_lio
