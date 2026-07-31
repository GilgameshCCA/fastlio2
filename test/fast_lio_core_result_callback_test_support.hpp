#ifndef FAST_LIO_TEST_FAST_LIO_CORE_RESULT_CALLBACK_TEST_SUPPORT_HPP
#define FAST_LIO_TEST_FAST_LIO_CORE_RESULT_CALLBACK_TEST_SUPPORT_HPP

#include "fast_lio_core_lifecycle_test_support.hpp"

#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>

namespace fast_lio {
namespace core {
namespace test {

/**
 * Caller-owned single-consumer queue implementing drop-oldest/keep-newest.
 *
 * The core sees only push() through its callback. Queue capacity, oldest
 * deletion, and caller-side drop accounting remain entirely outside core
 * state, matching the D4-4 responsibility boundary.
 */
class BoundedLeaseQueue {
 public:
  // Creates one positive-capacity caller queue.
  explicit BoundedLeaseQueue(std::size_t capacity);

  // Moves one lease in, dropping the caller's oldest lease when full.
  void push(FrameResultLease&& lease);

  // Returns the current caller-owned lease count.
  std::size_t size() const;

  // Returns the caller's independent drop-oldest count.
  std::uint64_t droppedOldestCount() const;

  // Releases one oldest caller-held lease.
  void releaseOldest();

  // Releases every caller-held lease.
  void clear();

 private:
  const std::size_t capacity_;
  mutable std::mutex mutex_;
  std::deque<FrameResultLease> leases_;
  std::uint64_t dropped_oldest_count_ = 0;
};

/**
 * Deterministic result-callback gate retaining its in-flight lease.
 */
class ResultCallbackGate {
 public:
  // Moves the lease in, blocks until release, then returns its slot.
  void invoke(FrameResultLease&& lease);

  // Waits with a bounded timeout until the callback is active.
  void waitUntilEntered();

  // Allows the active result callback to release its lease and return.
  void release();

  // Returns the exact number of result callback entries.
  std::size_t entryCount() const;

 private:
  mutable std::mutex mutex_;
  std::condition_variable condition_;
  bool entered_ = false;
  bool released_ = false;
  std::size_t entry_count_ = 0;
  FrameResultLease held_;
};

// Registers callbacks, starts, and waits for a settled anchored session.
void startAnchoredOutputCore(
    FastLioCore& core,
    EventRecorder& events,
    ResultCallback result_callback,
    EventCallback event_callback);

// Feeds serial groups until a predicate succeeds or a bounded limit expires.
void driveCoreUntil(
    FastLioCore& core,
    std::size_t& group_index,
    const std::function<bool()>& predicate);

}  // namespace test
}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_TEST_FAST_LIO_CORE_RESULT_CALLBACK_TEST_SUPPORT_HPP
