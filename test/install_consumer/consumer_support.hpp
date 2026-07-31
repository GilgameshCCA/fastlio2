#ifndef FAST_LIO_TEST_INSTALL_CONSUMER_SUPPORT_HPP
#define FAST_LIO_TEST_INSTALL_CONSUMER_SUPPORT_HPP

#include "fast_lio/core/fast_lio_core.hpp"

#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>

namespace fast_lio {
namespace install_test {

/**
 * Consumer-owned Q-capacity result queue with drop-oldest/keep-newest policy.
 *
 * This example uses only installed public types. It does not inspect or mutate
 * the core's fixed Q+2 pool and keeps caller drop accounting separate.
 */
class BoundedResultQueue {
 public:
  // Creates one positive-capacity caller queue.
  explicit BoundedResultQueue(std::size_t capacity);

  // Moves one callback lease in and drops the oldest lease when full.
  void push(core::FrameResultLease&& lease);

  // Waits until at least the requested callback count has been observed.
  void waitForCallbacks(std::size_t expected);

  // Returns the retained caller queue size.
  std::size_t size() const;

  // Returns the independent caller drop-oldest count.
  std::uint64_t droppedOldestCount() const;

  // Returns the total number of result callback entries.
  std::uint64_t callbackCount() const;

 private:
  const std::size_t capacity_;
  mutable std::mutex mutex_;
  std::condition_variable condition_;
  std::deque<core::FrameResultLease> leases_;
  std::uint64_t dropped_oldest_count_ = 0;
  std::uint64_t callback_count_ = 0;
};

/**
 * Consumer-owned count of installed control-event callback values.
 */
class EventCounter {
 public:
  // Records one closed public event and wakes waiters.
  void record(const core::ControlEvent& event);

  // Waits until SessionStarted has been observed.
  void waitForSessionStarted();

  // Returns the initialization-completed event count.
  std::uint64_t initializationCompletedCount() const;

 private:
  mutable std::mutex mutex_;
  std::condition_variable condition_;
  std::uint64_t session_started_count_ = 0;
  std::uint64_t initialization_completed_count_ = 0;
};

// Throws one consumer-scoped diagnostic when a contract is false.
void requireConsumer(
    bool condition,
    const std::string& message);

// Returns one valid installed core configuration with caller capacity Q.
core::FastLioCoreConfig makeConsumerConfig(std::size_t queue_capacity);

// Returns one fixed plane frame that reaches installed mapping output.
core::Mid360Frame makeConsumerFrame(double timestamp_seconds);

// Returns one finite native-specific-force IMU sample.
core::ImuSample makeConsumerImu(double timestamp_seconds);

// Pushes enough bounded fixed input to deliver at least three results.
void feedConsumerCore(core::FastLioCore& core);

// Waits with a bounded deadline for one stable lifecycle value.
void waitForConsumerLifecycle(
    const core::FastLioCore& core,
    core::CoreLifecycle expected);

}  // namespace install_test
}  // namespace fast_lio

#endif  // FAST_LIO_TEST_INSTALL_CONSUMER_SUPPORT_HPP
