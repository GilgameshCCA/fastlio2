#include "consumer_support.hpp"

#include <chrono>
#include <stdexcept>
#include <thread>
#include <variant>

namespace fast_lio {
namespace install_test {
namespace {

constexpr auto kConsumerTimeout = std::chrono::seconds(10);

}  // namespace

// Creates one positive-capacity caller queue.
BoundedResultQueue::BoundedResultQueue(std::size_t capacity)
    : capacity_(capacity) {
  requireConsumer(
      capacity_ > 0,
      "installed caller queue capacity must be positive");
}

// Moves one callback lease in and drops the oldest lease when full.
void BoundedResultQueue::push(
    core::FrameResultLease&& lease) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (leases_.size() == capacity_) {
    leases_.pop_front();
    ++dropped_oldest_count_;
  }
  leases_.push_back(std::move(lease));
  ++callback_count_;
  condition_.notify_all();
}

// Waits until at least the requested callback count has been observed.
void BoundedResultQueue::waitForCallbacks(std::size_t expected) {
  std::unique_lock<std::mutex> lock(mutex_);
  requireConsumer(
      condition_.wait_until(
          lock,
          std::chrono::system_clock::now() + kConsumerTimeout,
          [this, expected] {
            return callback_count_ >= expected;
          }),
      "installed result callback timed out");
}

// Returns the retained caller queue size.
std::size_t BoundedResultQueue::size() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return leases_.size();
}

// Returns the independent caller drop-oldest count.
std::uint64_t BoundedResultQueue::droppedOldestCount() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return dropped_oldest_count_;
}

// Returns the total number of result callback entries.
std::uint64_t BoundedResultQueue::callbackCount() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return callback_count_;
}

// Records one closed public event and wakes waiters.
void EventCounter::record(const core::ControlEvent& event) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (std::holds_alternative<core::SessionStarted>(event)) {
    ++session_started_count_;
  }
  if (std::holds_alternative<
          core::ImuInitializationCompleted>(event)) {
    ++initialization_completed_count_;
  }
  condition_.notify_all();
}

// Waits until SessionStarted has been observed.
void EventCounter::waitForSessionStarted() {
  std::unique_lock<std::mutex> lock(mutex_);
  requireConsumer(
      condition_.wait_until(
          lock,
          std::chrono::system_clock::now() + kConsumerTimeout,
          [this] { return session_started_count_ > 0; }),
      "installed SessionStarted callback timed out");
}

// Returns the initialization-completed event count.
std::uint64_t EventCounter::initializationCompletedCount() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return initialization_completed_count_;
}

// Throws one consumer-scoped diagnostic when a contract is false.
void requireConsumer(
    bool condition,
    const std::string& message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

// Returns one valid installed core configuration with caller capacity Q.
core::FastLioCoreConfig makeConsumerConfig(
    std::size_t queue_capacity) {
  core::FastLioCoreConfig config;
  config.frontend.preprocessing = {false, 4, 0.01, 1};
  config.mapping.scan_voxel_leaf_size = 0.25;
  config.outputs.downsampled_world = true;
  config.result_queue_capacity = queue_capacity;
  return config;
}

// Returns one fixed plane frame that reaches installed mapping output.
core::Mid360Frame makeConsumerFrame(
    double timestamp_seconds) {
  core::Mid360Frame frame;
  frame.timestamp_seconds = timestamp_seconds;
  frame.points.push_back({});
  for (int x = -1; x <= 1; ++x) {
    for (int y = -1; y <= 1; ++y) {
      frame.points.push_back(core::Mid360Point{
          static_cast<float>(x),
          static_cast<float>(y),
          1.0F,
          static_cast<std::uint8_t>(
              (x + 1) * 3 + y + 2),
          0x10,
          0,
          0});
    }
  }
  return frame;
}

// Returns one finite native-specific-force IMU sample.
core::ImuSample makeConsumerImu(
    double timestamp_seconds) {
  return {
      timestamp_seconds,
      {0.0, 0.0, 1.0},
      {0.0, 0.0, 0.0}};
}

// Pushes enough bounded fixed input to deliver at least three results.
void feedConsumerCore(core::FastLioCore& core) {
  for (std::size_t index = 0; index < 16; ++index) {
    const double timestamp =
        static_cast<double>(index) * 0.01;
    requireConsumer(
        core.pushLidar(makeConsumerFrame(timestamp)).status ==
                core::InputStatus::kAccepted &&
            core.pushImu(makeConsumerImu(timestamp)).status ==
                core::InputStatus::kAccepted,
        "installed fixed input was not accepted");
  }
}

// Waits with a bounded deadline for one stable lifecycle value.
void waitForConsumerLifecycle(
    const core::FastLioCore& core,
    core::CoreLifecycle expected) {
  const auto deadline =
      std::chrono::steady_clock::now() + kConsumerTimeout;
  while (core.state().lifecycle != expected) {
    requireConsumer(
        std::chrono::steady_clock::now() < deadline,
        "installed lifecycle transition timed out");
    std::this_thread::yield();
  }
}

}  // namespace install_test
}  // namespace fast_lio
