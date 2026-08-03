#include "phase6_allocation_counter.hpp"

#include <atomic>
#include <cstdlib>
#include <mutex>
#include <new>
#include <stdexcept>

namespace {

std::atomic<std::uint64_t> next_generation{1};
std::atomic<std::uint64_t> active_generation{0};
std::atomic<std::uint64_t> registered_thread_count{0};
std::atomic<std::uint64_t> allocation_count{0};
std::atomic<std::uint64_t> unregistered_allocation_count{0};
std::atomic<std::uint64_t> deallocation_count{0};
std::atomic<std::uint64_t> allocated_byte_count{0};
std::mutex generation_mutex;
thread_local std::uint64_t registered_generation = 0;

// Records one allocation only for a thread registered in the active generation.
void recordAllocation(const std::size_t size) noexcept {
  const std::uint64_t active =
      active_generation.load(std::memory_order_acquire);
  if (active == 0) {
    return;
  }
  if (registered_generation != active) {
    unregistered_allocation_count.fetch_add(1, std::memory_order_relaxed);
    return;
  }
  allocation_count.fetch_add(1, std::memory_order_relaxed);
  allocated_byte_count.fetch_add(size, std::memory_order_relaxed);
}

// Records one deallocation only for a thread registered in the active generation.
void recordDeallocation() noexcept {
  const std::uint64_t active =
      active_generation.load(std::memory_order_acquire);
  if (active != 0 && registered_generation == active) {
    deallocation_count.fetch_add(1, std::memory_order_relaxed);
  }
}

// Allocates unaligned storage and applies the test-only observation hook.
void* allocateStorage(const std::size_t size) {
  const std::size_t actual_size = size == 0 ? 1 : size;
  void* storage = std::malloc(actual_size);
  if (storage == nullptr) {
    throw std::bad_alloc();
  }
  recordAllocation(actual_size);
  return storage;
}

// Allocates aligned storage and applies the test-only observation hook.
void* allocateAlignedStorage(
    const std::size_t size,
    const std::size_t alignment) {
  const std::size_t actual_size = size == 0 ? 1 : size;
  void* storage = nullptr;
  if (posix_memalign(&storage, alignment, actual_size) != 0) {
    throw std::bad_alloc();
  }
  recordAllocation(actual_size);
  return storage;
}

// Releases storage after observing a registered-thread deallocation.
void releaseStorage(void* storage) noexcept {
  if (storage != nullptr) {
    recordDeallocation();
    std::free(storage);
  }
}

}  // namespace

namespace fast_lio {
namespace phase6_test {

// Starts a unique active generation and registers this thread.
ScopedAllocationCounter::ScopedAllocationCounter() {
  generation_ = next_generation.fetch_add(1, std::memory_order_relaxed);
  const std::lock_guard<std::mutex> lock(generation_mutex);
  if (active_generation.load(std::memory_order_acquire) != 0U) {
    throw std::logic_error("an allocation generation is already active");
  }
  allocation_count.store(0, std::memory_order_relaxed);
  unregistered_allocation_count.store(0, std::memory_order_relaxed);
  deallocation_count.store(0, std::memory_order_relaxed);
  allocated_byte_count.store(0, std::memory_order_relaxed);
  registered_generation = generation_;
  registered_thread_count.store(1, std::memory_order_relaxed);
  active_ = true;
  active_generation.store(generation_, std::memory_order_release);
}

// Stops an active generation before the test scope releases its fixtures.
ScopedAllocationCounter::~ScopedAllocationCounter() {
  stop();
}

// Returns the immutable registration token for this scope.
std::uint64_t ScopedAllocationCounter::generation() const noexcept {
  return generation_;
}

// Registers the calling worker only while this exact generation is active.
bool ScopedAllocationCounter::registerCurrentThread() const noexcept {
  const std::lock_guard<std::mutex> lock(generation_mutex);
  if (active_generation.load(std::memory_order_acquire) != generation_) {
    return false;
  }
  if (registered_generation != generation_) {
    registered_thread_count.fetch_add(1, std::memory_order_relaxed);
  }
  registered_generation = generation_;
  return true;
}

// Copies all atomic counts without changing the active generation.
AllocationSnapshot ScopedAllocationCounter::snapshot() const noexcept {
  return {
      generation_,
      registered_thread_count.load(std::memory_order_relaxed),
      allocation_count.load(std::memory_order_relaxed),
      unregistered_allocation_count.load(std::memory_order_relaxed),
      deallocation_count.load(std::memory_order_relaxed),
      allocated_byte_count.load(std::memory_order_relaxed)};
}

// Closes this scope once and returns its final immutable counts.
AllocationSnapshot ScopedAllocationCounter::stop() noexcept {
  const std::lock_guard<std::mutex> lock(generation_mutex);
  if (active_) {
    if (active_generation.load(std::memory_order_acquire) == generation_) {
      active_generation.store(0U, std::memory_order_release);
    }
    registered_generation = 0;
    active_ = false;
  }
  return snapshot();
}

}  // namespace phase6_test
}  // namespace fast_lio

// Allocates scalar storage through the test executable's counter.
void* operator new(const std::size_t size) {
  return allocateStorage(size);
}

// Allocates array storage through the test executable's counter.
void* operator new[](const std::size_t size) {
  return allocateStorage(size);
}

// Provides nonthrowing scalar allocation with identical observation semantics.
void* operator new(const std::size_t size, const std::nothrow_t&) noexcept {
  try {
    return allocateStorage(size);
  } catch (...) {
    return nullptr;
  }
}

// Provides nonthrowing array allocation with identical observation semantics.
void* operator new[](const std::size_t size, const std::nothrow_t&) noexcept {
  try {
    return allocateStorage(size);
  } catch (...) {
    return nullptr;
  }
}

// Releases scalar storage through the test executable's counter.
void operator delete(void* storage) noexcept {
  releaseStorage(storage);
}

// Releases array storage through the test executable's counter.
void operator delete[](void* storage) noexcept {
  releaseStorage(storage);
}

// Releases sized scalar storage without using the size as a second event.
void operator delete(void* storage, std::size_t) noexcept {
  releaseStorage(storage);
}

// Releases sized array storage without using the size as a second event.
void operator delete[](void* storage, std::size_t) noexcept {
  releaseStorage(storage);
}

// Releases failed-construction nonthrowing scalar storage.
void operator delete(
    void* storage,
    const std::nothrow_t&) noexcept {
  releaseStorage(storage);
}

// Releases failed-construction nonthrowing array storage.
void operator delete[](
    void* storage,
    const std::nothrow_t&) noexcept {
  releaseStorage(storage);
}

// Allocates aligned scalar storage through the test executable's counter.
void* operator new(const std::size_t size, const std::align_val_t alignment) {
  return allocateAlignedStorage(size, static_cast<std::size_t>(alignment));
}

// Allocates aligned array storage through the test executable's counter.
void* operator new[](const std::size_t size, const std::align_val_t alignment) {
  return allocateAlignedStorage(size, static_cast<std::size_t>(alignment));
}

// Provides nonthrowing aligned scalar allocation with identical observation.
void* operator new(
    const std::size_t size,
    const std::align_val_t alignment,
    const std::nothrow_t&) noexcept {
  try {
    return allocateAlignedStorage(size, static_cast<std::size_t>(alignment));
  } catch (...) {
    return nullptr;
  }
}

// Provides nonthrowing aligned array allocation with identical observation.
void* operator new[](
    const std::size_t size,
    const std::align_val_t alignment,
    const std::nothrow_t&) noexcept {
  try {
    return allocateAlignedStorage(size, static_cast<std::size_t>(alignment));
  } catch (...) {
    return nullptr;
  }
}

// Releases aligned scalar storage through the test executable's counter.
void operator delete(void* storage, std::align_val_t) noexcept {
  releaseStorage(storage);
}

// Releases aligned array storage through the test executable's counter.
void operator delete[](void* storage, std::align_val_t) noexcept {
  releaseStorage(storage);
}

// Releases sized aligned scalar storage through the test counter.
void operator delete(void* storage, std::size_t, std::align_val_t) noexcept {
  releaseStorage(storage);
}

// Releases sized aligned array storage through the test counter.
void operator delete[](void* storage, std::size_t, std::align_val_t) noexcept {
  releaseStorage(storage);
}

// Releases failed-construction nonthrowing aligned scalar storage.
void operator delete(
    void* storage,
    std::align_val_t,
    const std::nothrow_t&) noexcept {
  releaseStorage(storage);
}

// Releases failed-construction nonthrowing aligned array storage.
void operator delete[](
    void* storage,
    std::align_val_t,
    const std::nothrow_t&) noexcept {
  releaseStorage(storage);
}
