#ifndef FAST_LIO_TEST_PHASE6_ALLOCATION_COUNTER_HPP
#define FAST_LIO_TEST_PHASE6_ALLOCATION_COUNTER_HPP

#include <cstddef>
#include <cstdint>

namespace fast_lio {
namespace phase6_test {

/**
 * Test-binary-only scoped allocation counter.
 *
 * Contract:
 * - Exactly one generation may be active in a process.
 * - The creating thread is registered automatically. Other threads contribute
 *   only after registerCurrentThread() accepts the active generation token.
 * - The counter observes global C++ new/delete calls in the test executable;
 *   it is never linked into a production library or installed target.
 *
 * Example:
 *   ScopedAllocationCounter counter;
 *   run_hot_path();
 *   const AllocationSnapshot result = counter.stop();
 *
 * The count does not represent malloc calls hidden behind non-C++ allocators,
 * third-party processes, or threads that were deliberately not registered.
 */

// Immutable counts observed for one completed or active generation.
struct AllocationSnapshot {
  std::uint64_t generation = 0;
  std::uint64_t registered_threads = 0;
  std::uint64_t allocations = 0;
  std::uint64_t unregistered_allocations = 0;
  std::uint64_t deallocations = 0;
  std::uint64_t allocated_bytes = 0;
};

// Owns one active generation and closes it on destruction if still active.
class ScopedAllocationCounter {
 public:
  // Starts a new generation and registers the constructing thread.
  ScopedAllocationCounter();
  // Stops this generation without throwing when the scope exits early.
  ~ScopedAllocationCounter();

  ScopedAllocationCounter(const ScopedAllocationCounter&) = delete;
  ScopedAllocationCounter& operator=(const ScopedAllocationCounter&) = delete;

  // Returns the token required to register another participating thread.
  std::uint64_t generation() const noexcept;
  // Registers the calling thread only if this generation is still active.
  bool registerCurrentThread() const noexcept;
  // Returns current values without stopping the generation.
  AllocationSnapshot snapshot() const noexcept;
  // Stops the generation once and returns its final values.
  AllocationSnapshot stop() noexcept;

 private:
  std::uint64_t generation_ = 0;
  bool active_ = false;
};

}  // namespace phase6_test
}  // namespace fast_lio

#endif  // FAST_LIO_TEST_PHASE6_ALLOCATION_COUNTER_HPP
