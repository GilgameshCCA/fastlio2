#include "phase6_allocation_counter.hpp"

#include <atomic>
#include <cstddef>
#include <iostream>
#include <new>
#include <thread>

#include <omp.h>

namespace {

using fast_lio::phase6_test::AllocationSnapshot;
using fast_lio::phase6_test::ScopedAllocationCounter;

// Forces the C++17 aligned allocation overloads in the standalone probe.
struct alignas(64) AlignedValue {
  int value = 0;
};

// Keeps one allocated pointer visible so the compiler cannot remove the call.
__attribute__((noinline)) void consumePointer(int* pointer) {
  std::atomic_signal_fence(std::memory_order_seq_cst);
  *pointer += 1;
  std::atomic_signal_fence(std::memory_order_seq_cst);
}

// Throws one stable test failure without allocating inside active windows.
void require(const bool condition, const char* message) {
  if (!condition) {
    throw message;
  }
}

// Verifies one registered-thread scalar allocation and release are observed.
void verifyRegisteredThread() {
  ScopedAllocationCounter counter;
  int* value = new int(7);
  consumePointer(value);
  delete value;
  const AllocationSnapshot result = counter.stop();
  require(result.registered_threads == 1, "main thread registration mismatch");
  require(result.allocations == 1, "registered allocation count mismatch");
  require(result.deallocations == 1, "registered deallocation count mismatch");
  require(result.allocated_bytes >= sizeof(int), "allocated bytes missing");
}

// Verifies the nonthrowing aligned C++17 allocation form is not omitted.
void verifyAlignedNothrowAllocation() {
  ScopedAllocationCounter counter;
  AlignedValue* value = new (std::nothrow) AlignedValue;
  require(value != nullptr, "aligned nothrow allocation failed");
  consumePointer(&value->value);
  delete value;
  const AllocationSnapshot result = counter.stop();
  require(result.allocations == 1,
          "aligned nothrow allocation count mismatch");
  require(result.deallocations == 1,
          "aligned nothrow deallocation count mismatch");
  require(result.allocated_bytes >= sizeof(AlignedValue),
          "aligned nothrow allocated bytes missing");
}

// Verifies an unregistered background thread is outside the scoped evidence.
void verifyUnregisteredThread() {
  std::atomic<bool> begin{false};
  std::atomic<bool> done{false};
  std::thread worker([&begin, &done]() {
    while (!begin.load(std::memory_order_acquire)) {
      std::this_thread::yield();
    }
    int* value = new int(11);
    consumePointer(value);
    delete value;
    done.store(true, std::memory_order_release);
  });
  ScopedAllocationCounter counter;
  begin.store(true, std::memory_order_release);
  while (!done.load(std::memory_order_acquire)) {
    std::this_thread::yield();
  }
  const AllocationSnapshot result = counter.stop();
  worker.join();
  require(result.allocations == 0, "unregistered thread was counted");
  require(result.unregistered_allocations == 1,
          "unregistered allocation evidence missing");
  require(result.deallocations == 0, "unregistered deallocation was counted");
}

// Verifies an explicitly registered worker contributes to the same generation.
void verifyRegisteredWorker() {
  std::atomic<bool> begin{false};
  std::atomic<bool> done{false};
  std::atomic<const ScopedAllocationCounter*> active{nullptr};
  std::thread worker([&]() {
    while (!begin.load(std::memory_order_acquire)) {
      std::this_thread::yield();
    }
    require(active.load(std::memory_order_acquire)->registerCurrentThread(),
            "worker registration failed");
    int* value = new int(13);
    consumePointer(value);
    delete value;
    done.store(true, std::memory_order_release);
  });
  ScopedAllocationCounter counter;
  active.store(&counter, std::memory_order_release);
  begin.store(true, std::memory_order_release);
  while (!done.load(std::memory_order_acquire)) {
    std::this_thread::yield();
  }
  const AllocationSnapshot result = counter.stop();
  worker.join();
  require(result.allocations == 1, "registered worker allocation mismatch");
  require(result.unregistered_allocations == 0,
          "registered worker remained unregistered");
  require(result.deallocations >= 1, "registered worker deallocation missing");
}

// Verifies every OpenMP worker can join one explicit generation token.
void verifyRegisteredOpenMpTeam() {
  std::atomic<int> registered{0};
  std::atomic<int> team_size{0};
  ScopedAllocationCounter counter;
#pragma omp parallel num_threads(3)
  {
    if (counter.registerCurrentThread()) {
      registered.fetch_add(1, std::memory_order_relaxed);
      int* value = new int(17 + omp_get_thread_num());
      consumePointer(value);
      delete value;
    }
#pragma omp single
    team_size.store(omp_get_num_threads(), std::memory_order_relaxed);
  }
  const AllocationSnapshot result = counter.stop();
  require(registered.load(std::memory_order_relaxed) ==
              team_size.load(std::memory_order_relaxed),
          "not every OpenMP worker registered");
  require(result.registered_threads ==
              static_cast<std::uint64_t>(team_size.load(std::memory_order_relaxed)),
          "registered OpenMP thread count mismatch");
  require(result.unregistered_allocations == 0,
          "OpenMP allocation came from an unregistered worker");
  require(result.allocations >=
              static_cast<std::uint64_t>(team_size.load(std::memory_order_relaxed)),
          "registered OpenMP allocations missing");
}

}  // namespace

// Runs the standalone test-only counter contract without a production link.
int main() {
  try {
    verifyRegisteredThread();
    verifyAlignedNothrowAllocation();
    verifyUnregisteredThread();
    verifyRegisteredWorker();
    verifyRegisteredOpenMpTeam();
  } catch (const char* message) {
    std::cerr << "phase6_allocation_counter_test: " << message << '\n';
    return 1;
  }
  std::cout << "phase6 allocation counter: ok\n";
  return 0;
}
