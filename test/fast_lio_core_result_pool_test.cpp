#include "fast_lio_core_lifecycle_test_support.hpp"
#include "result_pool.hpp"
#include "result_pool_test_access.hpp"

#include <array>
#include <iostream>
#include <set>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

void verifyFastLioCorePoolStartup();
void verifyFastLioCoreLeaseOutlivesCore();
void verifyFastLioResultMaterialization();
void verifyFastLioCoreResultMaterialization();
void verifyFastLioCoreBackpressure();
void verifyFastLioCoreResultCallbackFaults();
void verifyFastLioCoreResultPoolLongRun();

namespace {

using namespace fast_lio::core;
using namespace fast_lio::core::detail;
using namespace fast_lio::core::test;
using namespace fast_lio::core::testing;

static_assert(std::is_move_constructible_v<FrameResultLease>);
static_assert(std::is_move_assignable_v<FrameResultLease>);
static_assert(!std::is_copy_constructible_v<FrameResultLease>);
static_assert(!std::is_copy_assignable_v<FrameResultLease>);
static_assert(std::is_same_v<
              decltype(std::declval<const FrameResultLease&>().get()),
              const FrameResult*>);

// Verifies strict Q+2 capacity, selected storage, and move-only slot return.
void verifyFixedCapacityAndMoveReturn() {
  FastLioCoreConfig config = makeValidCoreConfig();
  config.result_queue_capacity = 2;
  config.outputs.undistorted_lidar = true;
  config.outputs.downsampled_world = true;
  ResultPool pool(config);

  const ResultPoolTestSnapshot initial =
      ResultPoolTestAccess::snapshot(pool);
  require(
      initial.slot_count == 4 &&
          initial.available_slot_count == 4,
      "result pool did not allocate exactly Q+2 slots");
  require(
      initial.minimum_point_capacity[0] >=
              kMaximumMappingSourcePoints &&
          initial.minimum_point_capacity[3] >=
              kMaximumMappingSourcePoints &&
          initial.maximum_point_capacity[1] == 0 &&
          initial.maximum_point_capacity[2] == 0 &&
          initial.maximum_point_capacity[4] == 0,
      "result pool reserved disabled or omitted enabled products");

  std::vector<FrameResultLease> leases;
  std::set<const FrameResult*> addresses;
  for (std::size_t index = 0; index < 4; ++index) {
    leases.push_back(pool.tryAcquire());
    require(
        static_cast<bool>(leases.back()),
        "fixed result slot was unavailable");
    addresses.insert(leases.back().get());
  }
  require(
      addresses.size() == 4 && !pool.tryAcquire(),
      "result pool expanded beyond Q+2");

  FrameResultLease moved = std::move(leases[1]);
  const std::set<const FrameResult*> released_addresses{
      moved.get(), leases[3].get()};
  require(
      moved && !leases[1],
      "result lease move did not transfer sole ownership");
  leases[3] = {};
  moved = {};
  require(
      ResultPoolTestAccess::snapshot(pool).available_slot_count == 2,
      "moved and direct lease release did not return two slots");

  FrameResultLease first_reuse = pool.tryAcquire();
  FrameResultLease second_reuse = pool.tryAcquire();
  require(
      first_reuse && second_reuse &&
          released_addresses.count(first_reuse.get()) == 1 &&
          released_addresses.count(second_reuse.get()) == 1 &&
          first_reuse.get() != second_reuse.get() &&
          !pool.tryAcquire(),
      "out-of-order release did not reuse only fixed slots");
}

// Verifies a lease keeps its control block alive after the pool owner dies.
void verifyLeaseOutlivesPoolOwner() {
  const std::uint64_t prior_destructions =
      ResultPoolTestAccess::destructionCount();
  FrameResultLease lease;
  {
    FastLioCoreConfig config = makeValidCoreConfig();
    config.result_queue_capacity = 1;
    ResultPool pool(config);
    lease = pool.tryAcquire();
    require(
        static_cast<bool>(lease),
        "outliving lease could not acquire a slot");
  }
  require(
      lease && lease.get() != nullptr &&
          ResultPoolTestAccess::destructionCount() ==
              prior_destructions,
      "pool control block died while a lease remained");
  lease = {};
  require(
      ResultPoolTestAccess::destructionCount() ==
          prior_destructions + 1,
      "last lease did not destroy its detached control block");
}

}  // namespace

// Runs the task-4.1 fixed-pool, ownership, and startup contract.
int main(int argc, char** argv) {
  try {
    if (argc == 2 &&
        std::string(argv[1]) == "--case=lease_outlives_core") {
      verifyLeaseOutlivesPoolOwner();
      verifyFastLioCoreLeaseOutlivesCore();
      std::cout << "FastLioCore result-pool lease contract passed\n";
      return 0;
    }
    require(argc == 1, "unknown result-pool test case");
    verifyFixedCapacityAndMoveReturn();
    verifyLeaseOutlivesPoolOwner();
    verifyFastLioCorePoolStartup();
    verifyFastLioResultMaterialization();
    verifyFastLioCoreResultMaterialization();
    verifyFastLioCoreBackpressure();
    verifyFastLioCoreResultCallbackFaults();
    verifyFastLioCoreResultPoolLongRun();
    std::cout << "FastLioCore result-pool contract passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "FastLioCore result-pool contract failed: "
              << error.what() << '\n';
    return 1;
  }
}
