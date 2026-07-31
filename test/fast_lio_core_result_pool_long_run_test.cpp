#include "fast_lio_core_lifecycle_test_support.hpp"
#include "fast_lio_core_test_access.hpp"
#include "result_pool.hpp"
#include "result_pool_test_access.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <iostream>
#include <memory>
#include <string>
#include <sys/resource.h>
#include <vector>

namespace {

using namespace fast_lio::core;
using namespace fast_lio::core::detail;
using namespace fast_lio::core::test;
using namespace fast_lio::core::testing;

constexpr std::size_t kLongRunResultCycles = 10002;
constexpr std::size_t kFreshCoreCycles = 32;
constexpr std::size_t kMaximumTestProductPoints = 31;

// Returns the process peak resident-set observation in Linux KiB.
std::uint64_t peakResidentSetKibibytes() {
  rusage usage{};
  require(
      getrusage(RUSAGE_SELF, &usage) == 0,
      "getrusage failed during result-pool long run");
  return static_cast<std::uint64_t>(usage.ru_maxrss);
}

// Returns one distinguishable point without allocating per result.
PointCloudView::Point makeLongRunPoint(
    std::size_t product,
    std::size_t point_index) {
  const float seed =
      static_cast<float>(product * 100 + point_index);
  PointCloudView::Point point;
  point.x = seed + 1.0F;
  point.y = seed + 2.0F;
  point.z = seed + 3.0F;
  point.intensity = seed + 4.0F;
  point.normal_x = seed + 5.0F;
  point.normal_y = seed + 6.0F;
  point.normal_z = seed + 7.0F;
  point.curvature = seed + 8.0F;
  return point;
}

// Builds reusable source storage for all five result products.
std::array<std::vector<PointCloudView::Point>, 5>
makeLongRunSources() {
  std::array<std::vector<PointCloudView::Point>, 5> sources;
  for (std::size_t product = 0; product < sources.size(); ++product) {
    sources[product].reserve(kMaximumTestProductPoints);
    for (std::size_t point = 0;
         point < kMaximumTestProductPoints;
         ++point) {
      sources[product].push_back(
          makeLongRunPoint(product, point));
    }
  }
  return sources;
}

// Returns a mapping view over caller-owned long-run source storage.
MappingPointCloudView makeLongRunView(
    const PointCloudView::Point* points,
    std::size_t size,
    std::size_t product,
    std::size_t cycle) {
  MappingPointCloudView view;
  view.data = points;
  view.size = size;
  view.metadata.sequence =
      static_cast<std::uint32_t>(cycle);
  view.metadata.stamp = cycle;
  view.metadata.frame_id =
      "long_run_" + std::to_string(product);
  view.metadata.width =
      static_cast<std::uint32_t>(size);
  view.metadata.height = 1;
  view.metadata.is_dense = true;
  return view;
}

// Creates one complete eligible mapping result using fixed source buffers.
MappingResult makeLongRunMappingResult(
    const std::array<std::vector<PointCloudView::Point>, 5>& sources,
    const MappingOutputRequest& request,
    std::size_t point_count,
    std::size_t cycle) {
  std::copy_n(
      sources[2].data(),
      point_count,
      request.undistorted_world_destination.data);
  std::copy_n(
      sources[4].data(),
      point_count,
      request.undistorted_imu_body_destination.data);

  MappingResult result;
  result.status = MappingProcessStatus::kUpdated;
  result.output_eligible = true;
  result.propagation = MappingPropagationProof{
      1,
      static_cast<double>(cycle),
      static_cast<double>(cycle) + 0.5,
      static_cast<double>(cycle) + 0.5};
  result.pre_update_state.emplace();
  result.post_update_state.emplace();
  result.undistorted_lidar = makeLongRunView(
      sources[0].data(), point_count, 0, cycle);
  result.downsampled_lidar = makeLongRunView(
      sources[1].data(), point_count, 1, cycle);
  result.undistorted_world = makeLongRunView(
      request.undistorted_world_destination.data,
      point_count,
      2,
      cycle);
  result.downsampled_world = makeLongRunView(
      sources[3].data(), point_count, 3, cycle);
  result.undistorted_imu_body = makeLongRunView(
      request.undistorted_imu_body_destination.data,
      point_count,
      4,
      cycle);
  return result;
}

// Verifies fixed capacity through 10002 materialize/release cycles.
void verifyLongRunCapacityAndRelease() {
  FastLioCoreConfig config = makeValidCoreConfig();
  config.outputs = {true, true, true, true, true};
  ResultPool pool(config);
  const ResultPoolTestSnapshot initial =
      ResultPoolTestAccess::snapshot(pool);
  const auto sources = makeLongRunSources();
  const std::uint64_t rss_before =
      peakResidentSetKibibytes();
  std::uint64_t rss_after_warmup = 0;
  std::size_t maximum_result_point_count = 0;
  std::uint64_t acquisition_failures = 0;

  std::size_t cycle = 0;
  std::size_t batch = 0;
  while (cycle < kLongRunResultCycles) {
    std::vector<FrameResultLease> leases;
    leases.reserve(initial.slot_count);
    for (std::size_t slot = 0;
         slot < initial.slot_count;
         ++slot, ++cycle) {
      FrameResultLease lease = pool.tryAcquire();
      require(
          static_cast<bool>(lease),
          "fixed slot unavailable during long run");
      MappingOutputRequest request =
          pool.mappingOutputRequest(lease);
      const std::size_t point_count =
          cycle % kMaximumTestProductPoints + 1;
      const MappingResult mapping = makeLongRunMappingResult(
          sources, request, point_count, cycle);
      pool.materialize(lease, 1, 0.0, mapping);
      require(
          lease->undistorted_lidar.size == point_count &&
              lease->downsampled_lidar.size == point_count &&
              lease->undistorted_world.size == point_count &&
              lease->downsampled_world.size == point_count &&
              lease->undistorted_imu_body.size == point_count,
          "materialized long-run point size differs");
      maximum_result_point_count = std::max(
          maximum_result_point_count, point_count);
      leases.push_back(std::move(lease));
    }

    require(
        !pool.tryAcquire(),
        "fully held long-run pool expanded");
    ++acquisition_failures;
    const std::size_t offset = batch % leases.size();
    for (std::size_t index = 0; index < leases.size(); ++index) {
      leases[(index * 5 + offset) % leases.size()] = {};
    }
    const ResultPoolTestSnapshot released =
        ResultPoolTestAccess::snapshot(pool);
    require(
        released.available_slot_count == released.slot_count &&
            released.minimum_point_capacity ==
                initial.minimum_point_capacity &&
            released.maximum_point_capacity ==
                initial.maximum_point_capacity &&
            released.minimum_point_storage_size[0] == 0 &&
            released.minimum_point_storage_size[1] == 0 &&
            released.minimum_point_storage_size[2] ==
                kMaximumMappingSourcePoints &&
            released.minimum_point_storage_size[3] == 0 &&
            released.minimum_point_storage_size[4] ==
                kMaximumMappingSourcePoints &&
            released.minimum_point_storage_size ==
                released.maximum_point_storage_size,
        "long-run release changed capacity or direct-buffer warm state");
    if (batch == 0) {
      rss_after_warmup = peakResidentSetKibibytes();
    }
    ++batch;
  }

  const ResultPoolTestSnapshot final =
      ResultPoolTestAccess::snapshot(pool);
  require(
      cycle == kLongRunResultCycles &&
          maximum_result_point_count ==
              kMaximumTestProductPoints &&
          acquisition_failures ==
              kLongRunResultCycles / initial.slot_count &&
          final.materialized_result_count ==
              kLongRunResultCycles,
      "long-run result, high-water, or exhaustion count differs");
  for (std::size_t product = 0; product < 5; ++product) {
    require(
        final.materialized_product_count[product] ==
                kLongRunResultCycles &&
            final.direct_product_count[product] ==
                ((product == 2 || product == 4)
                     ? kLongRunResultCycles
                     : 0) &&
            final.copied_product_count[product] ==
                ((product == 2 || product == 4)
                     ? 0
                     : kLongRunResultCycles),
        "long-run product path count differs");
  }

  std::cout
      << "result-pool long-run cycles=" << cycle
      << " slots=" << final.slot_count
      << " point_high_water=" << maximum_result_point_count
      << " point_capacity=" << final.minimum_point_capacity[0]
      << " direct_storage_size="
      << final.minimum_point_storage_size[2]
      << " acquisition_failures=" << acquisition_failures
      << " rss_before_kib=" << rss_before
      << " rss_after_warmup_kib=" << rss_after_warmup
      << " rss_after_cycles_kib="
      << peakResidentSetKibibytes() << '\n';
}

// Verifies fresh one-shot cores release pools after outliving leases.
void verifyFreshCoreOutlivingLeases() {
  resetCoreTestHooks();
  const std::uint64_t initial_destructions =
      ResultPoolTestAccess::destructionCount();
  for (std::size_t cycle = 0;
       cycle < kFreshCoreCycles;
       ++cycle) {
    FrameResultLease lease;
    const std::uint64_t before =
        ResultPoolTestAccess::destructionCount();
    {
      auto core =
          std::make_unique<FastLioCore>(makeValidCoreConfig());
      registerRequiredCallbacks(
          *core, [](const ControlEvent&) {});
      require(
          core->start().status == StartStatus::kSuccess,
          "fresh long-run core did not start");
      lease = FastLioCoreTestAccess::acquireResultLease(*core);
      require(
          static_cast<bool>(lease),
          "fresh long-run core did not issue a lease");
      if (cycle % 2 == 0) {
        lease = {};
      }
      core->stop();
      require(
          ResultPoolTestAccess::destructionCount() ==
              before + (cycle % 2 == 0 ? 1 : 0),
          "fresh core pool lifetime differed at stop");
    }
    if (cycle % 2 != 0) {
      require(
          lease && ResultPoolTestAccess::destructionCount() == before,
          "outliving lease did not retain its fresh pool");
      lease = {};
      require(
          ResultPoolTestAccess::destructionCount() == before + 1,
          "outliving lease did not release its fresh pool");
    }
  }
  require(
      ResultPoolTestAccess::destructionCount() ==
          initial_destructions + kFreshCoreCycles,
      "fresh core cycle leaked a result-pool control block");
}

}  // namespace

// Runs fixed-capacity result cycles and fresh-core lease lifetime checks.
void verifyFastLioCoreResultPoolLongRun() {
  verifyLongRunCapacityAndRelease();
  verifyFreshCoreOutlivingLeases();
}
