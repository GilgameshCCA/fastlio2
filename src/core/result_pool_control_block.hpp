#ifndef FAST_LIO_CORE_RESULT_POOL_CONTROL_BLOCK_HPP
#define FAST_LIO_CORE_RESULT_POOL_CONTROL_BLOCK_HPP

#include <array>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <optional>
#include <vector>

#include "fast_lio/core/fast_lio_result.hpp"
#include "mapping_engine.hpp"

#ifdef FAST_LIO_CORE_TESTING
#include "result_pool_test_access.hpp"
#endif

namespace fast_lio {
namespace core {
namespace detail {

/**
 * One fixed result object and its independently selected point buffers.
 */
struct ResultSlot {
  FrameResult result;
  std::array<std::vector<PointCloudView::Point>, 5> points;
};

/**
 * Shared lifetime and synchronized free-list state retained by leases.
 *
 * ResultPool owns the initial reference; every checked-out lease retains one
 * reference. Only slot-local mapping writes occur outside the free-list lock,
 * and one lease is the exclusive owner of that slot.
 */
class ResultPoolControlBlock {
 public:
  // Allocates all slots and reserves only selected point-product buffers.
  ResultPoolControlBlock(
      std::size_t slot_count,
      const FastLioOutputSelection& outputs);

  // Records final destruction after both core ownership and leases are gone.
  ~ResultPoolControlBlock();

  // Removes one fixed free-list entry without waiting or allocating.
  std::optional<std::size_t> tryAcquire();

  // Clears one exclusively held slot and restores its free-list entry.
  void release(std::size_t slot) noexcept;

  // Returns the immutable result owned exclusively by one lease.
  const FrameResult* result(std::size_t slot) const noexcept;

  // Resizes direct full-cloud buffers within their preallocated capacities.
  MappingOutputRequest prepareMappingOutput(std::size_t slot);

  // Materializes one eligible mapping value into its exclusively held slot.
  void materialize(
      std::size_t slot,
      std::uint64_t session_id,
      double preprocessing_seconds,
      const MappingResult& mapping_result);

#ifdef FAST_LIO_CORE_TESTING
  // Copies only fixed capacity and availability observations for tests.
  testing::ResultPoolTestSnapshot snapshot() const;
#endif

 private:
  const std::array<bool, 5> selected_;
  mutable std::mutex mutex_;
  std::vector<ResultSlot> slots_;
  std::vector<std::size_t> free_slots_;
#ifdef FAST_LIO_CORE_TESTING
  std::uint64_t materialized_result_count_ = 0;
  std::array<std::uint64_t, 5>
      materialized_product_count_{};
  std::array<std::uint64_t, 5> direct_product_count_{};
  std::array<std::uint64_t, 5> copied_product_count_{};
#endif
};

}  // namespace detail
}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_CORE_RESULT_POOL_CONTROL_BLOCK_HPP
