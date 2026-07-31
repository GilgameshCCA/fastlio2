#ifndef FAST_LIO_CORE_RESULT_POOL_TEST_ACCESS_HPP
#define FAST_LIO_CORE_RESULT_POOL_TEST_ACCESS_HPP

#include <array>
#include <cstddef>
#include <cstdint>

#include "result_pool.hpp"

namespace fast_lio {
namespace core {
namespace testing {

/**
 * Read-only fixed-pool observations available only from the source tree.
 */
struct ResultPoolTestSnapshot {
  // Strict constructed and currently available slot counts.
  std::size_t slot_count = 0;
  std::size_t available_slot_count = 0;
  // Minimum and maximum capacity for each of the five product storages.
  std::array<std::size_t, 5> minimum_point_capacity{};
  std::array<std::size_t, 5> maximum_point_capacity{};
  // Minimum and maximum internal storage size after the latest operation.
  std::array<std::size_t, 5> minimum_point_storage_size{};
  std::array<std::size_t, 5> maximum_point_storage_size{};
  // Completed eligible result and per-product materialization counts.
  std::uint64_t materialized_result_count = 0;
  std::array<std::uint64_t, 5> materialized_product_count{};
  // Per-product direct-write and single-copy path counts.
  std::array<std::uint64_t, 5> direct_product_count{};
  std::array<std::uint64_t, 5> copied_product_count{};
};

/**
 * Test-only value inspection of the internal result-pool boundary.
 *
 * This header is not installed. It cannot mutate slots, manufacture leases,
 * resize point storage, or expose the control-block pointer.
 */
class ResultPoolTestAccess {
 public:
  // Copies fixed slot availability and point-storage capacity observations.
  static ResultPoolTestSnapshot snapshot(
      const detail::ResultPool& pool);

  // Returns process-local completed control-block destruction count.
  static std::uint64_t destructionCount() noexcept;
};

}  // namespace testing
}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_CORE_RESULT_POOL_TEST_ACCESS_HPP
