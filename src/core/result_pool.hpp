#ifndef FAST_LIO_CORE_RESULT_POOL_HPP
#define FAST_LIO_CORE_RESULT_POOL_HPP

#include <memory>

#include "fast_lio/core/fast_lio_config.hpp"
#include "fast_lio/core/fast_lio_result.hpp"
#include "mapping_engine.hpp"

namespace fast_lio {
namespace core {
namespace testing {
class ResultPoolTestAccess;
}  // namespace testing
namespace detail {

/**
 * Fixed asynchronous result storage owned by one started FastLioCore.
 *
 * Contract:
 * - Construction allocates exactly Q+2 slots and reserves 80000 points for
 *   each requested product in every slot.
 * - tryAcquire() never waits for a slot and never expands storage.
 * - A returned move-only lease keeps the shared control block alive and
 *   returns its sole slot on destruction, including after this owner dies.
 *
 * This source-tree-only module exposes no mutable storage to installed
 * consumers. Mapping materialization must use the pool's internal writer
 * boundary added by its owning runtime, never a public mutable point view.
 */
class ResultPool {
 public:
  // Allocates the validated strict slot set and selected point storage.
  explicit ResultPool(const FastLioCoreConfig& config);

  // Releases the core owner's control-block reference.
  ~ResultPool();

  // Pool ownership cannot be copied or moved after leases may exist.
  ResultPool(const ResultPool&) = delete;
  ResultPool& operator=(const ResultPool&) = delete;
  ResultPool(ResultPool&&) = delete;
  ResultPool& operator=(ResultPool&&) = delete;

  // Returns one fixed slot lease, or an empty lease when all slots are held.
  FrameResultLease tryAcquire();

  // Prepares optional full-cloud direct destinations in one owned slot.
  MappingOutputRequest mappingOutputRequest(
      FrameResultLease& lease);

  // Copies small values and non-direct products after successful map commit.
  void materialize(
      FrameResultLease& lease,
      std::uint64_t session_id,
      double preprocessing_seconds,
      const MappingResult& mapping_result);

 private:
  std::shared_ptr<ResultPoolControlBlock> control_;

  friend class testing::ResultPoolTestAccess;
};

}  // namespace detail
}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_CORE_RESULT_POOL_HPP
