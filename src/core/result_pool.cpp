#include "result_pool.hpp"

#include "result_pool_control_block.hpp"

#include <algorithm>
#include <array>
#ifdef FAST_LIO_CORE_TESTING
#include <atomic>
#endif
#include <limits>
#include <optional>
#include <stdexcept>
#include <utility>

namespace fast_lio {
namespace core {
namespace detail {
namespace {

constexpr std::size_t kNoResultSlot =
    std::numeric_limits<std::size_t>::max();
#ifdef FAST_LIO_CORE_TESTING
std::atomic<std::uint64_t> result_pool_destructions{0};
#endif

// Returns the five public product-selection values in storage order.
std::array<bool, 5> selectedProducts(
    const FastLioOutputSelection& outputs) noexcept {
  return {
      outputs.undistorted_lidar,
      outputs.downsampled_lidar,
      outputs.undistorted_world,
      outputs.downsampled_world,
      outputs.undistorted_imu_body};
}

}  // namespace

// Allocates all slots and reserves only selected point-product buffers.
ResultPoolControlBlock::ResultPoolControlBlock(
    std::size_t slot_count,
    const FastLioOutputSelection& outputs)
    : selected_(selectedProducts(outputs)),
      slots_(slot_count) {
  free_slots_.reserve(slot_count);
  for (std::size_t slot = 0; slot < slot_count; ++slot) {
    free_slots_.push_back(slot_count - slot - 1);
    for (std::size_t product = 0;
         product < selected_.size();
         ++product) {
      if (selected_[product]) {
        slots_[slot].points[product].reserve(
            kMaximumMappingSourcePoints);
      }
    }
  }
}

// Records final destruction after both core ownership and leases are gone.
ResultPoolControlBlock::~ResultPoolControlBlock() {
#ifdef FAST_LIO_CORE_TESTING
  ++result_pool_destructions;
#endif
}

// Removes one fixed free-list entry without waiting or allocating.
std::optional<std::size_t>
ResultPoolControlBlock::tryAcquire() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (free_slots_.empty()) {
    return std::nullopt;
  }
  const std::size_t slot = free_slots_.back();
  free_slots_.pop_back();
  return slot;
}

// Clears one exclusively held slot and restores its free-list entry.
void ResultPoolControlBlock::release(
    std::size_t slot) noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  slots_[slot].result = {};
  for (std::size_t product = 0;
       product < slots_[slot].points.size();
       ++product) {
    if (product != 2 && product != 4) {
      slots_[slot].points[product].clear();
    }
  }
  free_slots_.push_back(slot);
}

// Returns the immutable result owned exclusively by one lease.
const FrameResult* ResultPoolControlBlock::result(
    std::size_t slot) const noexcept {
  return &slots_[slot].result;
}

#ifdef FAST_LIO_CORE_TESTING
// Copies only fixed capacity and availability observations for tests.
testing::ResultPoolTestSnapshot
ResultPoolControlBlock::snapshot() const {
  std::lock_guard<std::mutex> lock(mutex_);
  testing::ResultPoolTestSnapshot result;
  result.slot_count = slots_.size();
  result.available_slot_count = free_slots_.size();
  result.minimum_point_capacity.fill(
      std::numeric_limits<std::size_t>::max());
  result.minimum_point_storage_size.fill(
      std::numeric_limits<std::size_t>::max());
  for (const ResultSlot& slot : slots_) {
    for (std::size_t product = 0;
         product < slot.points.size();
         ++product) {
      result.minimum_point_capacity[product] = std::min(
          result.minimum_point_capacity[product],
          slot.points[product].capacity());
      result.maximum_point_capacity[product] = std::max(
          result.maximum_point_capacity[product],
          slot.points[product].capacity());
      result.minimum_point_storage_size[product] = std::min(
          result.minimum_point_storage_size[product],
          slot.points[product].size());
      result.maximum_point_storage_size[product] = std::max(
          result.maximum_point_storage_size[product],
          slot.points[product].size());
    }
  }
  if (slots_.empty()) {
    result.minimum_point_capacity.fill(0);
    result.minimum_point_storage_size.fill(0);
  }
  result.materialized_result_count =
      materialized_result_count_;
  result.materialized_product_count =
      materialized_product_count_;
  result.direct_product_count = direct_product_count_;
  result.copied_product_count = copied_product_count_;
  return result;
}
#endif

// Allocates the validated strict slot set and selected point storage.
ResultPool::ResultPool(const FastLioCoreConfig& config)
    : control_(std::make_shared<ResultPoolControlBlock>(
          config.result_queue_capacity + kResultPoolExtraSlots,
          config.outputs)) {}

// Releases the core owner's control-block reference.
ResultPool::~ResultPool() = default;

// Returns one fixed slot lease, or an empty lease when all slots are held.
FrameResultLease ResultPool::tryAcquire() {
  const std::optional<std::size_t> slot =
      control_->tryAcquire();
  if (!slot.has_value()) {
    return {};
  }
  FrameResultLease lease;
  lease.control_ = control_;
  lease.slot_ = *slot;
  return lease;
}

// Prepares optional full-cloud direct destinations in one owned slot.
MappingOutputRequest ResultPool::mappingOutputRequest(
    FrameResultLease& lease) {
  if (lease.control_.get() != control_.get()) {
    throw std::logic_error(
        "result lease does not belong to this pool");
  }
  return control_->prepareMappingOutput(lease.slot_);
}

// Copies small values and non-direct products after successful map commit.
void ResultPool::materialize(
    FrameResultLease& lease,
    std::uint64_t session_id,
    double preprocessing_seconds,
    const MappingResult& mapping_result) {
  if (lease.control_.get() != control_.get()) {
    throw std::logic_error(
        "result lease does not belong to this pool");
  }
  control_->materialize(
      lease.slot_,
      session_id,
      preprocessing_seconds,
      mapping_result);
}

}  // namespace detail

// Constructs an empty lease suitable for later move assignment.
FrameResultLease::FrameResultLease() noexcept = default;

// Returns an owned slot to its pool control block.
FrameResultLease::~FrameResultLease() {
  if (control_) {
    control_->release(slot_);
  }
}

// Transfers sole ownership from another lease.
FrameResultLease::FrameResultLease(
    FrameResultLease&& other) noexcept
    : control_(std::move(other.control_)),
      slot_(std::exchange(other.slot_, detail::kNoResultSlot)) {}

// Returns any current slot, then transfers sole ownership.
FrameResultLease& FrameResultLease::operator=(
    FrameResultLease&& other) noexcept {
  if (this == &other) {
    return *this;
  }
  if (control_) {
    control_->release(slot_);
  }
  control_ = std::move(other.control_);
  slot_ = std::exchange(other.slot_, detail::kNoResultSlot);
  return *this;
}

// Returns true exactly when this lease owns a result.
FrameResultLease::operator bool() const noexcept {
  return static_cast<bool>(control_);
}

// Returns the immutable result, or null for an empty lease.
const FrameResult* FrameResultLease::get() const noexcept {
  return control_ ? control_->result(slot_) : nullptr;
}

// Returns the immutable result; this lease must be nonempty.
const FrameResult& FrameResultLease::operator*() const noexcept {
  return *get();
}

// Returns immutable member access; this lease must be nonempty.
const FrameResult* FrameResultLease::operator->() const noexcept {
  return get();
}

#ifdef FAST_LIO_CORE_TESTING
namespace testing {

// Copies fixed slot availability and point-storage capacity observations.
ResultPoolTestSnapshot ResultPoolTestAccess::snapshot(
    const detail::ResultPool& pool) {
  return pool.control_->snapshot();
}

// Returns process-local completed control-block destruction count.
std::uint64_t ResultPoolTestAccess::destructionCount() noexcept {
  return detail::result_pool_destructions.load();
}

}  // namespace testing
#endif
}  // namespace core
}  // namespace fast_lio
