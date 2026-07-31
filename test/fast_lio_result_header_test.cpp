#include "fast_lio/core/fast_lio_result.hpp"

#include <type_traits>

static_assert(
    std::variant_size_v<fast_lio::core::ControlEvent> == 4,
    "the public control-event set must remain closed");
static_assert(
    std::is_move_constructible_v<fast_lio::core::FrameResultLease>);
static_assert(
    std::is_move_assignable_v<fast_lio::core::FrameResultLease>);
static_assert(
    !std::is_copy_constructible_v<fast_lio::core::FrameResultLease>);
static_assert(
    !std::is_copy_assignable_v<fast_lio::core::FrameResultLease>);
static_assert(std::is_same_v<
              decltype(fast_lio::core::PointCloudView::data),
              const fast_lio::core::PointCloudView::Point*>);

// Verifies default result views without constructing an owning lease.
bool verifyFastLioResultHeaderContract() {
  const fast_lio::core::PointCloudView view;
  return view.empty() && view.begin() == nullptr && view.end() == nullptr;
}
