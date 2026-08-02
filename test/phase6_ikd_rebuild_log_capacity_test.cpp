#include "mapping_math.hpp"

#include <ikd-Tree/ikd_Tree.h>

#include <cstddef>
#include <iostream>
#include <memory>

namespace {

using Point = fast_lio::core::mapping::Point;
using Tree = KD_TREE<Point>;

constexpr std::size_t kTestLogCapacity = 8U;

// Stops the red test with one stable diagnostic when a contract is absent.
void require(const bool condition, const char* message) {
  if (!condition) {
    throw message;
  }
}

// Exercises the manifest's small test capacity plus one operation.
void verifyClosedCapacity() {
  auto logger = std::make_unique<Tree::MANUAL_Q>();
  logger->clear();
  const Tree::Operation_Logger_Type operation{};
  for (std::size_t index = 0; index <= kTestLogCapacity; ++index) {
    logger->push(operation);
  }
  std::cout << "test_capacity=" << kTestLogCapacity
            << " observed_size=" << logger->size()
            << " legacy_storage_capacity=" << Q_LEN << '\n';
  require(
      logger->size() <= static_cast<int>(kTestLogCapacity),
      "rebuild log accepted an operation beyond the test capacity");
}

}  // namespace

// Proves the legacy queue has neither the frozen capacity nor a closed full result.
int main() {
  try {
    verifyClosedCapacity();
  } catch (const char* message) {
    std::cerr << "phase6_ikd_rebuild_log_capacity_test: " << message << '\n';
    return 1;
  }
  return 0;
}
