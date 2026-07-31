#include "fast_lio_core_lifecycle_test_support.hpp"

#include <exception>
#include <iostream>

void verifyFastLioCoreBasicLifecycle();
void verifyFastLioCoreStartupTransactions();
void verifyFastLioCoreStopCrossings();

// Runs the phase-4 lifecycle and single-worker contract tests.
int main() {
  try {
    verifyFastLioCoreBasicLifecycle();
    verifyFastLioCoreStartupTransactions();
    verifyFastLioCoreStopCrossings();
    std::cout << "FastLioCore lifecycle contract passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "FastLioCore lifecycle contract failed: "
              << error.what() << '\n';
    return 1;
  }
}
