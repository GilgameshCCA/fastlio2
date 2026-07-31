#include <exception>
#include <iostream>

void verifyFastLioCoreNumericIntegration();

// Runs the Phase-4 fixed-input asynchronous composition checks.
int main() {
  try {
    verifyFastLioCoreNumericIntegration();
    std::cout
        << "FastLioCore numerical integration contract passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr
        << "FastLioCore numerical integration contract failed: "
        << error.what() << '\n';
    return 1;
  }
}
