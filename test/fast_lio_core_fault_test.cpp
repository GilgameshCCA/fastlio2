#include <exception>
#include <iostream>

void verifyFastLioCoreMappingFaults();
void verifyFastLioCoreEventFaults();

// Runs the complete task-3.4 terminal-fault contract.
int main() {
  try {
    verifyFastLioCoreMappingFaults();
    verifyFastLioCoreEventFaults();
    std::cout << "FastLioCore terminal-fault contract passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "FastLioCore terminal-fault contract failed: "
              << error.what() << '\n';
    return 1;
  }
}
