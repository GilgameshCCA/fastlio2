#include "ros1_frontend_combination_test.hpp"
#include "ros1_frontend_coordinator_test.hpp"

#include <exception>
#include <iostream>

// Runs the focused and deterministic ROS/core production-seam contracts.
int main() {
  try {
    runRos1FrontendCoordinatorTests();
    runRos1FrontendCombinationTests();
    std::cout << "ROS 1 frontend pipeline build contract passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "ROS 1 frontend pipeline build contract failed: "
              << error.what() << '\n';
    return 1;
  }
}
