#include "local_map.hpp"

#include <atomic>
#include <thread>

/**
 * Minimal target used only to test whether the host TSan runtime can start.
 *
 * Task 3.4 extends the target with ikd-Tree lifecycle stress. It is excluded
 * from normal builds and CTest because task 0.2 proved this host exits before
 * user code with "unexpected memory mapping". Passing this probe would show
 * runtime feasibility only, not mapping data-race freedom.
 */

// Runs one local-map lifecycle path and records successful completion.
void runProbe(std::atomic<bool>& completed) {
  fast_lio::core::mapping::PointVector points(6);
  for (std::size_t index = 0; index < points.size(); ++index) {
    points[index].x = static_cast<float>(index);
  }
  fast_lio::core::LocalMap map(0.5, 1000.0, 100.0);
  map.updateFieldOfView({0.0, 0.0, 0.0});
  completed.store(
      map.initialize(points) ==
      fast_lio::core::LocalMapInitializationStatus::kInitialized);
}

// Starts and joins the smallest threaded mapping-boundary feasibility probe.
int main() {
  std::atomic<bool> completed{false};
  std::thread worker(runProbe, std::ref(completed));
  worker.join();
  return completed.load() ? 0 : 1;
}
