/**
 * Temporary phase-3 legacy mapping reference harness.
 *
 * main() accepts one output path and writes a locale-independent TSV oracle.
 * The included support/case modules call generated planning-baseline mapping
 * functions with only approved D3-10 and D3-12 stabilization.  The harness
 * does not subscribe, publish, mutate production source, enter CTest, or
 * define a reusable mapping API.  Task 1.5 deletes it.
 */

#include <omp.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <locale>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

#include "common_lib.h"
#include "ikd-Tree/ikd_Tree.h"
#include <pcl/filters/voxel_grid.h>
#include "use-ikfom.hpp"

#include "mapping_legacy_reference_support.inc"
#include "mapping_legacy_reference_tree_cases.inc"
#include "mapping_legacy_reference_measurement_cases.inc"

namespace {

// Writes every task-1.3 reference case in fixed logical order.
void writeReference(std::ostream& output) {
  output.imbue(std::locale::classic());
  output << std::scientific << std::setprecision(17);
  output << "meta\tplanning_baseline\t"
         << kPlanningBaseline << '\n';
  output << "meta\treference_openmp_threads\t1\n";
  output << "meta\tproduction_openmp_path\t"
         << "recorded_separately_per_index_semantics_preserved\n";
  output << "meta\tikdtree_internal_rebuild_thread\t"
         << "enabled_not_triggered\n";
  output << "meta\td3_10\ttwo_scratch_resizes_only\n";
  output << "meta\td3_11\tcurrent_covariance_option_b\n";
  output << "meta\td3_12\tstatic_root_sentinel_ownership_only\n";
  writeTransformCases(output);
  writeDownsamplingCases(output);
  writeTreeSequence(output);
  writeLocalMapCases(output);
  writeMeasurementModelCases(output);
  writeMeasurementUpdateCases(output);
  writeIncrementalCases(output);
}

}  // namespace

// Generates one deterministic reference snapshot at the requested path.
int main(int argc, char** argv) {
  try {
    if (argc != 2) {
      throw std::invalid_argument(
          "usage: mapping_legacy_reference OUTPUT_PATH");
    }
    omp_set_dynamic(0);
    omp_set_num_threads(1);
    std::ofstream output(argv[1], std::ios::binary | std::ios::trunc);
    if (!output) {
      throw std::runtime_error("cannot open reference output");
    }
    writeReference(output);
    output.close();
    if (!output) {
      throw std::runtime_error("failed to write reference output");
    }
    std::cout << "mapping legacy reference generated: "
              << argv[1] << '\n';
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "mapping legacy reference failed: "
              << error.what() << '\n';
    return 1;
  }
}
