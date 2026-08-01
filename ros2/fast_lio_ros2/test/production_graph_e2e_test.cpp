#include "production_graph_e2e_support.hpp"

#include <gtest/gtest.h>

#include <filesystem>

namespace {

using fast_lio::ros2::test::expectInstalledRunMatchesReference;
using fast_lio::ros2::test::runInstalledProductionGraph;

// Verifies the installed executable through DDS and the public Phase-4 core.
TEST(ProductionGraphE2eTest, PublishesReferenceEquivalentFrozenOutputs) {
  const auto evidence = runInstalledProductionGraph(
      std::filesystem::path(FAST_LIO_ROS2_TEST_NODE_EXECUTABLE),
      std::filesystem::path(FAST_LIO_ROS2_TEST_CONFIG_PATH));

  EXPECT_TRUE(evidence.graph_verified);
  EXPECT_TRUE(evidence.parameters_verified);
  EXPECT_TRUE(evidence.runtime_update_rejected);
  EXPECT_TRUE(evidence.lidar_dds_loss_unknown_logged);
  EXPECT_TRUE(evidence.imu_dds_loss_unknown_logged);
  EXPECT_TRUE(evidence.input_rejection_logged);
  EXPECT_EQ(evidence.effective_cloud_count, 0U);
  EXPECT_EQ(evidence.laser_map_count, 0U);
  EXPECT_EQ(evidence.path_count, 0U);
  EXPECT_EQ(evidence.child_exit_code, 0);
  expectInstalledRunMatchesReference(evidence);
}

}  // namespace
