#ifndef FAST_LIO_ROS1_RUNTIME_PATHS_HPP
#define FAST_LIO_ROS1_RUNTIME_PATHS_HPP

#include <string>

namespace fast_lio {
namespace ros1 {

/**
 * Immutable runtime-output paths for the ROS 1 node.
 *
 * Contract:
 * - A non-empty constructor argument is the output root.
 * - An empty argument resolves to $ROS_HOME/fast_lio, or <cwd>/fast_lio when
 *   ROS_HOME is unset.
 * - Construction creates Log and PCD below the absolute root and throws
 *   std::runtime_error if either directory cannot be prepared.
 * - logFile() and pcdFile() accept internal file names, not user-supplied
 *   paths containing parent traversal.
 *
 * Example:
 *   RuntimePaths paths("");
 *   const std::string matrix_log = paths.logFile("mat_pre.txt");
 *
 * This component owns no ROS or global state. Callers must pass the object or
 * a derived file path explicitly; other modules must not cache or mutate its
 * internal paths.
 */
class RuntimePaths {
 public:
  // Resolves the root and creates its Log and PCD subdirectories.
  explicit RuntimePaths(const std::string& configured_directory);

  // Returns the resolved absolute output root.
  const std::string& rootDirectory() const;

  // Returns a path below the prepared Log directory.
  std::string logFile(const std::string& file_name) const;

  // Returns a path below the prepared PCD directory.
  std::string pcdFile(const std::string& file_name) const;

 private:
  std::string root_directory_;
  std::string log_directory_;
  std::string pcd_directory_;
};

}  // namespace ros1
}  // namespace fast_lio

#endif  // FAST_LIO_ROS1_RUNTIME_PATHS_HPP
