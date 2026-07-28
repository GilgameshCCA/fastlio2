#include "ros1/runtime_paths.hpp"

#include <boost/filesystem.hpp>

#include <cstdlib>
#include <stdexcept>

namespace fast_lio {
namespace ros1 {
namespace {

// Creates one directory tree and rejects an existing non-directory path.
void prepareDirectory(const boost::filesystem::path& path) {
  boost::system::error_code error;
  boost::filesystem::create_directories(path, error);
  if (!error && boost::filesystem::is_directory(path, error)) {
    return;
  }
  throw std::runtime_error(
      "Cannot create FAST-LIO output directory '" + path.string() +
      "': " +
      (error ? error.message() : "path is not a directory"));
}

}  // namespace

RuntimePaths::RuntimePaths(const std::string& configured_directory) {
  namespace fs = boost::filesystem;

  fs::path root(configured_directory);
  boost::system::error_code error;
  if (root.empty()) {
    const char* ros_home = std::getenv("ROS_HOME");
    if (ros_home != nullptr && ros_home[0] != '\0') {
      root = fs::path(ros_home) / "fast_lio";
    } else {
      root = fs::current_path(error);
      if (error) {
        throw std::runtime_error(
            "Cannot resolve the FAST-LIO output directory: " +
            error.message());
      }
      root /= "fast_lio";
    }
  }

  root = fs::absolute(root, error);
  if (error) {
    throw std::runtime_error(
        "Cannot resolve FAST-LIO output directory '" +
        configured_directory + "': " + error.message());
  }

  const fs::path log = root / "Log";
  const fs::path pcd = root / "PCD";
  prepareDirectory(log);
  prepareDirectory(pcd);
  root_directory_ = root.string();
  log_directory_ = log.string();
  pcd_directory_ = pcd.string();
}

const std::string& RuntimePaths::rootDirectory() const {
  return root_directory_;
}

std::string RuntimePaths::logFile(const std::string& file_name) const {
  return (boost::filesystem::path(log_directory_) / file_name).string();
}

std::string RuntimePaths::pcdFile(const std::string& file_name) const {
  return (boost::filesystem::path(pcd_directory_) / file_name).string();
}

}  // namespace ros1
}  // namespace fast_lio
