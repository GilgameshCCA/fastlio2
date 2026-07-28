#include "ros1/runtime_paths.hpp"

#include <boost/filesystem.hpp>

#include <cstdlib>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {

namespace fs = boost::filesystem;
using fast_lio::ros1::RuntimePaths;

// Stops the test immediately when a runtime-path contract is violated.
void require(bool condition, const std::string& message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

// Owns one unique temporary directory and removes only that directory.
class TemporaryDirectory {
 public:
  // Creates a unique directory below the platform temporary directory.
  TemporaryDirectory()
      : path_(fs::temp_directory_path() /
              fs::unique_path("fast_lio-runtime-paths-%%%%-%%%%")) {
    fs::create_directories(path_);
  }

  // Removes the directory created by this object without throwing.
  ~TemporaryDirectory() {
    boost::system::error_code error;
    fs::remove_all(path_, error);
  }

  // Returns the owned temporary directory.
  const fs::path& path() const {
    return path_;
  }

 private:
  fs::path path_;
};

// Temporarily sets or unsets ROS_HOME and restores its original value.
class ScopedRosHome {
 public:
  // Saves the current value, then applies the requested test value.
  explicit ScopedRosHome(const char* value) {
    const char* original = std::getenv("ROS_HOME");
    had_original_ = original != nullptr;
    if (had_original_) {
      original_ = original;
    }
    if (value == nullptr) {
      unsetenv("ROS_HOME");
    } else {
      setenv("ROS_HOME", value, 1);
    }
  }

  // Restores ROS_HOME to the state observed by the constructor.
  ~ScopedRosHome() {
    if (had_original_) {
      setenv("ROS_HOME", original_.c_str(), 1);
    } else {
      unsetenv("ROS_HOME");
    }
  }

 private:
  bool had_original_ = false;
  std::string original_;
};

// Temporarily changes the process working directory for fallback testing.
class ScopedCurrentDirectory {
 public:
  // Saves the current directory and changes to the requested directory.
  explicit ScopedCurrentDirectory(const fs::path& path)
      : original_(fs::current_path()) {
    fs::current_path(path);
  }

  // Restores the original working directory without throwing.
  ~ScopedCurrentDirectory() {
    boost::system::error_code error;
    fs::current_path(original_, error);
  }

 private:
  fs::path original_;
};

// Verifies explicit roots, created subdirectories, and safe path joins.
void testConfiguredDirectory() {
  TemporaryDirectory temporary;
  const fs::path configured = temporary.path() / "nested" / "output";
  const RuntimePaths paths(configured.string());

  require(
      paths.rootDirectory() == fs::absolute(configured).string(),
      "configured root was not resolved to an absolute path");
  require(
      fs::is_directory(configured / "Log"),
      "configured Log directory was not created");
  require(
      fs::is_directory(configured / "PCD"),
      "configured PCD directory was not created");
  require(
      paths.logFile("node.log") == (configured / "Log/node.log").string(),
      "log file path was joined incorrectly");
  require(
      paths.pcdFile("scan.pcd") == (configured / "PCD/scan.pcd").string(),
      "PCD file path was joined incorrectly");
}

// Verifies that an empty root prefers ROS_HOME/fast_lio.
void testRosHomeDefault() {
  TemporaryDirectory temporary;
  const fs::path ros_home = temporary.path() / "ros-home";
  const ScopedRosHome scoped_ros_home(ros_home.string().c_str());
  const RuntimePaths paths("");

  require(
      paths.rootDirectory() == (ros_home / "fast_lio").string(),
      "empty root did not use ROS_HOME/fast_lio");
  require(
      fs::is_directory(ros_home / "fast_lio/Log"),
      "ROS_HOME Log directory was not created");
  require(
      fs::is_directory(ros_home / "fast_lio/PCD"),
      "ROS_HOME PCD directory was not created");
}

// Verifies that an empty root without ROS_HOME uses <cwd>/fast_lio.
void testWorkingDirectoryDefault() {
  TemporaryDirectory temporary;
  const ScopedRosHome scoped_ros_home(nullptr);
  const ScopedCurrentDirectory scoped_directory(temporary.path());
  const RuntimePaths paths("");

  require(
      paths.rootDirectory() ==
          (temporary.path() / "fast_lio").string(),
      "empty root did not use <cwd>/fast_lio");
}

// Verifies that a non-directory root fails instead of deferring file errors.
void testInvalidDirectory() {
  TemporaryDirectory temporary;
  const fs::path blocked = temporary.path() / "not-a-directory";
  std::ofstream file(blocked.string());
  file << "blocked";
  file.close();

  bool threw = false;
  try {
    const RuntimePaths paths(blocked.string());
    (void)paths;
  } catch (const std::runtime_error& error) {
    threw =
        std::string(error.what()).find(
            "Cannot create FAST-LIO output directory") !=
        std::string::npos;
  }
  require(threw, "non-directory root did not report a preparation error");
}

}  // namespace

// Runs the runtime-path component contract tests.
int main() {
  try {
    testConfiguredDirectory();
    testRosHomeDefault();
    testWorkingDirectoryDefault();
    testInvalidDirectory();
  } catch (const std::exception& error) {
    std::cerr << "[FAIL] runtime paths: " << error.what() << '\n';
    return 1;
  }
  std::cout << "[PASS] runtime paths\n";
  return 0;
}
