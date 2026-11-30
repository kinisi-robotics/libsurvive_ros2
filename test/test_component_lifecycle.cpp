// Copyright 2026 Kinisi Robotics
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

// The node's process lifecycle without hardware: a libsurvive context that
// cannot be created, and a libsurvive that stops, must both end the process
// with a non-zero status so a launch file with respawn=True brings it back.

#include <gtest/gtest.h>

#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>

#include "libsurvive_ros2/component.hpp"
#include "libsurvive_ros2/tracking_health.hpp"
#include "rclcpp/rclcpp.hpp"

namespace
{

std::string tmp_path(const std::string & name)
{
  const char * tmp = std::getenv("TEST_TMPDIR");
  return (std::filesystem::path(tmp ? tmp : std::filesystem::temp_directory_path().c_str()) /
         name).string();
}

rclcpp::NodeOptions with_driver_args(const std::string & driver_args)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({rclcpp::Parameter("driver_args", driver_args)});
  return options;
}

// rclcpp is set up per process, so death tests re-run the binary.
class ComponentLifecycle : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {GTEST_FLAG_SET(death_test_style, "threadsafe");}

  void SetUp() override
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }
};

TEST_F(ComponentLifecycle, AContextThatCannotBeCreatedFailsTheConstruction)
{
  // libsurvive prints its version and returns no context for --version. The
  // node used to idle with no worker thread, then std::terminate on shutdown
  // joining that thread.
  EXPECT_THROW(
    std::make_shared<libsurvive_ros2::Component>(with_driver_args("--version")),
    std::runtime_error);
}

TEST_F(ComponentLifecycle, ALibsurviveThatStopsEndsTheProcess)
{
  // A playback file that does not exist is an SV_ERROR at startup: libsurvive's
  // poll thread stops at once, as it does on any error while running. The node
  // used to keep spinning with nothing tracked, so respawn never fired.
  const std::string args =
    "--playback " + tmp_path("does-not-exist.rec") + " --configfile " + tmp_path("stop.json");
  EXPECT_EXIT(
    {
      auto node = std::make_shared<libsurvive_ros2::Component>(with_driver_args(args));
      rclcpp::executors::SingleThreadedExecutor exec;
      exec.add_node(node);
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(20);
      while (std::chrono::steady_clock::now() < deadline) {
        exec.spin_some(std::chrono::milliseconds(50));
      }
      std::exit(0);
  }, ::testing::ExitedWithCode(libsurvive_ros2::kLibsurviveStoppedExitCode), "libsurvive stopped");
}

}  // namespace
