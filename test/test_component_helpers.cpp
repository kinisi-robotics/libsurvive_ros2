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


// Small pieces of the node checked against a libsurvive context with no
// hardware (dummy driver): the IMU hook chain, the IMU message, and which
// lighthouses get a static transform.

#define SURVIVE_ENABLE_FULL_API

#include <gtest/gtest.h>

#include <cstdlib>
#include <filesystem>
#include <string>
#include <vector>

#include "libsurvive_ros2/component.hpp"

namespace
{

int g_prior_imu_calls = 0;

void prior_imu_fn(SurviveObject *, int, const FLT *, uint32_t, int)
{
  ++g_prior_imu_calls;
}

class ComponentHelpers : public ::testing::Test
{
protected:
  void SetUp() override
  {
    const char * tmp = std::getenv("TEST_TMPDIR");
    const std::string config =
      (std::filesystem::path(tmp ? tmp : std::filesystem::temp_directory_path().c_str()) /
      "component_helpers.json").string();
    std::vector<std::string> args{"test", "--dummy", "1", "--configfile", config};
    std::vector<char *> argv;
    for (auto & a : args) {
      argv.push_back(a.data());
    }
    actx_ = survive_simple_init(static_cast<int>(argv.size()), argv.data());
    ASSERT_NE(actx_, nullptr);
    ctx_ = survive_simple_get_ctx(actx_);
  }

  void TearDown() override
  {
    if (actx_ != nullptr) {
      // The dummy driver's object has no Kalman tracker, which survive_close's
      // survive_destroy_device does not expect: take it out of the context first.
      if (SurviveObject * dummy = survive_get_so_by_name(ctx_, "DM0")) {
        survive_remove_object(ctx_, dummy);
      }
      survive_simple_close(actx_);
    }
  }

  SurviveSimpleContext * actx_ = nullptr;
  SurviveContext * ctx_ = nullptr;
};

TEST_F(ComponentHelpers, TheImuHookChainsToTheOneBefore)
{
  // The global scene solver installs an IMU hook to see IMU while it
  // calibrates; the node's hook used to replace it instead of chaining.
  survive_install_imu_fn(ctx_, prior_imu_fn);
  libsurvive_ros2::install_imu_hook(ctx_);
  SurviveObject * so = survive_get_so_by_name(ctx_, "DM0");
  ASSERT_NE(so, nullptr);
  const FLT accelgyro[9] = {0, 0, 1, 0, 0, 0, 0, 0, 0};
  g_prior_imu_calls = 0;
  ctx_->imuproc(so, 3, accelgyro, 1000, 0);
  EXPECT_EQ(g_prior_imu_calls, 1);
}

TEST(ImuMessage, SaysItHasNoOrientation)
{
  const FLT accelgyro[9] = {0.0, 0.0, 1.0, 0.1, 0.2, 0.3, 0, 0, 0};
  const auto msg = libsurvive_ros2::make_imu_message("LHR-1", accelgyro, rclcpp::Time(5, 0));
  EXPECT_EQ(msg.header.frame_id, "LHR-1_imu");
  EXPECT_EQ(msg.orientation_covariance[0], -1.0) << "REP 145: orientation not provided";
  EXPECT_DOUBLE_EQ(msg.linear_acceleration.z, 9.80665);
  EXPECT_DOUBLE_EQ(msg.angular_velocity.y, 0.2);
}

TEST_F(ComponentHelpers, OnlySolvedLighthousesArePublished)
{
  SurvivePose pose = {};
  pose.Rot[0] = 1.0;
  // Two stations reported by the solver; the simple API makes an object for
  // each. Only the first is solved (--force-calibrate zeroes every pose at
  // startup, and the solver sets PositionSet once it has one).
  ctx_->lighthouse_poseproc(ctx_, 0, &pose);
  ctx_->lighthouse_poseproc(ctx_, 1, &pose);
  ctx_->bsd[0].PositionSet = 1;
  ctx_->bsd[1].PositionSet = 0;
  int solved = 0;
  int unsolved = 0;
  for (const SurviveSimpleObject * it = survive_simple_get_first_object(actx_); it != nullptr;
    it = survive_simple_get_next_object(actx_, it))
  {
    if (survive_simple_object_get_type(it) == SurviveSimpleObject_LIGHTHOUSE) {
      (libsurvive_ros2::lighthouse_pose_solved(it) ? solved : unsolved)++;
    }
  }
  EXPECT_EQ(solved, 1);
  EXPECT_EQ(unsolved, 1);
}

}  // namespace
