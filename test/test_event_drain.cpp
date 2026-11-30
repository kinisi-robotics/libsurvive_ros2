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


// The worker hands every pending simple-API event to the node on each
// wake-up. It used to handle one, and libsurvive's simple API serves pose
// updates first-flagged-first in its object list, so a second tracker only got
// the wake-ups the first one left over. No hardware: libsurvive runs its dummy
// driver only, and the test adds two trackers and feeds their poses itself.

#define SURVIVE_ENABLE_FULL_API

#include <gtest/gtest.h>

#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <map>
#include <string>
#include <vector>

#include "libsurvive_ros2/component.hpp"

extern "C" {
// Not in libsurvive's installed headers (src/survive_default_devices.h), but exported.
SurviveObject * survive_create_device(
  SurviveContext * ctx, const char * driver_name, void * driver, const char * device_name,
  haptic_func fn);
}

namespace
{

class EventDrain : public ::testing::Test
{
protected:
  void SetUp() override
  {
    const char * tmp = std::getenv("TEST_TMPDIR");
    config_ = (std::filesystem::path(tmp ? tmp : std::filesystem::temp_directory_path().c_str()) /
      "event_drain.json").string();
    std::vector<std::string> args{"test", "--dummy", "1", "--configfile", config_};
    std::vector<char *> argv;
    for (auto & a : args) {
      argv.push_back(a.data());
    }
    actx_ = survive_simple_init(static_cast<int>(argv.size()), argv.data());
    ASSERT_NE(actx_, nullptr);
    ctx_ = survive_simple_get_ctx(actx_);
    left_ = add_tracker("LHR-0000000L");
    right_ = add_tracker("LHR-0000000R");
    // The simple API reports Shutdown once its poll thread is not running.
    survive_simple_start_thread(actx_);
    drain();  // the DeviceAdded events
    counts_.clear();
  }

  void TearDown() override
  {
    if (actx_ != nullptr) {
      // The dummy driver's object has no Kalman tracker, which survive_close's
      // survive_destroy_device does not expect: take it out of the context first.
      survive_get_ctx_lock(ctx_);
      if (SurviveObject * dummy = survive_get_so_by_name(ctx_, "DM0")) {
        survive_remove_object(ctx_, dummy);
      }
      survive_release_ctx_lock(ctx_);
      survive_simple_close(actx_);
    }
  }

  SurviveObject * add_tracker(const char * serial)
  {
    SurviveObject * so = survive_create_device(ctx_, "TST", nullptr, "T20", nullptr);
    std::strncpy(so->serial_number, serial, sizeof(so->serial_number) - 1);
    survive_add_object(ctx_, so);
    return so;
  }

  // libsurvive reports a new pose for a tracker (what its Kalman filter does
  // at up to 250 Hz per tracker), on its poll thread under the context lock.
  void pose(SurviveObject * so)
  {
    SurvivePose p = {};
    p.Rot[0] = 1.0;
    survive_get_ctx_lock(ctx_);
    ctx_->poseproc(so, ++timecode_, &p);
    survive_release_ctx_lock(ctx_);
  }

  // One worker wake-up; counts the pose events per serial.
  bool drain()
  {
    return libsurvive_ros2::drain_simple_events(
      actx_, [this](const SurviveSimpleEvent & event) {
        if (event.event_type == SurviveSimpleEventType_PoseUpdateEvent) {
          ++counts_[survive_simple_serial_number(event.d.pose_event.object)];
        }
      });
  }

  std::string config_;
  SurviveSimpleContext * actx_ = nullptr;
  SurviveContext * ctx_ = nullptr;
  SurviveObject * left_ = nullptr;
  SurviveObject * right_ = nullptr;
  survive_long_timecode timecode_ = 0;
  std::map<std::string, int> counts_;
};

TEST_F(EventDrain, EveryTrackerWithAPoseIsServedOnEachWakeUp)
{
  for (int wake = 0; wake < 100; ++wake) {
    pose(left_);
    pose(right_);
    EXPECT_TRUE(drain());
  }
  EXPECT_EQ(counts_["LHR-0000000L"], 100);
  EXPECT_EQ(counts_["LHR-0000000R"], 100) << "the second tracker in the list was starved";
}

TEST_F(EventDrain, QueuedEventsDoNotHoldBackPoses)
{
  // A lighthouse solved, a button pressed: queued events come first, the
  // poses still go out in the same wake-up.
  SurvivePose lh = {};
  lh.Rot[0] = 1.0;
  survive_get_ctx_lock(ctx_);
  ctx_->lighthouse_poseproc(ctx_, 0, &lh);
  survive_release_ctx_lock(ctx_);
  pose(left_);
  pose(right_);
  int events = 0;
  libsurvive_ros2::drain_simple_events(
    actx_, [&](const SurviveSimpleEvent & event) {
      ++events;
      if (event.event_type == SurviveSimpleEventType_PoseUpdateEvent) {
        ++counts_[survive_simple_serial_number(event.d.pose_event.object)];
      }
    });
  EXPECT_EQ(counts_["LHR-0000000L"], 1);
  EXPECT_EQ(counts_["LHR-0000000R"], 1);
  EXPECT_GE(events, 3) << "the lighthouse's events were dropped";
}

TEST_F(EventDrain, NothingPendingHandlesNothing)
{
  int events = 0;
  EXPECT_TRUE(
    libsurvive_ros2::drain_simple_events(
      actx_, [&](const SurviveSimpleEvent &) {++events;}));
  EXPECT_EQ(events, 0);
}

}  // namespace
