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

// libsurvive's simple API after a device is destroyed (patches/0020): an unplug,
// USB reset or reopen frees the SurviveObject, and nothing may reach it again
// through the simple object the wrapper keeps reading. No hardware: libsurvive
// runs its dummy driver only, and the test adds and destroys a device itself.

#define SURVIVE_ENABLE_FULL_API

#include <gtest/gtest.h>

#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <string>
#include <vector>

extern "C" {
#include "libsurvive/survive.h"
#include "libsurvive/survive_api.h"

// Not in libsurvive's installed headers (src/survive_default_devices.h), but exported.
SurviveObject * survive_create_device(
  SurviveContext * ctx, const char * driver_name, void * driver, const char * device_name,
  haptic_func fn);
void survive_destroy_device(SurviveObject * so);
}

namespace
{

constexpr const char * kSerial = "LHR-0DEAD000";

class SimpleApiDisconnect : public ::testing::Test
{
protected:
  void SetUp() override
  {
    const char * tmp = std::getenv("TEST_TMPDIR");
    config_ = (std::filesystem::path(tmp ? tmp : std::filesystem::temp_directory_path().c_str()) /
      "simple_api_disconnect.json").string();
    std::vector<std::string> args{"test", "--dummy", "1", "--configfile", config_};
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

  // A tracker as driver_vive makes one: created with its serial, then added.
  SurviveObject * add_tracker()
  {
    SurviveObject * so = survive_create_device(ctx_, "TST", nullptr, "T20", nullptr);
    std::strncpy(so->serial_number, kSerial, sizeof(so->serial_number) - 1);
    survive_add_object(ctx_, so);
    return so;
  }

  const SurviveSimpleObject * simple_object_of(const SurviveObject * so)
  {
    for (const SurviveSimpleObject * it = survive_simple_get_first_object(actx_); it != nullptr;
      it = survive_simple_get_next_object(actx_, it))
    {
      if (survive_simple_get_survive_object(it) == so) {
        return it;
      }
    }
    return nullptr;
  }

  std::string config_;
  SurviveSimpleContext * actx_ = nullptr;
  SurviveContext * ctx_ = nullptr;
};

TEST_F(SimpleApiDisconnect, ForgetsTheSurviveObjectAndKeepsTheSerial)
{
  SurviveObject * so = add_tracker();
  const SurviveSimpleObject * sao = simple_object_of(so);
  ASSERT_NE(sao, nullptr);
  EXPECT_STREQ(survive_simple_serial_number(sao), kSerial);

  // A pose leaves an update pending, then the device goes away before the
  // reader picked it up.
  SurvivePose pose = {};
  pose.Rot[0] = 1.0;
  ctx_->poseproc(so, 1, &pose);
  survive_destroy_device(so);

  EXPECT_EQ(survive_simple_get_survive_object(sao), nullptr);
  EXPECT_STREQ(survive_simple_serial_number(sao), kSerial);
  SurvivePose out = {};
  EXPECT_EQ(survive_simple_object_get_latest_pose(sao, &out), 0.0);
  EXPECT_EQ(survive_simple_object_get_latest_velocity(sao, nullptr), 0.0);
  EXPECT_FALSE(survive_simple_object_charging(sao));
  EXPECT_EQ(survive_simple_object_charge_percet(sao), 0);
  EXPECT_EQ(survive_simple_json_config(sao), nullptr);

  // The pending update died with the device: no pose event for it.
  SurviveSimpleEvent event = {};
  for (int i = 0; i < 100 && survive_simple_next_event(actx_, &event) !=
    SurviveSimpleEventType_None; ++i)
  {
    if (event.event_type == SurviveSimpleEventType_PoseUpdateEvent) {
      EXPECT_NE(event.d.pose_event.object, sao) << "pose event for a destroyed device";
    }
  }
}

TEST_F(SimpleApiDisconnect, AQueuedConfigEventLosesItsConfigWithTheDevice)
{
  SurviveObject * so = add_tracker();
  const SurviveSimpleObject * sao = simple_object_of(so);
  ASSERT_NE(sao, nullptr);

  // The device's JSON config arrives (libsurvive owns the buffer and frees it
  // with the device), and the config event is still queued when the device
  // goes away.
  const std::string json = "{\"device_class\": \"generic_tracker\"}";
  char * conf = static_cast<char *>(std::malloc(json.size() + 1));
  std::memcpy(conf, json.c_str(), json.size() + 1);
  ctx_->configproc(so, conf, static_cast<int>(json.size()));
  ASSERT_EQ(survive_simple_json_config(sao), conf);
  survive_destroy_device(so);

  // Its cfg must not point at the freed buffer.
  int config_events = 0;
  SurviveSimpleEvent event = {};
  for (int i = 0; i < 100 && survive_simple_next_event(actx_, &event) !=
    SurviveSimpleEventType_None; ++i)
  {
    if (event.event_type == SurviveSimpleEventType_ConfigEvent &&
      event.d.config_event.object == sao)
    {
      ++config_events;
      EXPECT_EQ(event.d.config_event.cfg, nullptr) << "config event points at a freed config";
    }
  }
  EXPECT_EQ(config_events, 1);
}

TEST_F(SimpleApiDisconnect, AReplugIsANewObjectWithTheSameSerial)
{
  SurviveObject * first = add_tracker();
  const SurviveSimpleObject * old_sao = simple_object_of(first);
  ASSERT_NE(old_sao, nullptr);
  survive_destroy_device(first);

  SurviveObject * second = add_tracker();
  const SurviveSimpleObject * new_sao = simple_object_of(second);
  ASSERT_NE(new_sao, nullptr);
  EXPECT_NE(new_sao, old_sao);
  EXPECT_STREQ(survive_simple_serial_number(new_sao), kSerial);
  EXPECT_EQ(survive_simple_get_survive_object(old_sao), nullptr);
}

}  // namespace
