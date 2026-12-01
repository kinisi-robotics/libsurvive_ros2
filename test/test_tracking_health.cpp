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

#include <gtest/gtest.h>

#include <sys/stat.h>

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>

#include "libsurvive_ros2/tracking_health.hpp"

using libsurvive_ros2::TrackingHealth;

namespace
{

// Drive the health model the way libsurvive's callbacks would for a tracker in
// full view of `lighthouses` base stations: every 10 ms each lighthouse yields a
// hit and a solved sweep, light is integrated, and a pose is reported.
void run_tracking(TrackingHealth & h, double from, double to, int lighthouses)
{
  for (double t = from; t < to; t += 0.01) {
    for (int lh = 0; lh < lighthouses; ++lh) {
      h.on_hit(lh, t);
      h.on_solved_sweep(lh, t);
    }
    h.on_light_integrated(t);
    h.on_pose(t);
  }
}

// Only the IMU keeps the pose alive: poses continue, no light at all.
void run_imu_only(TrackingHealth & h, double from, double to)
{
  for (double t = from; t < to; t += 0.008) {
    h.on_pose(t);
  }
}

}  // namespace

TEST(TrackingHealth, NothingSeenYet)
{
  TrackingHealth h;
  const auto s = h.snapshot(100.0);
  EXPECT_EQ(s.lighthouses_visible, 0);
  EXPECT_TRUE(std::isinf(s.light_age_s));
  EXPECT_TRUE(std::isinf(s.light_integrated_age_s));
  EXPECT_TRUE(std::isinf(s.pose_age_s));
  EXPECT_EQ(s.pose_source, "none");
}

TEST(TrackingHealth, FullViewIsLightTracked)
{
  TrackingHealth h;
  run_tracking(h, 0.0, 2.0, 4);
  const auto s = h.snapshot(2.0);
  EXPECT_EQ(s.lighthouses_visible, 4);
  for (int lh = 0; lh < 4; ++lh) {
    // 500 ms window at 100 Hz -> 50 events per lighthouse (±1 for boundary).
    EXPECT_NEAR(s.hits[lh], 50, 1);
    EXPECT_NEAR(s.solved[lh], 50, 1);
  }
  EXPECT_EQ(s.hits[4], 0);
  EXPECT_NEAR(s.light_age_s, 0.01, 1e-6);
  EXPECT_NEAR(s.pose_age_s, 0.01, 1e-6);
  EXPECT_EQ(s.pose_source, "light");
}

TEST(TrackingHealth, TotalOcclusionBecomesImuOnlyWithFreshPoses)
{
  // This is the wedge signature: pose_age stays tiny while light_age grows.
  TrackingHealth h;
  run_tracking(h, 0.0, 1.0, 4);
  run_imu_only(h, 1.0, 11.0);
  const auto s = h.snapshot(11.0);
  EXPECT_EQ(s.lighthouses_visible, 0);
  for (int lh = 0; lh < 4; ++lh) {
    EXPECT_EQ(s.hits[lh], 0);
    EXPECT_EQ(s.solved[lh], 0);
  }
  EXPECT_NEAR(s.light_age_s, 10.0, 0.02);
  EXPECT_NEAR(s.light_integrated_age_s, 10.0, 0.02);
  EXPECT_LT(s.pose_age_s, 0.02);
  EXPECT_EQ(s.pose_source, "imu_only");
}

TEST(TrackingHealth, HitsWithoutSolutionsAreNotVisibility)
{
  // Raw sweeps decoded but never turned into angles / integrated: light is
  // arriving, yet the pose is still IMU-only and no lighthouse counts as visible.
  TrackingHealth h;
  run_tracking(h, 0.0, 1.0, 2);
  for (double t = 1.0; t < 3.0; t += 0.01) {
    h.on_hit(0, t);
    h.on_hit(1, t);
    h.on_pose(t);
  }
  const auto s = h.snapshot(3.0);
  EXPECT_NEAR(s.hits[0], 50, 1);
  EXPECT_EQ(s.solved[0], 0);
  EXPECT_EQ(s.lighthouses_visible, 0);
  EXPECT_NEAR(s.light_age_s, 2.0, 0.02);
  EXPECT_EQ(s.pose_source, "imu_only");
}

TEST(TrackingHealth, PartialOcclusionCountsOnlyVisibleLighthouses)
{
  TrackingHealth h;
  run_tracking(h, 0.0, 1.0, 4);
  // Lighthouses 2 and 3 disappear; 0 and 1 keep the solution alive.
  for (double t = 1.0; t < 2.0; t += 0.01) {
    for (int lh = 0; lh < 2; ++lh) {
      h.on_hit(lh, t);
      h.on_solved_sweep(lh, t);
    }
    h.on_light_integrated(t);
    h.on_pose(t);
  }
  const auto s = h.snapshot(2.0);
  EXPECT_EQ(s.lighthouses_visible, 2);
  EXPECT_GT(s.solved[0], 0);
  EXPECT_GT(s.solved[1], 0);
  EXPECT_EQ(s.solved[2], 0);
  EXPECT_EQ(s.solved[3], 0);
  EXPECT_EQ(s.pose_source, "light");
}

TEST(TrackingHealth, RecoveryAfterOcclusion)
{
  TrackingHealth h;
  run_tracking(h, 0.0, 1.0, 4);
  run_imu_only(h, 1.0, 20.0);
  EXPECT_EQ(h.snapshot(20.0).pose_source, "imu_only");
  run_tracking(h, 20.0, 21.0, 4);
  const auto s = h.snapshot(21.0);
  EXPECT_EQ(s.lighthouses_visible, 4);
  EXPECT_EQ(s.pose_source, "light");
  EXPECT_LT(s.light_age_s, 0.02);
}

TEST(TrackingHealth, StalePoseIsNone)
{
  TrackingHealth h;
  run_tracking(h, 0.0, 1.0, 4);
  const auto s = h.snapshot(2.0);
  EXPECT_EQ(s.pose_source, "none");
  EXPECT_NEAR(s.pose_age_s, 1.0, 0.02);
  EXPECT_EQ(s.lighthouses_visible, 0);
}

TEST(TrackingHealth, IgnoresOutOfRangeLighthouseIndex)
{
  TrackingHealth h;
  h.on_hit(-1, 0.0);
  h.on_hit(static_cast<int>(TrackingHealth::kMaxLighthouses), 0.0);
  h.on_solved_sweep(99, 0.0);
  const auto s = h.snapshot(0.1);
  EXPECT_EQ(s.lighthouses_visible, 0);
  EXPECT_TRUE(std::isinf(s.light_age_s));
}

TEST(TrackingHealth, WindowIsConfigurable)
{
  TrackingHealth h(1.0);
  run_tracking(h, 0.0, 2.0, 1);
  EXPECT_NEAR(h.snapshot(2.0).hits[0], 100, 1);
}

TEST(WedgeRestart, RequiresLongDarknessAndFailedRelocks)
{
  using libsurvive_ros2::wedge_restart_due;
  const double inf = std::numeric_limits<double>::infinity();
  EXPECT_TRUE(wedge_restart_due(25.0, 100.0, 5, 20.0, 2, false));
  EXPECT_FALSE(wedge_restart_due(19.9, 100.0, 5, 20.0, 2, false)) << "not dark long enough";
  EXPECT_FALSE(wedge_restart_due(25.0, 100.0, 1, 20.0, 2, false)) <<
    "mode switch not yet retried enough";
  EXPECT_TRUE(wedge_restart_due(25.0, 100.0, 2, 20.0, 2, false)) << "min_relocks is inclusive";
  EXPECT_FALSE(wedge_restart_due(25.0, 100.0, 5, 0.0, 2, false)) << "after_s <= 0 disables";
  EXPECT_FALSE(wedge_restart_due(25.0, 100.0, 5, -1.0, 2, false));
  EXPECT_TRUE(wedge_restart_due(inf, 25.0, 5, 20.0, 2, false)) <<
    "wedged on a fresh open: dark since start";
  EXPECT_FALSE(wedge_restart_due(inf, 15.0, 5, 20.0, 2, false)) <<
    "fresh open, still within the window";
  EXPECT_FALSE(wedge_restart_due(inf, 25.0, 0, 20.0, 2, false)) <<
    "no IMU either (no relocks): not a wedge";
  EXPECT_TRUE(wedge_restart_due(0.6, 100.0, 0, 0.5, 0, false)) << "zero min_relocks allowed";
}

TEST(WedgeRestart, NeverWhileAnotherTrackerIsLightTracked)
{
  using libsurvive_ros2::wedge_restart_due;
  EXPECT_FALSE(wedge_restart_due(25.0, 100.0, 5, 20.0, 2, true)) <<
    "a restart would cut the tracker that works";
}

TEST(DeviceLostRestart, OnlyForATrackerSeenEarlier)
{
  using libsurvive_ros2::device_lost_restart_due;
  const double inf = std::numeric_limits<double>::infinity();
  EXPECT_TRUE(device_lost_restart_due(10.5, 10.0));
  EXPECT_FALSE(device_lost_restart_due(9.5, 10.0)) << "not silent long enough";
  EXPECT_FALSE(device_lost_restart_due(inf, 10.0)) << "never delivered IMU in this process";
  EXPECT_FALSE(device_lost_restart_due(100.0, 0.0)) << "after_s <= 0 disables";
}

TEST(TrackingHealth, ImuAgeFollowsImuSamples)
{
  TrackingHealth h;
  EXPECT_TRUE(std::isinf(h.snapshot(1.0).imu_age_s));
  h.on_imu(1.0);
  EXPECT_NEAR(h.snapshot(3.5).imu_age_s, 2.5, 1e-9);
  h.on_pose(3.0);
  EXPECT_NEAR(h.snapshot(3.5).imu_age_s, 2.5, 1e-9) << "a pose is not an IMU sample";
}

namespace
{

using libsurvive_ros2::RestartPolicy;
using libsurvive_ros2::TrackerWatch;

// A tracker at `now`: light-tracked, dark (IMU only, relocking) or gone (no IMU
// for `silent_s`).
TrackerWatch light_tracker(const std::string & serial, double now)
{
  TrackingHealth h;
  run_tracking(h, now - 1.0, now, 2);
  for (double t = now - 1.0; t < now; t += 0.004) {
    h.on_imu(t);
  }
  return TrackerWatch{serial, true, 0, h.snapshot(now)};
}

TrackerWatch dark_tracker(const std::string & serial, double now, double dark_s, int relocks)
{
  TrackingHealth h;
  run_tracking(h, now - dark_s - 1.0, now - dark_s, 2);
  run_imu_only(h, now - dark_s, now);
  for (double t = now - dark_s - 1.0; t < now; t += 0.004) {
    h.on_imu(t);
  }
  return TrackerWatch{serial, true, relocks, h.snapshot(now)};
}

TrackerWatch gone_tracker(const std::string & serial, double now, double silent_s, bool connected)
{
  TrackingHealth h;
  run_tracking(h, now - silent_s - 1.0, now - silent_s, 2);
  for (double t = now - silent_s - 1.0; t < now - silent_s; t += 0.004) {
    h.on_imu(t);
  }
  return TrackerWatch{serial, connected, 0, h.snapshot(now)};
}

const RestartPolicy kPolicy{20.0, 2, 10.0};

}  // namespace

TEST(RestartDue, NothingToDoWhileTracking)
{
  const auto d = libsurvive_ros2::restart_due(
    {light_tracker("LHR-A", 100.0), light_tracker("LHR-B", 100.0)}, 100.0, kPolicy);
  EXPECT_EQ(d.exit_code, 0);
}

TEST(RestartDue, ADarkTrackerDoesNotCutALightTrackedOne)
{
  // One gripper face down on the table for 30 s while the other works.
  const auto d = libsurvive_ros2::restart_due(
    {dark_tracker("LHR-A", 100.0, 30.0, 8), light_tracker("LHR-B", 100.0)}, 100.0, kPolicy);
  EXPECT_EQ(d.exit_code, 0);
}

TEST(RestartDue, AWedgedTrackerAloneRestarts)
{
  const auto d = libsurvive_ros2::restart_due({dark_tracker("LHR-A", 100.0, 30.0, 8)}, 100.0,
      kPolicy);
  EXPECT_EQ(d.exit_code, libsurvive_ros2::kWedgeExitCode);
  EXPECT_EQ(d.serial, "LHR-A");
}

TEST(RestartDue, AllTrackersDarkRestarts)
{
  // Base stations off, or both trackers wedged: no tracker works, nothing to cut.
  const auto d = libsurvive_ros2::restart_due(
    {dark_tracker("LHR-A", 100.0, 30.0, 8), dark_tracker("LHR-B", 100.0, 30.0, 8)}, 100.0,
    kPolicy);
  EXPECT_EQ(d.exit_code, libsurvive_ros2::kWedgeExitCode);
}

TEST(RestartDue, ADeviceThatLeftTheBusRestartsEvenNextToALightTrackedOne)
{
  // Relocks need IMU, so a device with no IMU at all never looks wedged; it is
  // lost, and libsurvive does not reopen it.
  const auto disconnected = libsurvive_ros2::restart_due(
    {gone_tracker("LHR-A", 100.0, 12.0, false), light_tracker("LHR-B", 100.0)}, 100.0, kPolicy);
  EXPECT_EQ(disconnected.exit_code, libsurvive_ros2::kDeviceLostExitCode);
  EXPECT_EQ(disconnected.serial, "LHR-A");
  const auto hung = libsurvive_ros2::restart_due(
    {gone_tracker("LHR-A", 100.0, 12.0, true)}, 100.0, kPolicy);
  EXPECT_EQ(hung.exit_code, libsurvive_ros2::kDeviceLostExitCode);
}

TEST(RestartDue, ADeviceBackWithinTheWindowDoesNotRestart)
{
  const auto d = libsurvive_ros2::restart_due(
    {gone_tracker("LHR-A", 100.0, 5.0, false)}, 100.0, kPolicy);
  EXPECT_EQ(d.exit_code, 0);
}

TEST(RestartDue, DisabledPoliciesNeverRestart)
{
  const auto d = libsurvive_ros2::restart_due(
    {gone_tracker("LHR-A", 100.0, 60.0, false), dark_tracker("LHR-B", 100.0, 60.0, 8)}, 100.0,
    RestartPolicy{0.0, 2, 0.0});
  EXPECT_EQ(d.exit_code, 0);
}

TEST(StampRecordPath, OnlyRewritesTheRecordArgument)
{
  using libsurvive_ros2::stamp_record_path;
  EXPECT_EQ(
    stamp_record_path("--disable-calibrate 1 --record /tmp/a.rec --light-relock-timeout 3", "T"),
    "--disable-calibrate 1 --record /tmp/a.T.rec --light-relock-timeout 3");
  EXPECT_EQ(stamp_record_path("--record /tmp/a.rec", "T"), "--record /tmp/a.T.rec");
  EXPECT_EQ(stamp_record_path("--disable-calibrate 1", "T"), "--disable-calibrate 1");
  EXPECT_EQ(stamp_record_path("--record --foo", "T"), "--record --foo") << "no path: untouched";
  EXPECT_EQ(stamp_record_path("", "T"), "");
}

TEST(StampRecordPath, KeepsTheExtensionLibsurviveCompressesOn)
{
  using libsurvive_ros2::stamp_record_path;
  // libsurvive gzips a recording whose name ends in ".gz"; the stamp used to
  // go after it, so soak recordings were written uncompressed.
  EXPECT_EQ(stamp_record_path("--record /data/run.rec.gz", "T"), "--record /data/run.T.rec.gz");
  EXPECT_EQ(
    stamp_record_path("-c /cfg/lh.json --record run.gz --v 5", "T"),
    "-c /cfg/lh.json --record run.T.gz --v 5") << "a relative path after another path";
  EXPECT_EQ(stamp_record_path("--record /data.d/run", "T"), "--record /data.d/run.T") <<
    "a dot in a directory is not an extension";
  EXPECT_EQ(stamp_record_path("--record /data/.run.gz", "T"), "--record /data/.run.T.gz") <<
    "a hidden file keeps its leading dot";
}

TEST(PeriodicGate, FiresOncePerPeriod)
{
  libsurvive_ros2::PeriodicGate gate(1.0);
  EXPECT_TRUE(gate.due(100.0)) << "the first call fires";
  EXPECT_FALSE(gate.due(100.5));
  EXPECT_TRUE(gate.due(101.0));
  EXPECT_FALSE(gate.due(101.9));
}

TEST(PeriodicGate, AClockThatJumpedBackDoesNotHoldItOff)
{
  // A wall-clock step back of an hour used to silence diagnostics for an hour.
  libsurvive_ros2::PeriodicGate gate(0.1);
  EXPECT_TRUE(gate.due(5000.0));
  EXPECT_TRUE(gate.due(1400.0));
  EXPECT_FALSE(gate.due(1400.05));
  EXPECT_TRUE(gate.due(1400.2));
}

TEST(TrackingHealth, RetainsOnlyTheWindowWithoutSnapshots)
{
  // publish_diagnostics=false: nothing ever calls snapshot(), and the windowed
  // counts used to keep every hit since start (thousands per second).
  TrackingHealth h;
  run_tracking(h, 0.0, 60.0, 4);
  // 0.5 s window at 100 Hz: ~50 per lighthouse for hits and solved, ~50 poses.
  EXPECT_LE(h.retained_events(), 9u * 52u);
}

TEST(FrozenDriverArgs, RewritesOnlyWhenMarkerExists)
{
  using libsurvive_ros2::frozen_driver_args;
  const std::string session = "--force-calibrate 1 --configfile /c.json --light-relock-timeout 3";
  EXPECT_EQ(frozen_driver_args(session, false), session);
  EXPECT_EQ(
    frozen_driver_args(session, true),
    "--configfile /c.json --light-relock-timeout 3 --disable-calibrate 1");
  EXPECT_EQ(frozen_driver_args("--force-calibrate --configfile /c.json", true),
    "--configfile /c.json --disable-calibrate 1") << "flag without value";
  EXPECT_EQ(frozen_driver_args("--disable-calibrate 1 --configfile /c.json", true),
    "--disable-calibrate 1 --configfile /c.json") << "already frozen: unchanged";
  EXPECT_EQ(frozen_driver_args("", true), "--disable-calibrate 1");
}

TEST(TrackingHealthHits, HitAgeFollowsRawHits)
{
  libsurvive_ros2::TrackingHealth h(0.5, 0.25, 0.5);
  EXPECT_TRUE(std::isinf(h.snapshot(10.0).hit_age_s));
  h.on_hit(0, 10.0);
  EXPECT_NEAR(h.snapshot(10.4).hit_age_s, 0.4, 1e-9);
  EXPECT_TRUE(std::isinf(h.snapshot(10.4).light_age_s)) << "a raw hit is not a solved sweep";
  h.on_solved_sweep(0, 10.5);
  EXPECT_NEAR(h.snapshot(11.0).hit_age_s, 1.0, 1e-9) << "solved sweeps do not count as raw hits";
}

TEST(WriteFileAtomically, ReplacesTheFileWholeAndLeavesNoTemporary)
{
  namespace fs = std::filesystem;
  const char * tmp = std::getenv("TEST_TMPDIR");
  const fs::path dir = fs::path(tmp ? tmp : fs::temp_directory_path().c_str()) / "atomic";
  fs::remove_all(dir);
  fs::create_directories(dir);
  const std::string path = (dir / "marker.frozen").string();
  const auto inode = [](const std::string & p) {
      struct stat st{};
      return ::stat(p.c_str(), &st) == 0 ? st.st_ino : 0;
    };
  const auto read = [](const std::string & p) {
      std::ifstream in(p);
      std::stringstream ss;
      ss << in.rdbuf();
      return ss.str();
    };

  ASSERT_TRUE(libsurvive_ros2::write_file_atomically(path, "frozen 1\n"));
  EXPECT_EQ(read(path), "frozen 1\n");
  const auto first = inode(path);
  ASSERT_TRUE(libsurvive_ros2::write_file_atomically(path, "frozen 2\n"));
  EXPECT_EQ(read(path), "frozen 2\n");
  EXPECT_NE(inode(path), first) << "rewritten in place instead of renamed over";
  EXPECT_FALSE(fs::exists(path + ".tmp"));

  EXPECT_FALSE(
    libsurvive_ros2::write_file_atomically((dir / "missing" / "marker").string(), "x"));
}
