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

#ifndef LIBSURVIVE_ROS2__TRACKING_HEALTH_HPP_
#define LIBSURVIVE_ROS2__TRACKING_HEALTH_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <string>
#include <vector>

namespace libsurvive_ros2
{

// Optical-tracking health of one tracked object, derived purely from the timing
// of libsurvive's light callbacks so it can be unit-tested without the driver.
//
// Three light events are distinguished, from raw to useful:
//   hit            a sweep pulse decoded from a base station (sweep hook)
//   solved sweep   that pulse turned into a usable angle (sweep_angle hook)
//   integrated     a batch of angles was folded into the pose filter (datalog
//                  "res_error_light_"), i.e. the pose really is light-corrected
// An IMU-only pose keeps arriving at full rate when all light is lost, so the
// pose rate alone cannot tell "tracking" from "dead-reckoning"; light_age_s and
// pose_source can.
class TrackingHealth
{
public:
  static constexpr std::size_t kMaxLighthouses = 16;

  struct Snapshot
  {
    // Sweep hits / solved sweeps per lighthouse index within the window.
    std::array<int, kMaxLighthouses> hits{};
    std::array<int, kMaxLighthouses> solved{};
    // Lighthouses with at least one solved sweep in the window.
    int lighthouses_visible = 0;
    // Seconds since the last solved sweep from any lighthouse; +inf if never.
    double light_age_s = std::numeric_limits<double>::infinity();
    // Seconds since the last raw lightcap hit from any lighthouse (solved or
    // not); +inf if never. Raw hits stop when the tracker's light path wedges.
    double hit_age_s = std::numeric_limits<double>::infinity();
    // Seconds since light was last integrated into the pose filter; +inf if never.
    double light_integrated_age_s = std::numeric_limits<double>::infinity();
    // Seconds since the last pose report; +inf if never.
    double pose_age_s = std::numeric_limits<double>::infinity();
    // Seconds since the last IMU sample; +inf if never. The IMU streams whatever
    // the light does, so silence here means the device itself is gone or hung.
    double imu_age_s = std::numeric_limits<double>::infinity();
    // Poses published for this tracker since the process started, and their
    // rate over the window.
    std::uint64_t poses_published = 0;
    double pose_rate_hz = 0.0;
    // "light": pose is light-corrected; "imu_only": poses flow but no light is
    // being integrated (dead-reckoning); "none": no recent pose at all.
    std::string pose_source = "none";
  };

  // window_s: how far back hits/solved counts look. imu_only_after_s: light
  // integrated longer ago than this makes the pose IMU-only. pose_stale_after_s:
  // no pose for longer than this makes the source "none".
  explicit TrackingHealth(
    double window_s = 0.5, double imu_only_after_s = 0.25, double pose_stale_after_s = 0.5);

  // All times are seconds on one monotonic clock chosen by the caller.
  void on_hit(int lighthouse, double t);
  void on_solved_sweep(int lighthouse, double t);
  void on_light_integrated(double t);
  void on_pose(double t);
  void on_imu(double t);

  Snapshot snapshot(double now);

  double window_s() const {return window_s_;}

  // Timestamps held for the windowed counts. Bounded by the window whether or
  // not snapshot() is ever called (publish_diagnostics=false).
  std::size_t retained_events() const;

private:
  void prune(std::deque<double> & q, double now);

  double window_s_;
  double imu_only_after_s_;
  double pose_stale_after_s_;
  std::array<std::deque<double>, kMaxLighthouses> hits_;
  std::array<std::deque<double>, kMaxLighthouses> solved_;
  std::deque<double> poses_;
  std::uint64_t poses_published_ = 0;
  double last_solved_ = -std::numeric_limits<double>::infinity();
  double last_hit_ = -std::numeric_limits<double>::infinity();
  double last_integrated_ = -std::numeric_limits<double>::infinity();
  double last_pose_ = -std::numeric_limits<double>::infinity();
  double last_imu_ = -std::numeric_limits<double>::infinity();
};

// Fires at most once every period_s, on a clock the caller reads (the node
// uses std::chrono::steady_clock, so a wall-clock step cannot silence it). The
// first call fires. A time earlier than the last firing fires too and restarts
// the period, so even a clock that jumped back cannot hold it off.
// period_s <= 0 fires on every call.
class PeriodicGate
{
public:
  explicit PeriodicGate(double period_s = 0.0)
  : period_s_(period_s) {}
  bool due(double now);

private:
  double period_s_;
  double last_ = -std::numeric_limits<double>::infinity();
};

// Exit statuses the node uses when it leaves on purpose; the launch file
// respawns it (respawn=True). Values follow sysexits.h.
// libsurvive's poll thread stopped (any SV_ERROR does that): nothing is tracked
// any more, so a fresh process is the only way back.
inline constexpr int kLibsurviveStoppedExitCode = 70;
// A tracker seen earlier in this process delivers no IMU any more (dropped off
// the bus, USB port reset, hung): libsurvive never reopens it by itself.
inline constexpr int kDeviceLostExitCode = 74;
// A tracker's light path wedged (see wedge_restart_due).
inline constexpr int kWedgeExitCode = 75;
// The libsurvive context could not be created (bad driver_args, for example).
inline constexpr int kInitFailedExitCode = 78;

// True when a tracker should be treated as wedged: IMU poses keep flowing (the
// driver counts a relock only while IMU arrives without light) but no raw
// lightcap has been seen for longer than after_s, although the driver already
// re-sent the lightcap mode switch relocks >= min_relocks times (so the cheap
// self-heal has been tried and failed). A tracker that never delivered light
// since this process started (hit_age_s = +inf) counts from the start: the wedge
// has been seen to strike on a fresh device open, and the next open cured it.
// Never while another tracker is light-tracked: a restart re-enumerates every
// device, so it would cut a tracker that works to try to heal one that may just
// be in the dark (a hand not in use, a gripper face down, base stations off).
// after_s <= 0 disables.
bool wedge_restart_due(
  double hit_age_s, double since_start_s, int relocks, double after_s, int min_relocks,
  bool another_tracker_light_tracked);

// True when a tracker that delivered IMU earlier in this process (imu_age_s
// finite) has been silent for longer than after_s. after_s <= 0 disables.
bool device_lost_restart_due(double imu_age_s, double after_s);

// One tracker as the restart watchdog sees it.
struct TrackerWatch
{
  std::string serial;
  // False once libsurvive destroyed the device (unplug, bus reset) and no new
  // device with this serial has appeared since.
  bool connected = true;
  // Lightcap mode switches the driver re-sent (patches/0003); 0 when unknown.
  int relocks = 0;
  TrackingHealth::Snapshot health;
};

struct RestartPolicy
{
  double wedge_after_s = 0.0;
  int wedge_min_relocks = 2;
  double device_lost_after_s = 0.0;
};

// What the watchdog decided: exit_code 0 means keep running.
struct RestartDecision
{
  int exit_code = 0;
  std::string serial;
  std::string reason;
};

// Whether the node should exit for a respawn, given every tracker it knows of.
// A lost device (device_lost_restart_due) wins over a wedge. A tracker that is
// lost restarts the node once: the respawned process has not seen it, so it
// does not watch it until it delivers IMU again.
RestartDecision restart_due(
  const std::vector<TrackerWatch> & trackers, double since_start_s, const RestartPolicy & policy);

// Rewrite "--record <path>" in a libsurvive argument string to put <stamp>
// into the file name before its extensions ("run.rec.gz" becomes
// "run.<stamp>.rec.gz"), so a respawned process does not truncate the file the
// previous run wrote, and libsurvive still sees the ".gz" it compresses on.
// Any other argument string is returned unchanged.
std::string stamp_record_path(const std::string & driver_args, const std::string & stamp);

// Replace the file at `path` with `content` atomically and durably: write
// `<path>.tmp`, fsync it, rename it over `path`, fsync the directory. A crash
// leaves either the old file or the new one, never a partial one. False (and no
// temporary file left behind) if any step fails.
bool write_file_atomically(const std::string & path, const std::string & content);

// Per-session calibration on respawn: when the session's frozen-calibration
// marker exists, a node that was launched to solve from scratch must instead
// come up frozen. Drops every "--force-calibrate [value]" and adds
// "--disable-calibrate 1" if absent. Without the marker the string is unchanged.
std::string frozen_driver_args(const std::string & driver_args, bool marker_exists);

}  // namespace libsurvive_ros2

#endif  // LIBSURVIVE_ROS2__TRACKING_HEALTH_HPP_
