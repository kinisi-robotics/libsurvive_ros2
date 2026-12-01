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

#include "libsurvive_ros2/tracking_health.hpp"

#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <format>  // NOLINT(build/include_order): cpplint predates C++20 <format>
#include <string>
#include <vector>

namespace libsurvive_ros2
{

TrackingHealth::TrackingHealth(
  double window_s, double imu_only_after_s, double pose_stale_after_s)
: window_s_(window_s),
  imu_only_after_s_(imu_only_after_s),
  pose_stale_after_s_(pose_stale_after_s)
{
}

void TrackingHealth::on_hit(int lighthouse, double t)
{
  last_hit_ = std::max(last_hit_, t);
  if (lighthouse < 0 || static_cast<std::size_t>(lighthouse) >= kMaxLighthouses) {
    return;
  }
  hits_[lighthouse].push_back(t);
  prune(hits_[lighthouse], t);
}

void TrackingHealth::on_solved_sweep(int lighthouse, double t)
{
  if (lighthouse < 0 || static_cast<std::size_t>(lighthouse) >= kMaxLighthouses) {
    return;
  }
  solved_[lighthouse].push_back(t);
  prune(solved_[lighthouse], t);
  last_solved_ = std::max(last_solved_, t);
}

void TrackingHealth::on_light_integrated(double t)
{
  last_integrated_ = std::max(last_integrated_, t);
}

void TrackingHealth::on_pose(double t)
{
  last_pose_ = std::max(last_pose_, t);
  poses_.push_back(t);
  prune(poses_, t);
  ++poses_published_;
}

void TrackingHealth::on_imu(double t)
{
  last_imu_ = std::max(last_imu_, t);
}

std::size_t TrackingHealth::retained_events() const
{
  std::size_t n = poses_.size();
  for (std::size_t lh = 0; lh < kMaxLighthouses; ++lh) {
    n += hits_[lh].size() + solved_[lh].size();
  }
  return n;
}

bool PeriodicGate::due(double now)
{
  if (now - last_ >= period_s_ || now < last_) {
    last_ = now;
    return true;
  }
  return false;
}

void TrackingHealth::prune(std::deque<double> & q, double now)
{
  // Events are appended in time order per source, so trimming the front is
  // enough; a late (out-of-order) stamp only lingers one extra window.
  while (!q.empty() && q.front() < now - window_s_) {
    q.pop_front();
  }
}

TrackingHealth::Snapshot TrackingHealth::snapshot(double now)
{
  Snapshot s;
  for (std::size_t lh = 0; lh < kMaxLighthouses; ++lh) {
    prune(hits_[lh], now);
    prune(solved_[lh], now);
    s.hits[lh] = static_cast<int>(hits_[lh].size());
    s.solved[lh] = static_cast<int>(solved_[lh].size());
    if (s.solved[lh] > 0) {
      ++s.lighthouses_visible;
    }
  }
  prune(poses_, now);
  s.poses_published = poses_published_;
  s.pose_rate_hz = window_s_ > 0.0 ? static_cast<double>(poses_.size()) / window_s_ : 0.0;
  s.light_age_s = now - last_solved_;
  s.hit_age_s = now - last_hit_;
  s.light_integrated_age_s = now - last_integrated_;
  s.pose_age_s = now - last_pose_;
  s.imu_age_s = now - last_imu_;
  if (s.pose_age_s > pose_stale_after_s_) {
    s.pose_source = "none";
  } else if (s.light_integrated_age_s > imu_only_after_s_) {
    s.pose_source = "imu_only";
  } else {
    s.pose_source = "light";
  }
  return s;
}

bool wedge_restart_due(
  double hit_age_s, double since_start_s, int relocks, double after_s, int min_relocks,
  bool another_tracker_light_tracked)
{
  if (after_s <= 0.0 || another_tracker_light_tracked) {
    return false;
  }
  const double dark_s = std::isfinite(hit_age_s) ? hit_age_s : since_start_s;
  return dark_s > after_s && relocks >= min_relocks;
}

bool device_lost_restart_due(double imu_age_s, double after_s)
{
  return after_s > 0.0 && std::isfinite(imu_age_s) && imu_age_s > after_s;
}

RestartDecision restart_due(
  const std::vector<TrackerWatch> & trackers, double since_start_s, const RestartPolicy & policy)
{
  RestartDecision decision;
  for (const auto & t : trackers) {
    if (device_lost_restart_due(t.health.imu_age_s, policy.device_lost_after_s)) {
      decision.exit_code = kDeviceLostExitCode;
      decision.serial = t.serial;
      decision.reason = std::format(
        "no IMU for {:.1f} s{} — the device is gone from the bus or hung, and libsurvive does "
        "not reopen it by itself", t.health.imu_age_s,
        t.connected ? "" : " (libsurvive closed it: unplugged or reset)");
      return decision;
    }
  }
  for (const auto & t : trackers) {
    if (!t.connected) {
      continue;
    }
    bool another_light = false;
    for (const auto & other : trackers) {
      another_light = another_light ||
        (&other != &t && other.connected && other.health.pose_source == "light");
    }
    if (wedge_restart_due(
        t.health.hit_age_s, since_start_s, t.relocks, policy.wedge_after_s,
        policy.wedge_min_relocks, another_light))
    {
      const bool never = !std::isfinite(t.health.hit_age_s);
      decision.exit_code = kWedgeExitCode;
      decision.serial = t.serial;
      decision.reason = std::format(
        "IMU streaming but no lightcap for {:.1f} s{} despite {} lightcap relocks, and no other "
        "tracker is light-tracked — the tracker's light path looks wedged (USB/firmware)",
        never ? since_start_s : t.health.hit_age_s, never ? " (none since start)" : "",
        t.relocks);
      return decision;
    }
  }
  return decision;
}

std::string stamp_record_path(const std::string & driver_args, const std::string & stamp)
{
  const std::string flag = "--record";
  const std::size_t at = driver_args.find(flag);
  if (at == std::string::npos) {
    return driver_args;
  }
  const std::size_t path_start = driver_args.find_first_not_of(' ', at + flag.size());
  if (path_start == std::string::npos || driver_args[path_start] == '-') {
    return driver_args;
  }
  std::size_t path_end = driver_args.find(' ', path_start);
  if (path_end == std::string::npos) {
    path_end = driver_args.size();
  }
  // The stamp goes before the first dot of the file name (not counting a
  // leading one), or at the end when the name has no extension.
  const std::size_t slash = driver_args.rfind('/', path_end - 1);
  const bool in_dir = slash != std::string::npos && slash >= path_start;
  const std::size_t name_start = in_dir ? slash + 1 : path_start;
  const std::size_t dot = driver_args.find('.', name_start + 1);
  const std::size_t at_stamp = (dot == std::string::npos || dot >= path_end) ? path_end : dot;
  return driver_args.substr(0, at_stamp) + "." + stamp + driver_args.substr(at_stamp);
}
bool write_file_atomically(const std::string & path, const std::string & content)
{
  const std::string tmp = path + ".tmp";
  const int fd = ::open(tmp.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
  if (fd < 0) {
    return false;
  }
  bool ok = true;
  for (std::size_t done = 0; ok && done < content.size(); ) {
    const ssize_t n = ::write(fd, content.data() + done, content.size() - done);
    if (n < 0 && errno == EINTR) {
      continue;
    }
    ok = n > 0;
    done += ok ? static_cast<std::size_t>(n) : 0;
  }
  ok = ok && ::fsync(fd) == 0;
  ok = ::close(fd) == 0 && ok;
  ok = ok && std::rename(tmp.c_str(), path.c_str()) == 0;
  if (!ok) {
    std::remove(tmp.c_str());
    return false;
  }
  std::string dir = std::filesystem::path(path).parent_path().string();
  if (dir.empty()) {
    dir = ".";
  }
  const int dir_fd = ::open(dir.c_str(), O_RDONLY | O_CLOEXEC);
  if (dir_fd >= 0) {
    ::fsync(dir_fd);
    ::close(dir_fd);
  }
  return true;
}

std::string frozen_driver_args(const std::string & driver_args, bool marker_exists)
{
  if (!marker_exists) {
    return driver_args;
  }
  std::vector<std::string> tokens;
  std::string token;
  for (std::size_t i = 0; i <= driver_args.size(); ++i) {
    if (i == driver_args.size() || driver_args[i] == ' ') {
      if (!token.empty()) {
        tokens.push_back(token);
        token.clear();
      }
    } else {
      token += driver_args[i];
    }
  }
  std::vector<std::string> kept;
  bool has_disable = false;
  for (std::size_t i = 0; i < tokens.size(); ++i) {
    if (tokens[i] == "--force-calibrate") {
      if (i + 1 < tokens.size() && tokens[i + 1].rfind("--", 0) != 0) {
        ++i;  // swallow its value
      }
      continue;
    }
    if (tokens[i] == "--disable-calibrate") {
      has_disable = true;
    }
    kept.push_back(tokens[i]);
  }
  if (!has_disable) {
    kept.push_back("--disable-calibrate");
    kept.push_back("1");
  }
  std::string out;
  for (const auto & t : kept) {
    out += (out.empty() ? "" : " ") + t;
  }
  return out;
}
}  // namespace libsurvive_ros2
