// Copyright 2022 Andrew Symington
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

#ifndef LIBSURVIVE_ROS2__COMPONENT_HPP_
#define LIBSURVIVE_ROS2__COMPONENT_HPP_

#define SURVIVE_ENABLE_FULL_API

// C system
#include <os_generic.h>

// C++ system
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

// Other
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "libsurvive/survive_api.h"
#include "libsurvive/survive.h"
#include "libsurvive_ros2/tracking_health.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "tf2_ros/static_transform_broadcaster.h"
#include "tf2_ros/transform_broadcaster.h"

namespace libsurvive_ros2
{

// Hand every event libsurvive's simple API has pending to `handle`: the queued
// events (buttons, configs, devices added) first, then one pose event per
// object whose pose was updated, until nothing is left or max_events were
// handled. Returns false once libsurvive reports Shutdown (its poll thread
// stopped).
bool drain_simple_events(
  SurviveSimpleContext * actx, const std::function<void(const SurviveSimpleEvent &)> & handle,
  std::size_t max_events = 1024);

// The sensor_msgs/Imu message for one libsurvive IMU sample: accelerometer in
// g (converted to m/s^2) and gyro in rad/s, as accelgyromag[0..5]. No
// orientation (orientation_covariance[0] = -1, REP 145).
sensor_msgs::msg::Imu make_imu_message(
  const std::string & serial, const FLT * accelgyromag, const rclcpp::Time & stamp);

// Install the node's IMU hook on a libsurvive context, chained in front of
// whatever was installed before (the global scene solver's hook, which feeds it
// IMU while calibrating, then libsurvive's default processing).
void install_imu_hook(SurviveContext * ctx);

// Whether a lighthouse simple object has a solved pose to publish. libsurvive
// zeroes unsolved poses (a (0,0,0,0) quaternion, which tf2 rejects).
bool lighthouse_pose_solved(const SurviveSimpleObject * lighthouse);

// What a freeze_calibration request did.
struct FreezeOutcome
{
  bool success = false;
  // True when this call froze the calibration (and wrote the config file).
  bool froze = false;
  int solved = 0;
  std::string message;
};

// Freeze the calibration if it is ready: at least one base station solved, and
// at least expected_lighthouses of them when that is > 0. Takes libsurvive's
// context lock, under which its solvers update the calibration that
// survive_calibration_freeze writes to the config file (atomically, see
// patches/0021). Already frozen is a success that says so.
//
// marker_file, when not empty, is the session's frozen-calibration marker: it
// is written after a freeze, and when already frozen but the marker is missing.
// A marker that cannot be written makes the call fail (success false) even
// though the calibration is frozen, because a respawn in this session would
// then solve the calibration from scratch again.
FreezeOutcome freeze_calibration_now(
  SurviveContext * ctx, int expected_lighthouses, const std::string & marker_file = "");

class Component : public rclcpp::Node
{
public:
  explicit Component(const rclcpp::NodeOptions & options);
  virtual ~Component();
  rclcpp::Time get_ros_time(const std::string & str, FLT timecode);
  void publish_imu(const sensor_msgs::msg::Imu & msg);
  // Record the latest smoothed optical residual for a tracker serial. Called
  // from the libsurvive datalog callback (libsurvive worker thread).
  void record_light_residual(const std::string & serial, double value);
  // Light-pipeline events for a tracker, from libsurvive's hooks (its threads):
  // a raw sweep decoded from lighthouse `lh`, a sweep solved into an angle, and
  // a batch of light integrated into the pose filter.
  void record_sweep_hit(const std::string & serial, int lh);
  void record_solved_sweep(const std::string & serial, int lh);
  void record_light_integrated(const std::string & serial);
  // An IMU sample from a tracker, and libsurvive destroying a tracker's device
  // (unplug, bus reset, reopen). Both run on libsurvive's poll thread.
  void record_imu(const std::string & serial);
  void record_disconnect(const std::string & serial);

private:
  void work();
  void handle_event(const SurviveSimpleEvent & event);
  // Re-send a lighthouse's pose on /tf_static.
  void publish_lighthouse_tf(const SurviveSimpleObject * lighthouse);

  // A tracker as libsurvive's simple API lists it. A device libsurvive destroyed
  // stays listed with no SurviveObject behind it (patches/0020): connected is
  // false and the SurviveObject fields are zero. A replugged device is listed
  // again under the same serial, and the live one wins.
  struct TrackerState
  {
    bool connected = false;
    double pose_confidence = 0.0;
    bool charging = false;
    int charge = 0;
    int relocks = 0;
  };
  std::map<std::string, TrackerState> tracker_states();

  // Exit for a respawn when a tracker's device is lost or wedged (see
  // restart_due). Runs on the worker thread, whatever publish_diagnostics says.
  void check_watchdogs();
  [[noreturn]] void exit_for_respawn(int exit_code, const std::string & why);
  // Publish per-lighthouse calibration flags and per-tracker pose confidence /
  // optical residual on a diagnostic_msgs/DiagnosticArray for downstream gating.
  void publish_diagnostics();

  SurviveSimpleContext * actx_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf_static_broadcaster_;
  rclcpp::Publisher<sensor_msgs::msg::Joy>::SharedPtr joy_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher_;
  rclcpp::Publisher<diagnostic_msgs::msg::KeyValue>::SharedPtr cfg_publisher_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_publisher_;
  // The tracker rows of the diagnostics array, one message per tracker, so a
  // consumer that gates on tracking quality (e.g. a data recorder) can subscribe
  // to a single small topic instead of filtering the array.
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticStatus>::SharedPtr tracking_status_publisher_;
  std::thread worker_thread_;
  // Set by the destructor so the worker leaves its loop (a container can unload
  // the node while ROS keeps running).
  std::atomic<bool> stopping_{false};
  // Timers on the steady clock: a wall-clock step must not silence them.
  PeriodicGate lighthouse_gate_;
  PeriodicGate diagnostics_gate_;
  PeriodicGate watchdog_gate_{0.1};
  std::string tracking_frame_;
  double lighthouse_rate_;

  // Latest smoothed optical residual ("light_residuals_all") per tracker serial,
  // written by the datalog callback and read by publish_diagnostics(). Guarded
  // because the two run on different threads.
  std::mutex quality_mutex_;
  std::map<std::string, double> light_residuals_;

  // libsurvive timecode of the pose last published per object, so a pose is
  // published once. Worker thread only.
  std::map<const SurviveSimpleObject *, FLT> last_pose_timecode_;

  // Optical-tracking health per tracker serial, fed from libsurvive's sweep /
  // sweep-angle / datalog hooks and the pose events, read by publish_diagnostics().
  // Guarded because producers and consumer run on different threads.
  static double mono_now();
  TrackingHealth & health_for(const std::string & serial);
  std::mutex health_mutex_;
  std::map<std::string, TrackingHealth> health_;
  double imu_only_after_s_ = 0.25;
  double pose_stale_after_s_ = 0.5;
  // libsurvive's light-relock self-heal (see patches/), forwarded as driver args.
  double light_relock_timeout_s_ = 3.0;
  double light_relock_force_interval_s_ = -1.0;

  // Wedge self-heal of last resort: a tracker that streams IMU but no light for
  // this long, although the driver has already re-sent the lightcap mode switch
  // at least wedge_restart_min_relocks_ times, is treated as wedged at the
  // USB/firmware layer (the only known cure is a fresh device open) and the
  // process exits so the launch file can respawn it. <= 0 disables.
  double wedge_restart_after_s_ = 0.0;  // opt-in: the launch file that sets respawn enables it
  int wedge_restart_min_relocks_ = 2;
  // A tracker that delivered IMU earlier in this process and has been silent
  // this long is gone (off the bus, port reset, hung); libsurvive never reopens
  // it, so the process exits for a respawn. <= 0 disables.
  double device_lost_restart_after_s_ = 10.0;
  double start_mono_s_ = 0.0;

  // Per-session calibration: the node is launched with --force-calibrate, a
  // monitor calls freeze_calibration once the solve has converged, and this
  // marker file is written so that a respawn (wedge restart) of the same session
  // comes back frozen instead of re-solving. Empty disables the marker logic.
  std::string calibration_marker_file_;
  // freeze_calibration refuses to freeze with fewer solved base stations than
  // this. 0 only requires one.
  int expected_lighthouses_ = 0;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr freeze_service_;
  void freeze_calibration(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);

  bool publish_diagnostics_ = true;
  bool capture_light_residual_ = true;
  double diagnostics_rate_ = 10.0;
};

}  // namespace libsurvive_ros2

#endif  // LIBSURVIVE_ROS2__COMPONENT_HPP_
