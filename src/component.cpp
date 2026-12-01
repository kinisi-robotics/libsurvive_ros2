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

// C++ system
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <format>  // NOLINT(build/include_order): cpplint predates C++20 <format>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <system_error>
#include <vector>
#include <cstdlib>
#include <ctime>

// Other
#include "libsurvive_ros2/component.hpp"
#include "rclcpp_components/register_node_macro.hpp"


// Scale factor to move from G to m/s^2.
constexpr double SI_GRAVITY = 9.80665;

// We can only ever load one version of the driver, so we store a pointer to the instance of the
// driver here, so the IMU callback can push data to it.
libsurvive_ros2::Component * _singleton = nullptr;

static imu_process_func _prev_imu_fn = nullptr;

static void imu_func(
  SurviveObject * so, int mask, const FLT * accelgyromag, uint32_t rawtime, int id)
{
  // libsurvive's own processing first, through whatever hook was installed
  // before ours (the global scene solver's while calibrating).
  if (_prev_imu_fn) {
    _prev_imu_fn(so, mask, accelgyromag, rawtime, id);
  } else {
    survive_default_imu_process(so, mask, accelgyromag, rawtime, id);
  }
  if (_singleton) {
    FLT timecode = SurviveSensorActivations_runtime(
      &so->activations, so->activations.last_imu) / FLT(1e6);
    _singleton->publish_imu(
      libsurvive_ros2::make_imu_message(
        so->serial_number, accelgyromag, _singleton->get_ros_time("inertial", timecode)));
    _singleton->record_imu(so->serial_number);
  }
}

// libsurvive calls this right before it frees a device's SurviveObject (unplug,
// USB reset, reopen, shutdown). The simple API's own hook, next in the chain
// (patches/0020), forgets the object so nothing reads it after the free.
static disconnect_process_func _prev_disconnect_fn = nullptr;

static void disconnect_func(SurviveObject * so)
{
  if (_singleton && so) {
    _singleton->record_disconnect(so->serial_number);
  }
  if (_prev_disconnect_fn) {
    _prev_disconnect_fn(so);
  }
}

// libsurvive emits many internal time series through the datalog hook; we keep
// two: the smoothed optical residual ("res_error_light_avg", i.e. the tracker's
// light_residuals_all, which libsurvive itself thresholds against
// light-error-threshold to decide tracking is lost) and the per-batch residual
// ("res_error_light_"), whose arrival is the only signal that light was actually
// folded into the pose filter. The name checks reject every other series
// cheaply. Runs on the libsurvive worker thread.
static void datalog_func(
  SurviveObject * so, const char * name, const FLT * values, size_t length)
{
  if (_singleton == nullptr || so == nullptr || name == nullptr ||
    values == nullptr || length == 0)
  {
    return;
  }
  if (std::strcmp(name, "res_error_light_avg") == 0) {
    _singleton->record_light_residual(so->serial_number, values[0]);
  } else if (std::strcmp(name, "res_error_light_") == 0) {
    _singleton->record_light_integrated(so->serial_number);
  }
}

// Light hooks: chain to libsurvive's own processing after noting the event.
// A sweep is a raw pulse attributed to a lighthouse channel; a sweep angle is
// that pulse turned into a usable measurement. Both run on libsurvive's threads.
static sweep_process_func _prev_sweep_fn = nullptr;
static sweep_angle_process_func _prev_sweep_angle_fn = nullptr;

static void sweep_func(
  SurviveObject * so, survive_channel channel, int sensor_id, survive_timecode timecode,
  bool flag)
{
  if (_singleton && so) {
    _singleton->record_sweep_hit(so->serial_number, survive_get_bsd_idx(so->ctx, channel));
  }
  if (_prev_sweep_fn) {
    _prev_sweep_fn(so, channel, sensor_id, timecode, flag);
  }
}

static void sweep_angle_func(
  SurviveObject * so, survive_channel channel, int sensor_id, survive_timecode timecode,
  int8_t plane, FLT angle)
{
  if (_singleton && so) {
    _singleton->record_solved_sweep(so->serial_number, survive_get_bsd_idx(so->ctx, channel));
  }
  if (_prev_sweep_angle_fn) {
    _prev_sweep_angle_fn(so, channel, sensor_id, timecode, plane, angle);
  }
}

static void ros_from_pose(
  geometry_msgs::msg::Transform * const tx, const SurvivePose & pose)
{
  tx->translation.x = pose.Pos[0];
  tx->translation.y = pose.Pos[1];
  tx->translation.z = pose.Pos[2];
  tx->rotation.w = pose.Rot[0];
  tx->rotation.x = pose.Rot[1];
  tx->rotation.y = pose.Rot[2];
  tx->rotation.z = pose.Rot[3];
}

namespace libsurvive_ros2
{

sensor_msgs::msg::Imu make_imu_message(
  const std::string & serial, const FLT * accelgyromag, const rclcpp::Time & stamp)
{
  sensor_msgs::msg::Imu imu_msg;
  imu_msg.header.frame_id = serial + "_imu";
  imu_msg.header.stamp = stamp;
  // No orientation estimate (REP 145); the covariances stay 0: unknown.
  imu_msg.orientation_covariance[0] = -1.0;
  imu_msg.angular_velocity.x = accelgyromag[3];
  imu_msg.angular_velocity.y = accelgyromag[4];
  imu_msg.angular_velocity.z = accelgyromag[5];
  imu_msg.linear_acceleration.x = accelgyromag[0] * SI_GRAVITY;
  imu_msg.linear_acceleration.y = accelgyromag[1] * SI_GRAVITY;
  imu_msg.linear_acceleration.z = accelgyromag[2] * SI_GRAVITY;
  return imu_msg;
}

void install_imu_hook(SurviveContext * ctx)
{
  _prev_imu_fn = survive_install_imu_fn(ctx, imu_func);
}

bool lighthouse_pose_solved(const SurviveSimpleObject * lighthouse)
{
  const BaseStationData * bsd = survive_simple_get_bsd(lighthouse);
  return bsd != nullptr && bsd->PositionSet;
}

bool drain_simple_events(
  SurviveSimpleContext * actx, const std::function<void(const SurviveSimpleEvent &)> & handle,
  std::size_t max_events)
{
  SurviveSimpleEvent event = {};
  for (std::size_t handled = 0; handled < max_events; ++handled) {
    // The event ring first; once it is empty, a pose event per object whose
    // update flag is set (the flag is cleared as its event is made).
    const auto type = survive_simple_next_event(actx, &event);
    if (type == SurviveSimpleEventType_Shutdown) {
      return false;
    }
    if (type == SurviveSimpleEventType_None) {
      break;
    }
    handle(event);
  }
  return true;
}

Component::Component(const rclcpp::NodeOptions & options)
: Node("libsurvive_ros2", options),
  actx_(nullptr),
  tf_broadcaster_(std::make_unique<tf2_ros::TransformBroadcaster>(*this)),
  tf_static_broadcaster_(std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this))
{
  // Store the instance globally to be used by a C callback.
  _singleton = this;

  // Global parameters
  this->declare_parameter("tracking_frame", "libsurvive_frame");
  this->get_parameter("tracking_frame", tracking_frame_);
  this->declare_parameter("lighthouse_rate", 4.0);
  this->get_parameter("lighthouse_rate", lighthouse_rate_);
  lighthouse_gate_ = PeriodicGate(lighthouse_rate_);

  // Setup topic for IMU.
  std::string imu_topic;
  this->declare_parameter("imu_topic", "imu");
  this->get_parameter("imu_topic", imu_topic);
  imu_publisher_ = this->create_publisher<sensor_msgs::msg::Imu>(imu_topic, 10);

  // Setup topic for joystick.
  std::string joy_topic;
  this->declare_parameter("joy_topic", "joy");
  this->get_parameter("joy_topic", joy_topic);
  joy_publisher_ = this->create_publisher<sensor_msgs::msg::Joy>(joy_topic, 10);

  // Setup topic for configuration.
  std::string cfg_topic;
  this->declare_parameter("cfg_topic", "cfg");
  this->get_parameter("cfg_topic", cfg_topic);
  cfg_publisher_ = this->create_publisher<diagnostic_msgs::msg::KeyValue>(cfg_topic, 10);

  // Diagnostics: per-lighthouse calibration flags + per-tracker pose confidence
  // and optical residual, for downstream calibration gating. Published from the
  // work loop at diagnostics_rate Hz.
  std::string diagnostics_topic;
  this->declare_parameter("publish_diagnostics", true);
  this->get_parameter("publish_diagnostics", publish_diagnostics_);
  this->declare_parameter("capture_light_residual", true);
  this->get_parameter("capture_light_residual", capture_light_residual_);
  this->declare_parameter("diagnostics_rate", 10.0);
  this->get_parameter("diagnostics_rate", diagnostics_rate_);
  diagnostics_gate_ = PeriodicGate(diagnostics_rate_ > 0.0 ? 1.0 / diagnostics_rate_ : 0.0);
  this->declare_parameter("diagnostics_topic", "diagnostics");
  this->get_parameter("diagnostics_topic", diagnostics_topic);
  diagnostics_publisher_ =
    this->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(diagnostics_topic, 10);
  std::string tracking_status_topic;
  this->declare_parameter("tracking_status_topic", "tracking_status");
  this->get_parameter("tracking_status_topic", tracking_status_topic);
  tracking_status_publisher_ =
    this->create_publisher<diagnostic_msgs::msg::DiagnosticStatus>(tracking_status_topic, 10);

  // Tracking-health thresholds behind pose_source (see TrackingHealth).
  this->declare_parameter("imu_only_after_s", imu_only_after_s_);
  this->get_parameter("imu_only_after_s", imu_only_after_s_);
  this->declare_parameter("pose_stale_after_s", pose_stale_after_s_);
  this->get_parameter("pose_stale_after_s", pose_stale_after_s_);

  // Self-heal for a tracker that keeps streaming IMU but delivers no light after
  // total occlusion: libsurvive (our patched build) re-sends the lightcap mode
  // switch after this many seconds of darkness. <= 0 disables. The force
  // interval is a test knob that relocks periodically regardless of light.
  this->declare_parameter("light_relock_timeout_s", light_relock_timeout_s_);
  this->get_parameter("light_relock_timeout_s", light_relock_timeout_s_);
  this->declare_parameter("light_relock_force_interval_s", light_relock_force_interval_s_);
  this->get_parameter("light_relock_force_interval_s", light_relock_force_interval_s_);
  this->declare_parameter("wedge_restart_after_s", wedge_restart_after_s_);
  this->get_parameter("wedge_restart_after_s", wedge_restart_after_s_);
  this->declare_parameter("wedge_restart_min_relocks", wedge_restart_min_relocks_);
  this->get_parameter("wedge_restart_min_relocks", wedge_restart_min_relocks_);
  this->declare_parameter("device_lost_restart_after_s", device_lost_restart_after_s_);
  this->get_parameter("device_lost_restart_after_s", device_lost_restart_after_s_);
  this->declare_parameter("calibration_marker_file", calibration_marker_file_);
  this->get_parameter("calibration_marker_file", calibration_marker_file_);
  this->declare_parameter("expected_lighthouses", expected_lighthouses_);
  this->get_parameter("expected_lighthouses", expected_lighthouses_);

  // Setup driver parameters.
  std::string driver_args;
  this->declare_parameter("driver_args", "--force-calibrate 1");
  this->get_parameter("driver_args", driver_args);
  // Parameters win over nothing: an explicit flag in driver_args is left alone.
  if (driver_args.find("--light-relock-timeout") == std::string::npos) {
    driver_args += std::format(" --light-relock-timeout {}", light_relock_timeout_s_);
  }
  if (light_relock_force_interval_s_ > 0.0 &&
    driver_args.find("--light-relock-force-interval") == std::string::npos)
  {
    driver_args +=
      std::format(" --light-relock-force-interval {}", light_relock_force_interval_s_);
  }
  // A respawned process would truncate the previous run's --record file — the
  // one artefact that explains why it respawned — so stamp the path per start.
  {
    const auto t = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
    char stamp[32];
    std::strftime(stamp, sizeof(stamp), "%Y%m%d-%H%M%S", std::localtime(&t));
    driver_args = stamp_record_path(driver_args, stamp);
  }
  if (!calibration_marker_file_.empty()) {
    // The error_code overload: an unreadable directory counts as no marker
    // instead of throwing out of the constructor.
    std::error_code marker_error;
    const bool marker = std::filesystem::exists(calibration_marker_file_, marker_error);
    if (marker_error) {
      RCLCPP_WARN(
        this->get_logger(), "cannot check calibration marker %s (%s): treating it as absent",
        calibration_marker_file_.c_str(), marker_error.message().c_str());
    }
    RCLCPP_INFO(
      this->get_logger(), "calibration marker %s %s: %s", calibration_marker_file_.c_str(),
      marker ? "present" : "absent",
      marker ? "this session already froze its calibration, starting frozen" :
      "solving the calibration from scratch for this session");
    driver_args = frozen_driver_args(driver_args, marker);
  }
  RCLCPP_INFO(this->get_logger(), "libsurvive driver args: %s", driver_args.c_str());
  // libsurvive's parser treats argv[0] as the program name and scans from
  // argv[1], so prepend a placeholder or the first flag is dropped.
  std::vector<std::string> tokens{"libsurvive_ros2_node"};
  std::stringstream driver_ss(driver_args);
  std::string token;
  while (getline(driver_ss, token, ' ')) {
    if (!token.empty()) {
      tokens.push_back(token);
    }
  }
  // Build argv only after tokens is fully populated: each c_str() must point at
  // an owned string that outlives survive_simple_init (the old code took c_str()
  // of a single reused local, leaving dangling pointers).
  std::vector<const char *> args;
  args.reserve(tokens.size());
  for (const auto & t : tokens) {
    args.push_back(t.c_str());
  }

  // Try and initialize survive with the arguments supplied.
  actx_ = survive_simple_init(args.size(), const_cast<char **>(args.data()));
  if (actx_ == nullptr) {
    // Without a context there is nothing to run: fail the construction, so the
    // process exits (node.cpp) and a launch file with respawn=True retries,
    // instead of idling with no worker thread.
    _singleton = nullptr;
    throw std::runtime_error(
            "could not initialize the libsurvive context with driver_args '" + driver_args + "'");
  }

  // Lock the session's calibration in place once a monitor judges it converged.
  freeze_service_ = this->create_service<std_srvs::srv::Trigger>(
    "freeze_calibration",
    std::bind(&Component::freeze_calibration, this, std::placeholders::_1, std::placeholders::_2));

  // Setup callback for reading IMU data.
  SurviveContext * ctx = survive_simple_get_ctx(actx_);
  install_imu_hook(ctx);

  // Capture the smoothed optical residual via the datalog hook; it is exposed on
  // no other interface. Installing the hook makes every SV_DATA_LOG site fire the
  // callback, so the callback rejects non-matching series cheaply (see datalog_func).
  if (capture_light_residual_) {
    survive_install_datalog_fn(ctx, datalog_func);
  }
  _prev_sweep_fn = survive_install_sweep_fn(ctx, sweep_func);
  _prev_sweep_angle_fn = survive_install_sweep_angle_fn(ctx, sweep_angle_func);
  _prev_disconnect_fn = survive_install_disconnect_fn(ctx, disconnect_func);

  // Initialize the survive thread.
  survive_simple_start_thread(actx_);

  // Start the work thread
  start_mono_s_ = mono_now();
  worker_thread_ = std::thread(&Component::work, this);
}

Component::~Component()
{
  RCLCPP_INFO(this->get_logger(), "Cleaning up.");
  stopping_ = true;
  if (worker_thread_.joinable()) {
    worker_thread_.join();
  }

  RCLCPP_INFO(this->get_logger(), "Shutting down libsurvive driver");
  if (actx_) {
    survive_simple_close(actx_);
  }

  RCLCPP_INFO(this->get_logger(), "Clearing singleton instance");
  _singleton = nullptr;
}

rclcpp::Time Component::get_ros_time(const std::string & /*str*/, FLT timecode)
{
  return rclcpp::Time() + rclcpp::Duration(std::chrono::duration<double>(timecode));
}

void Component::record_light_residual(const std::string & serial, double value)
{
  std::lock_guard<std::mutex> lock(quality_mutex_);
  light_residuals_[serial] = value;
}

double Component::mono_now()
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

// Caller holds health_mutex_.
TrackingHealth & Component::health_for(const std::string & serial)
{
  auto found = health_.find(serial);
  if (found == health_.end()) {
    found = health_.emplace(
      serial, TrackingHealth(0.5, imu_only_after_s_, pose_stale_after_s_)).first;
  }
  return found->second;
}

void Component::record_sweep_hit(const std::string & serial, int lh)
{
  std::lock_guard<std::mutex> lock(health_mutex_);
  health_for(serial).on_hit(lh, mono_now());
}

void Component::record_solved_sweep(const std::string & serial, int lh)
{
  std::lock_guard<std::mutex> lock(health_mutex_);
  health_for(serial).on_solved_sweep(lh, mono_now());
}

void Component::record_light_integrated(const std::string & serial)
{
  std::lock_guard<std::mutex> lock(health_mutex_);
  health_for(serial).on_light_integrated(mono_now());
}

void Component::record_imu(const std::string & serial)
{
  std::lock_guard<std::mutex> lock(health_mutex_);
  health_for(serial).on_imu(mono_now());
}

void Component::record_disconnect(const std::string & serial)
{
  RCLCPP_WARN(
    this->get_logger(), "%s: libsurvive closed the device (unplugged, USB reset or reopen); "
    "a replugged device comes back as a new device with the same serial",
    serial.empty() ? "(no serial yet)" : serial.c_str());
}

std::map<std::string, Component::TrackerState> Component::tracker_states()
{
  std::map<std::string, TrackerState> states;
  // libsurvive frees a destroyed device's SurviveObject on its poll thread; the
  // simple API forgets it under this lock first (patches/0020), so while we hold
  // it an object we get back cannot be freed under us.
  survive_simple_lock(actx_);
  for (const SurviveSimpleObject * it = survive_simple_get_first_object(actx_); it != nullptr;
    it = survive_simple_get_next_object(actx_, it))
  {
    const auto type = survive_simple_object_get_type(it);
    if (type != SurviveSimpleObject_OBJECT && type != SurviveSimpleObject_HMD) {
      continue;  // lighthouses, external and not yet configured objects
    }
    const char * serial_c = survive_simple_serial_number(it);
    if (serial_c == nullptr || serial_c[0] == '\0') {
      continue;
    }
    TrackerState state;
    if (const SurviveObject * so = survive_simple_get_survive_object(it)) {
      state.connected = true;
      state.pose_confidence = so->poseConfidence;
      state.charging = so->charging;
      state.charge = static_cast<int>(so->charge);
      state.relocks = static_cast<int>(so->stats.light_relocks);
    }
    auto found = states.find(serial_c);
    if (found == states.end()) {
      states.emplace(serial_c, state);
    } else if (state.connected) {
      found->second = state;  // a replugged device: the live one wins
    }
  }
  survive_simple_unlock(actx_);
  return states;
}

void Component::exit_for_respawn(int exit_code, const std::string & why)
{
  RCLCPP_FATAL(
    this->get_logger(), "%s; exiting with status %d so the launch file (respawn=True) starts "
    "a fresh process", why.c_str(), exit_code);
  // Flush every stdio stream (ROS console output, libsurvive's --record file)
  // and leave immediately: tearing rclcpp/libsurvive down from the worker
  // thread is not worth the risk, the point is a clean re-enumeration.
  std::fflush(nullptr);
  std::_Exit(exit_code);
}

void Component::check_watchdogs()
{
  const RestartPolicy policy{
    wedge_restart_after_s_, wedge_restart_min_relocks_, device_lost_restart_after_s_};
  if (policy.wedge_after_s <= 0.0 && policy.device_lost_after_s <= 0.0) {
    return;
  }
  const auto states = tracker_states();
  std::vector<TrackerWatch> trackers;
  {
    std::lock_guard<std::mutex> lock(health_mutex_);
    const double now = mono_now();
    // Every tracker heard from in this process, listed or not: one whose device
    // libsurvive closed is still watched for its IMU coming back.
    for (auto & [serial, h] : health_) {
      TrackerWatch t;
      t.serial = serial;
      const auto state = states.find(serial);
      t.connected = state != states.end() && state->second.connected;
      t.relocks = t.connected ? state->second.relocks : 0;
      t.health = h.snapshot(now);
      trackers.push_back(t);
    }
  }
  const RestartDecision decision = restart_due(trackers, mono_now() - start_mono_s_, policy);
  if (decision.exit_code != 0) {
    exit_for_respawn(decision.exit_code, decision.serial + ": " + decision.reason);
  }
}

void Component::publish_imu(const sensor_msgs::msg::Imu & msg)
{
  if (imu_publisher_) {
    imu_publisher_->publish(msg);
  }
}

namespace
{
void add_kv(
  diagnostic_msgs::msg::DiagnosticStatus & status, const std::string & key,
  const std::string & value)
{
  diagnostic_msgs::msg::KeyValue kv;
  kv.key = key;
  kv.value = value;
  status.values.push_back(kv);
}

std::string num(double value)
{
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.6g", value);
  return std::string(buf);
}
}  // namespace

FreezeOutcome freeze_calibration_now(
  SurviveContext * ctx, int expected_lighthouses, const std::string & marker_file)
{
  FreezeOutcome out;
  // The context lock, not the simple API's poll_mutex: the posers, the global
  // scene solver and the lighthouse filter update ctx->bsd and the lighthouse
  // config under it, and the hooks take poll_mutex inside it, so holding both
  // here in the other order could deadlock.
  survive_get_ctx_lock(ctx);
  std::string unsolved;
  for (int i = 0; i < ctx->activeLighthouses; ++i) {
    const BaseStationData & bsd = ctx->bsd[i];
    if (bsd.PositionSet && bsd.OOTXSet) {
      ++out.solved;
    } else if (bsd.OOTXSet) {
      unsolved += std::format(
        "{}LHB-{:X} (channel {})", unsolved.empty() ? "" : ", ", bsd.BaseStationID,
        static_cast<int>(bsd.mode));
    }
  }
  if (survive_calibration_frozen(ctx)) {
    out.success = true;
    out.message = std::format(
      "already frozen ({} base stations solved): nothing changed", out.solved);
  } else if (out.solved == 0) {
    out.message = "not frozen: no base station is solved yet";
  } else if (expected_lighthouses > 0 && out.solved < expected_lighthouses) {
    out.message = std::format(
      "not frozen: only {} of the {} expected base stations are solved{}{}", out.solved,
      expected_lighthouses, unsolved.empty() ? "" : "; seen but not solved: ", unsolved);
  } else if (!survive_calibration_freeze(ctx)) {
    out.message = "not frozen: the calibration file could not be written";
  } else {
    out.success = true;
    out.froze = true;
    out.message = std::format(
      "calibration saved and frozen with {} base stations solved", out.solved);
  }
  survive_release_ctx_lock(ctx);

  // The error_code overload: an exists() that throws (EACCES) would escape the
  // service callback and kill the node. If it cannot tell, write the marker.
  std::error_code marker_error;
  if (out.success && !marker_file.empty() &&
    (out.froze || !std::filesystem::exists(marker_file, marker_error)))
  {
    const auto t = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
    char stamp[32];
    std::strftime(stamp, sizeof(stamp), "%Y-%m-%dT%H:%M:%S", std::localtime(&t));
    if (write_file_atomically(marker_file, std::string("frozen ") + stamp + "\n")) {
      if (!out.froze) {
        out.message += "; wrote the missing calibration marker";
      }
    } else {
      out.success = false;
      out.message += std::format(
        "; but the calibration marker {} could not be written, so a respawn in this "
        "session would solve the calibration from scratch again", marker_file);
    }
  }
  if (marker_error && !out.success) {
    out.message += std::format(" (cannot check the marker: {})", marker_error.message());
  }
  return out;
}

void Component::freeze_calibration(
  const std::shared_ptr<std_srvs::srv::Trigger::Request>/*request*/,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  const FreezeOutcome outcome = freeze_calibration_now(
    survive_simple_get_ctx(actx_), expected_lighthouses_, calibration_marker_file_);
  response->success = outcome.success;
  response->message = outcome.message;
  if (outcome.success) {
    RCLCPP_INFO(this->get_logger(), "freeze_calibration: %s", response->message.c_str());
  } else {
    RCLCPP_WARN(this->get_logger(), "freeze_calibration: %s", response->message.c_str());
  }
}

void Component::publish_diagnostics()
{
  diagnostic_msgs::msg::DiagnosticArray array;
  array.header.stamp = this->now();
  array.header.frame_id = tracking_frame_;

  SurviveContext * ctx = survive_simple_get_ctx(actx_);

  // Snapshot every tracker's light health once, under the lock, then build the
  // message lock-free. Lighthouse rows sum the per-tracker counts.
  std::map<std::string, TrackingHealth::Snapshot> health;
  {
    std::lock_guard<std::mutex> lock(health_mutex_);
    const double now = mono_now();
    for (auto & [serial, h] : health_) {
      health[serial] = h.snapshot(now);
    }
  }
  std::array<int, TrackingHealth::kMaxLighthouses> lh_hits{};
  std::array<int, TrackingHealth::kMaxLighthouses> lh_solved{};
  for (const auto & [serial, snap] : health) {
    for (std::size_t lh = 0; lh < TrackingHealth::kMaxLighthouses; ++lh) {
      lh_hits[lh] += snap.hits[lh];
      lh_solved[lh] += snap.solved[lh];
    }
  }

  // Lighthouse slot index -> serial, for the per-lighthouse breakdown on tracker rows.
  std::map<int, std::string> lh_serials;
  for (const SurviveSimpleObject * it = survive_simple_get_first_object(actx_); it != nullptr;
    it = survive_simple_get_next_object(actx_, it))
  {
    if (survive_simple_object_get_type(it) == SurviveSimpleObject_LIGHTHOUSE) {
      const BaseStationData * bsd = survive_simple_get_bsd(it);
      const char * serial_c = survive_simple_serial_number(it);
      if (bsd != nullptr && serial_c != nullptr) {
        lh_serials[static_cast<int>(bsd - ctx->bsd)] = serial_c;
      }
    }
  }

  for (const SurviveSimpleObject * it = survive_simple_get_first_object(actx_); it != nullptr;
    it = survive_simple_get_next_object(actx_, it))
  {
    if (survive_simple_object_get_type(it) != SurviveSimpleObject_LIGHTHOUSE) {
      continue;
    }
    const char * serial_c = survive_simple_serial_number(it);
    const std::string serial = serial_c ? serial_c : "";

    diagnostic_msgs::msg::DiagnosticStatus status;
    status.hardware_id = serial;
    status.name = "libsurvive/lighthouse/" + serial;
    // bsd->* are read directly from libsurvive's internal
    // state while its worker thread may be writing them — non-atomic reads that
    // can tear on the FLT arrays. Accepted for diagnostics: the values are only
    // ever advisory here, never used for control, and a torn sample self-corrects
    // on the next publish.
    BaseStationData * bsd = survive_simple_get_bsd(it);
    if (bsd == nullptr) {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      status.message = "no base station data";
    } else {
      const int idx = static_cast<int>(bsd - ctx->bsd);
      const bool calibrated = bsd->PositionSet && bsd->OOTXSet;
      const bool in_window =
        idx >= 0 && static_cast<std::size_t>(idx) < TrackingHealth::kMaxLighthouses;
      const int hits = in_window ? lh_hits[idx] : 0;
      const int solved = in_window ? lh_solved[idx] : 0;
      status.level = calibrated ?
        diagnostic_msgs::msg::DiagnosticStatus::OK :
        diagnostic_msgs::msg::DiagnosticStatus::WARN;
      status.message = calibrated ? "calibrated" : "calibrating";
      if (bsd->ootx_conflict_count > 0) {
        // A foreign base station shares this channel (see patches/): the stored
        // calibration was protected, but every sweep on the channel is now
        // ambiguous, so tracking through this lighthouse is unreliable.
        status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
        status.message = std::format(
          "channel {} conflict: foreign base station LHB-{:08X} seen {} times; "
          "stored calibration kept (record mode)",
          static_cast<int>(bsd->mode), bsd->ootx_conflict_id, bsd->ootx_conflict_count);
      }
      add_kv(status, "position_set", bsd->PositionSet ? "true" : "false");
      add_kv(status, "ootx_set", bsd->OOTXSet ? "true" : "false");
      add_kv(status, "ootx_checked", bsd->OOTXChecked ? "true" : "false");
      add_kv(status, "disabled", bsd->disable ? "true" : "false");
      add_kv(status, "base_station_id", std::to_string(bsd->BaseStationID));
      add_kv(status, "mode", std::to_string(static_cast<int>(bsd->mode)));
      add_kv(status, "confidence", num(bsd->confidence));
      // variance is a SurviveAxisAnglePose: Pos[3] followed by AxisAngleRot[3],
      // i.e. 6 contiguous FLTs (3 position + 3 axis-angle rotation variances),
      // matching the 6-DOF layout in config.json. Not a quaternion pose.
      const FLT * var = &bsd->variance.Pos[0];
      add_kv(
        status, "variance",
        num(var[0]) + " " + num(var[1]) + " " + num(var[2]) + " " +
        num(var[3]) + " " + num(var[4]) + " " + num(var[5]));
      add_kv(status, "hits_500ms", std::to_string(hits));
      add_kv(status, "solved_sweeps_500ms", std::to_string(solved));
      add_kv(status, "visible", solved > 0 ? "true" : "false");
      add_kv(
        status, "ootx_conflict_id",
        bsd->ootx_conflict_count > 0 ? std::format("LHB-{:08X}", bsd->ootx_conflict_id) : "");
      add_kv(status, "ootx_conflict_count", std::to_string(bsd->ootx_conflict_count));
    }
    array.status.push_back(status);
  }

  // Tracker rows. A tracker whose device libsurvive closed (unplugged, USB reset)
  // keeps a row at ERROR, with connected=false, until it is replugged; those rows
  // come first, so a consumer that keeps the last tracker row keeps a live one.
  const auto states = tracker_states();
  const bool frozen = survive_calibration_frozen(ctx);
  for (const bool connected : {false, true}) {
    for (const auto & [serial, state] : states) {
      if (state.connected != connected) {
        continue;
      }
      diagnostic_msgs::msg::DiagnosticStatus status;
      status.hardware_id = serial;
      status.name = "libsurvive/tracker/" + serial;

      // record_light_residual() keys by so->serial_number (datalog thread), and
      // survive_simple_serial_number() returns that same field for trackers, so
      // `serial` is the identical key — use it for a single, consistent source.
      double residual = std::nan("");
      {
        std::lock_guard<std::mutex> lock(quality_mutex_);
        const auto found = light_residuals_.find(serial);
        if (found != light_residuals_.end()) {
          residual = found->second;
        }
      }

      TrackingHealth::Snapshot snap;
      const auto hs = health.find(serial);
      if (hs != health.end()) {
        snap = hs->second;
      }
      // Since this tracker's pose was last broadcast, on the steady clock.
      // Infinity until the first pose.
      const double pose_age_s = snap.pose_age_s;
      if (!state.connected) {
        snap.pose_source = "none";
        status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
        status.message = "disconnected: libsurvive closed the device (unplugged or USB reset)";
      } else if (snap.pose_source == "light") {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
        status.message = "tracking";
      } else if (snap.pose_source == "imu_only") {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
        status.message = std::format(
          "no light for {:.1f} s: pose is IMU dead-reckoning", snap.light_integrated_age_s);
      } else {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
        status.message = std::format("no pose for {:.1f} s", pose_age_s);
      }

      // Existing keys first, unchanged: downstream monitors parse them by name.
      add_kv(status, "pose_confidence", num(state.pose_confidence));
      add_kv(status, "light_residual", num(residual));
      add_kv(status, "pose_age_s", num(pose_age_s));
      add_kv(status, "charging", state.charging ? "true" : "false");
      add_kv(status, "charge_percent", std::to_string(state.charge));

      add_kv(status, "light_age_s", num(snap.light_age_s));
      add_kv(status, "light_integrated_age_s", num(snap.light_integrated_age_s));
      add_kv(status, "lighthouses_visible", std::to_string(snap.lighthouses_visible));
      add_kv(status, "pose_source", snap.pose_source);
      add_kv(status, "light_relocks", std::to_string(state.relocks));
      add_kv(status, "wedge_restart_after_s", num(wedge_restart_after_s_));
      add_kv(status, "calibration_frozen", frozen ? "true" : "false");
      add_kv(status, "hit_age_s", num(snap.hit_age_s));
      std::string hits_s;
      std::string solved_s;
      for (const auto & [idx, lh_serial] : lh_serials) {
        if (idx < 0 || static_cast<std::size_t>(idx) >= TrackingHealth::kMaxLighthouses) {
          continue;
        }
        hits_s += std::format("{}{}={}", hits_s.empty() ? "" : " ", lh_serial, snap.hits[idx]);
        solved_s +=
          std::format("{}{}={}", solved_s.empty() ? "" : " ", lh_serial, snap.solved[idx]);
      }
      add_kv(status, "lh_hits_500ms", hits_s);
      add_kv(status, "lh_solved_500ms", solved_s);
      add_kv(status, "connected", state.connected ? "true" : "false");
      add_kv(status, "imu_age_s", num(snap.imu_age_s));
      add_kv(status, "device_lost_restart_after_s", num(device_lost_restart_after_s_));
      add_kv(status, "poses_published", std::to_string(snap.poses_published));
      add_kv(status, "pose_rate_hz", num(snap.pose_rate_hz));
      tracking_status_publisher_->publish(status);
      array.status.push_back(status);
    }
  }

  diagnostics_publisher_->publish(array);
}

void Component::publish_lighthouse_tf(const SurviveSimpleObject * lighthouse)
{
  if (!lighthouse_pose_solved(lighthouse)) {
    return;  // not solved yet: its pose is all zeros
  }
  SurvivePose pose = {};
  auto timecode = survive_simple_object_get_latest_pose(lighthouse, &pose);
  if (timecode > 0) {
    geometry_msgs::msg::TransformStamped pose_msg;
    pose_msg.header.stamp = this->get_ros_time("lighthouse", timecode);
    pose_msg.header.frame_id = tracking_frame_;
    pose_msg.child_frame_id = survive_simple_serial_number(lighthouse);
    ros_from_pose(&pose_msg.transform, pose);
    tf_static_broadcaster_->sendTransform(pose_msg);
  }
}

void Component::handle_event(const SurviveSimpleEvent & event)
{
  switch (event.event_type) {
    // TYPE: Pose update. A lighthouse's pose changed: re-send its static
    // transform now rather than at the next lighthouse_rate tick.
    case SurviveSimpleEventType_PoseUpdateEvent: {
        const struct SurviveSimplePoseUpdatedEvent * pose_event =
          survive_simple_get_pose_updated_event(&event);
        if (survive_simple_object_get_type(pose_event->object) ==
          SurviveSimpleObject_LIGHTHOUSE)
        {
          publish_lighthouse_tf(pose_event->object);
          break;
        }
        SurvivePose pose = {};
        const FLT timecode = survive_simple_object_get_latest_pose(pose_event->object, &pose);
        // Publish the latest pose, once: a pose already sent is not sent again.
        FLT & last_timecode = last_pose_timecode_[pose_event->object];
        if (timecode > 0 && timecode != last_timecode) {
          last_timecode = timecode;
          geometry_msgs::msg::TransformStamped pose_msg;
          pose_msg.header.stamp = this->get_ros_time("tracker", timecode);
          pose_msg.header.frame_id = tracking_frame_;
          pose_msg.child_frame_id = survive_simple_serial_number(pose_event->object);
          ros_from_pose(&pose_msg.transform, pose);
          tf_broadcaster_->sendTransform(pose_msg);
          // Pose freshness on the steady clock, at publish time.
          {
            std::lock_guard<std::mutex> lock(health_mutex_);
            health_for(pose_msg.child_frame_id).on_pose(mono_now());
          }
        }
        break;
      }

    // TYPE: Button update
    case SurviveSimpleEventType_ButtonEvent: {
        const struct SurviveSimpleButtonEvent * button_event = survive_simple_get_button_event(
          &event);
        auto obj = button_event->object;
        sensor_msgs::msg::Joy joy_msg;
        // The device may have been destroyed since the event was queued:
        // read it under the simple API's lock, and only while it is alive
        // (patches/0020).
        survive_simple_lock(actx_);
        const bool alive = survive_simple_get_survive_object(obj) != nullptr;
        if (alive) {
          joy_msg.header.frame_id = survive_simple_serial_number(obj);
          joy_msg.axes.resize(SURVIVE_MAX_AXIS_COUNT * 2);
          joy_msg.buttons.resize(SURVIVE_BUTTON_MAX * 2);
          int64_t mask = survive_simple_object_get_button_mask(obj);
          mask |= (survive_simple_object_get_touch_mask(obj) << SURVIVE_BUTTON_MAX);
          for (int i = 0; i < SURVIVE_MAX_AXIS_COUNT * 2; i++) {
            joy_msg.axes[i] =
              static_cast<float>(survive_simple_object_get_input_axis(obj, (enum SurviveAxis)i));
          }
          for (int i = 0; i < mask && i < static_cast<int>(joy_msg.buttons.size()); i++) {
            joy_msg.buttons[i] = (mask >> i) & 1;
          }
        }
        survive_simple_unlock(actx_);
        if (alive) {
          joy_msg.header.stamp = this->get_ros_time("button", button_event->time);
          joy_publisher_->publish(joy_msg);
        }
        break;
      }

    // TYPE: Configuration update
    case SurviveSimpleEventType_ConfigEvent: {
        const struct SurviveSimpleConfigEvent * config_event = survive_simple_get_config_event(
          &event);
        // cfg points into the device's SurviveObject, which libsurvive
        // frees when the device goes away; the simple API sets it to NULL
        // for a queued event (patches/0020), and holding its lock while the
        // object is alive keeps it valid for the copy.
        diagnostic_msgs::msg::KeyValue cfg_msg;
        survive_simple_lock(actx_);
        const bool alive = config_event->cfg != nullptr &&
          survive_simple_get_survive_object(config_event->object) != nullptr;
        if (alive) {
          cfg_msg.key = survive_simple_serial_number(config_event->object);
          cfg_msg.value = config_event->cfg;
        }
        survive_simple_unlock(actx_);
        if (alive) {
          cfg_publisher_->publish(cfg_msg);
        }
        break;
      }

    // TYPE: Device add event
    case SurviveSimpleEventType_DeviceAdded: {
        const struct SurviveSimpleObjectEvent * object_event = survive_simple_get_object_event(
          &event);
        RCLCPP_INFO(
          this->get_logger(), "A new device %s was added at time %lf",
          survive_simple_serial_number(object_event->object),
          this->get_ros_time("connect", object_event->time).seconds()
        );
        break;
      }

    // TYPE: no-op
    case SurviveSimpleEventType_None: {
        break;
      }

    // We should never get here.
    default:
      RCLCPP_WARN(this->get_logger(), "Unknown event");
      break;
  }
}

void Component::work()
{
  RCLCPP_INFO(this->get_logger(), "Start listening for events..");

  bool running = true;
  while (running && rclcpp::ok() && !stopping_) {
    // Wait (100 ms at most) for libsurvive to signal anything, then handle all
    // of it: every queued event, then the latest pose of every object with an
    // update. One event per wake-up starved the trackers later in libsurvive's
    // list, since its pose updates are served first-flagged-first.
    survive_simple_wait_for_update(actx_);
    running = drain_simple_events(
      actx_, [this](const SurviveSimpleEvent & event) {handle_event(event);});

    // Re-send every solved lighthouse's static transform every lighthouse_rate
    // seconds. This and the gates below run on the steady clock: a wall-clock
    // step back (chrony) used to silence them for as long as the step.
    const double mono_s = mono_now();
    if (lighthouse_gate_.due(mono_s)) {
      for (const SurviveSimpleObject * it = survive_simple_get_first_object(actx_); it != 0;
        it = survive_simple_get_next_object(actx_, it))
      {
        if (survive_simple_object_get_type(it) == SurviveSimpleObject_LIGHTHOUSE) {
          publish_lighthouse_tf(it);
        }
      }
    }

    // Publish diagnostics at a decimated rate. survive_simple_wait_for_update()
    // wakes at least every 100 ms (its condvar timeout) even when no events
    // arrive, so a stalled/lost tracker still gets diagnostics published at up
    // to ~10 Hz — reporting the degradation (rising pose_age_s) rather than
    // looking like a dead node. A diagnostics_rate above ~10 Hz is therefore
    // capped by that wake interval during event starvation.
    if (publish_diagnostics_ && diagnostics_rate_ > 0.0 && diagnostics_gate_.due(mono_s)) {
      publish_diagnostics();
    }

    // Restart watchdogs, at most every 100 ms and whatever publish_diagnostics says.
    if (watchdog_gate_.due(mono_s)) {
      check_watchdogs();
    }
  }

  // The loop ends when ROS shuts down, when the node is destroyed, or when
  // libsurvive's poll thread stopped: any SV_ERROR (an unknown lightcap report,
  // a transfer that cannot be submitted on a reopen, ...) makes survive_poll
  // fail and the simple API report Shutdown. Nothing is tracked from then on,
  // and a process that keeps spinning is never respawned: leave, loudly.
  if (rclcpp::ok() && !stopping_) {
    SurviveContext * ctx = survive_simple_get_ctx(actx_);
    exit_for_respawn(
      kLibsurviveStoppedExitCode,
      std::format(
        "libsurvive stopped (error {}): its poll thread exited, no tracker is tracked any more",
        static_cast<int>(ctx->currentError)));
  }
}

}  // namespace libsurvive_ros2

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(libsurvive_ros2::Component)
