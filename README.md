# libsurvive_ros2
**A Steam-free driver for republishing Lighthouse 1.0 and 2.0 pose and sensor data to ROS2**

[![CI Status](https://circleci.com/gh/asymingt/libsurvive_ros2.svg?style=svg)](https://app.circleci.com/pipelines/github/asymingt/libsurvive_ros2)

This is a lightweight ROS2 wrapper around the [libsurvive](https://github.com/cntools/libsurvive) project, which provides a set of drivers for 6DoF rigid body tracking using SteamVR 1.0 and 2.0 hardware. It also listens for inertial, button, configuration and device connection events, and forwards these to various topics.

This hardware is particularly useful to robotics projects, because it provides a cost effective method of obtaining ground truth with a positional accuracy typically in the sub-centimeter, sub-degree range. The final accuracy of course depends on the tracking volume, base station number and placement and level of occlusion, as well as calibration quality.

The driver in this repo is largely based on the ROS1 driver [here](https://github.com/cntools/libsurvive/tree/master/tools/ros_publisher). It has been migrated to ROS2, and refactored slightly -- we use a thread to manage the blocking interaction with libsurvive, so that it doesn't lock the ROS2 callback queue and prevent messages from propagating correctly.

When you build this code `cmake` will checkout and build the latest stable release of `libsurvive` and link against this library for you. This is to avoid having to discover it through pkg-config, and ensures that you are using a version that has been tested and is known to work well with ROS2.

Progress:

- [x] code ported
- [x] documentation added
- [x] foxglove example
- [x] test imu callback
- [x] test connect callback
- [x] fix timestamp errors
- [x] fix button callback (only works on Tracker 2.0 wirelessly via watchman)
- [x] add linting checks (nice to have)
- [ ] add unit tests
- [ ] fix composable node (not a functional blocker right now)
- [ ] convert to lifecycle node (nice to have)
- [ ] add circlce, mergify and dependebot integration

# Diagnostics, record mode and occlusion recovery (kinisi fork)

The node publishes `diagnostic_msgs/DiagnosticArray` on `diagnostics` (default 10 Hz, `diagnostics_rate`).
The tracker rows are also published one-per-message on `tracking_status` (`diagnostic_msgs/DiagnosticStatus`,
parameter `tracking_status_topic`) so a consumer that gates on tracking quality — e.g. a data recorder that
must refuse to start, or abort, an episode while the pose is IMU dead-reckoning — can subscribe to one small
topic instead of filtering the array.

Per tracker (`libsurvive/tracker/<serial>`; level OK = light-tracked, WARN = IMU dead-reckoning, ERROR = no pose
or disconnected):

| key | meaning |
|---|---|
| `pose_confidence` | libsurvive `poseConfidence` (1 / position variance); decays while no light is integrated |
| `light_residual` | smoothed optical residual (`res_error_light_avg`); only changes when light is integrated |
| `pose_age_s` | seconds since the last pose broadcast — stays small on an IMU-only pose |
| `charging`, `charge_percent` | battery |
| `light_age_s` | seconds since the last *solved* sweep from any base station (`inf` if never) |
| `light_integrated_age_s` | seconds since light was last folded into the pose filter |
| `lighthouses_visible` | base stations with a solved sweep in the last 500 ms |
| `pose_source` | `light`, `imu_only` (poses flow but nothing optical for `imu_only_after_s`, default 0.25 s) or `none` (no pose for `pose_stale_after_s`, default 0.5 s) |
| `light_relocks` | times the driver re-sent the lightcap mode switch to this device (self-heal, below) |
| `hit_age_s` | seconds since the last *raw* lightcap hit from any base station (`inf` if never); drives the wedge restart |
| `calibration_frozen` | `true` once the calibration is read-only for this process (record mode, or after `freeze_calibration`) |
| `lh_hits_500ms`, `lh_solved_500ms` | per base station `LHB-xxxx=n` raw sweep hits / solved sweeps in the last 500 ms |
| `connected` | `false` once libsurvive closed the device (unplugged, USB reset) and no device with this serial came back; the row then stays at ERROR with `pose_source=none` |
| `imu_age_s` | seconds since the last IMU sample (`inf` if never); drives the lost-device restart |
| `wedge_restart_after_s`, `device_lost_restart_after_s` | the configured restart thresholds |
| `poses_published`, `pose_rate_hz` | poses broadcast on `/tf` for this tracker since the process started, and their rate over the last 500 ms. libsurvive reports at most 250 Hz per tracker (`imu_freq`); every wake-up of the node's worker publishes the latest new pose of every tracker |

Per base station (`libsurvive/lighthouse/<serial>`): the calibration flags and variance as before, plus
`hits_500ms`, `solved_sweeps_500ms`, `visible`, and `ootx_conflict_id` / `ootx_conflict_count`. A base
station whose channel is also used by a foreign station is reported at level ERROR.

**Record mode** (`--disable-calibrate 1` in `driver_args`) now freezes the calibration for real: the config
file is never written, lighthouse poses are never nudged, and a foreign OOTX id on a configured channel is
logged and flagged instead of overwriting the stored slot (see `patches/README.md`).

**Freezing a per-session calibration.** A node launched with `--force-calibrate` solves the room from scratch;
the `freeze_calibration` service (`std_srvs/Trigger`) then writes the solve to the config file and locks it for
the rest of the process. It holds libsurvive's context lock while it checks and writes, so a solve in progress
cannot change the calibration under it. The config file is written to `<file>.tmp`, fsynced and renamed over the
old one (`patches/0021`), so a crash or power cut leaves the old file or the new one, never a truncated one; the
`calibration_marker_file` (if set) is written the same way. The service returns `success=false`, and freezes
nothing, when no base station is solved, when fewer than `expected_lighthouses` (default 0: no count required)
are, or when the file cannot be written; the message names the stations seen but not solved. It also returns
`success=false` when the calibration froze but the marker file could not be written, since a respawn would then
solve from scratch again. A calibration that is already frozen returns `success=true` with a message that starts
with `already frozen`, and writes the marker first if it is configured and missing.

**Occlusion self-heal.** A tracker that loses all light for `light_relock_timeout_s` (default 3 s) while
still reporting IMU gets the lightcap mode switch re-sent by the driver — the same USB feature report a
fresh process sends at startup. Set the parameter `<= 0` to disable. `light_relock_force_interval_s`
(default off) is a test knob that relocks periodically regardless of light.

**Unplug and replug.** libsurvive frees a device's state when it closes it (unplug, USB reset, reopen).
`patches/0020` makes libsurvive's simple API forget that state at that moment, and the node never reads it
again: the tracker's row stays, at ERROR with `connected=false`, until the tracker comes back. A replugged
tracker is a new device with the same serial, and its row replaces the old one.

**Restarts for a respawn.** Some failures only a fresh process cures. The node then logs FATAL with the reason
and exits with a non-zero status, so launch it with `respawn=True` (the kinisi UMI launch does):

| status | when |
|---|---|
| 70 | libsurvive's poll thread stopped (any libsurvive error does that, for example an unknown lightcap report or a transfer that cannot be submitted on a reopen). Always on: the node tracks nothing from then on. |
| 74 | lost device: a tracker that delivered IMU in this process has had none for `device_lost_restart_after_s` (default 10 s; `<= 0` disables) |
| 75 | wedge: see below (off by default) |
| 78 | the libsurvive context could not be created from `driver_args` (the node does not start) |

*Lost device.* A tracker that drops off the bus (`LIBUSB_TRANSFER_NO_DEVICE`, a USB port reset) or hangs is
closed and never reopened by libsurvive, and the wedge restart cannot catch it, because relocks need IMU. The
IMU streams whether or not the tracker sees light, so IMU silence means the device itself is gone. A clean
unplug counts too: software cannot tell a pulled cable from a port reset, both are `LIBUSB_TRANSFER_NO_DEVICE`.
A replug within the window cancels the restart. It costs at most one restart per vanished tracker: the
respawned process only watches trackers it has heard from, so a tracker that stays unplugged does not restart
it again, and one that is back on the bus is enumerated afresh.

**Wedge restart (last resort, off by default).** Live testing showed the mode switch alone does not recover a
wedged T20: the firmware acknowledges it (`LightcapMode 2 -> 2`) but the lightcap interface stays silent while
the IMU interface streams on. The likely cause is libsurvive dropping the lightcap endpoint's transfer after a
1 s timeout in the dark (upstream [#378](https://github.com/collabora/libsurvive/pull/378)); with that endpoint
fixed, darkness should no longer wedge a tracker, and this restart should not be needed. It is kept as a last
resort: when a tracker has seen no raw lightcap (`hit_age_s`, counted from process start if no light ever
arrived) for `wedge_restart_after_s` after at least `wedge_restart_min_relocks` (default 2) relocks, the node
exits with status 75. **It never restarts while another tracker is light-tracked**: a restart re-enumerates
every device, so it would cut a working tracker for one that may just be in the dark (a hand not in use, a
gripper face down). With every tracker dark (base stations off, all covered), it still restarts every
`wedge_restart_after_s`. Set `wedge_restart_after_s <= 0` to disable.

**Recordings, timers and topics.** `--record <path>` in `driver_args` gets a per-start stamp before the file's
extensions (`run.rec.gz` becomes `run.<YYYYmmdd-HHMMSS>.rec.gz`), so a respawn does not truncate the recording of
the run that restarted, and a `.gz` name is still compressed by libsurvive. The diagnostics, lighthouse and
watchdog timers run on the steady clock, so a wall-clock step cannot silence them. A base station's static
transform is published only once its pose is solved (an unsolved one is all zeros, which tf2 rejects). IMU
messages carry no orientation (`orientation_covariance[0] = -1`, REP 145), and the node's IMU hook passes every
sample on to the hook installed before it (the global scene solver's, while calibrating).

# Installation instructions

This has only been tested on Ubuntu 22.04 and ROS Humble, although its fairly likely to work correctly with other distributions too. Pull requests are welcome if it does not!

Before you do anything, you will need to install these udev rules and reload the subsystem.

```
sudo curl -fsSL https://raw.githubusercontent.com/cntools/libsurvive/master/useful_files/81-vive.rules \
    -o /etc/udev/rules.d/81-vive.rules
sudo udevadm control --reload-rules && udevadm trigger
```

You can now choose to build the driver natively or in a container. The benefit of launching it within a container is that it won't interfere with any pre-existing ROS installation on your machine. However, you will need docker-ce and the compose plugin for things to work.

## Devcontainer build and test (easiest for development)

You can open this project as a [Visual Studio Code Devcontainer](https://code.visualstudio.com/docs/devcontainers/containers). It will then prompt you for a target ROS distribution in the drop-down menu at the top of the IDE. When you select your desired distribution, the devcontainer engine will build a container for this ROS distribution, install our project dependencies, and compile the code. You can just open up a terminal and run:

```sh
ros@0d81683baf55:~/ros2_ws$ ros2 launch libsurvive_ros2 libsurvive_ros2.launch.py 
[INFO] [launch]: All log files can be found below /home/ros/.ros/log/2025-06-06-17-17-41-207302-0d81683baf55-2267
[INFO] [launch]: Default logging verbosity is set to INFO
[INFO] [libsurvive_ros2_node-1]: process started with pid [2304]
[libsurvive_ros2_node-1] Info: Loaded drivers: GlobalSceneSolver, HTCVive
[libsurvive_ros2_node-1] [INFO] [1749230261.309788197] [libsurvive.libsurvive_ros2_node]: Start listening for events..
[libsurvive_ros2_node-1] [INFO] [1749230261.309834518] [libsurvive.libsurvive_ros2_node]: Cleaning up.
```

Volume binding of the source tree happens with the correct permission. So, if you edit the source code in the container folder `/home/ros/ros2_ws/src/libsurvive_ros2` your changes will propagate to your host folder, where you can eventually push them upstream. It is also possible to use git within the container, but this is more complicated and not recommended.

## Containerized build and test (easiest and recommended)

Install docker and docker-compose: https://docs.docker.com/engine/install/ubuntu/

```sh
$ docker compose build
$ docker compose run libsurvive_ros2 colcon test
```

This will checkout a lightweight ROS2 rolling container, augment it with a few system dependencies, checkout and build the code and drop you into a bash shell as user `ros` at the home directory `/home/ros/ros2_ws/src`. If you'd rather build and test for ROS2 Foxy on arm64, as an example, you'd do this:

```sh
$ docker compose build --build-arg ARCH=arm64 --build-arg ROS_DISTRO=foxy
$ docker compose run libsurvive_ros2 colcon test  # optional, to test the package
```

Note that if you are building on a different architecture than the host you must follow the docker/QEMU installation instructions here before running the command above. Here is a link to a document outlining how this is done: https://docs.nvidia.com/datacenter/cloud-native/playground/x-arch.html

## Native build and test (not recommended)

You'll need ROS2 installed: https://docs.ros.org/en/humble/Installation.html

You'll also need to follow the instructions here: 

```sh
sudo apt-get install build-essential \
    cmake \
    freeglut3-dev \
    liblapacke-dev \
    libopenblas-dev \
    libpcap-dev \
    libusb-1.0-0-dev \
    libx11-dev \
    zlib1g-dev
```

Finally source ROS2, create a workspace, checkout, compile and test:

```sh
$ mkdir ~/ros2_ws/src
$ cd  ~/ros2_ws/src
$ git clone https://github.com/asymingt/libsurvive_ros2.git
$ cd ..
$ rosdep update
$ rosdep install --from-paths src --ignore-src -r -y
$ colcon build
$ colcon test  # optional, to test the package
$ source install/setup.bash
```

# Running the code

To run the driver on containerized installations do the following:

```sh
$ docker compose up
```

Alternatively, to run the driver on native installations run the following:

```sh
$ ros2 launch libsurvive_ros2 libsurvive_ros2.launch.py rosbridge:=true
```

There are three launch arguments to `libsurvive_ros2.launch.py` to help get up and running:

- `namespace = string (default: 'libsurvive')` : This is the namespace on which to add the extra topics for sensor data.
- `record = boolean (default: false)` : Start a `ros2 bag record` to save `/tf` and `/tf_static` topics to a ros bag in the ROS2 log directory for the current launch ID as `libsurvive.bag`.
- `foxbridge = boolean (default: false)` : Starts a `foxglove_bridge` to push data over a websocket at point 8765 (high performance).
- `rosbridge = boolean (default: false)` : Starts a `rosbridge_server` and `rosapi` node to push data over a websocket at 9090 (more flexible).
- `composable = boolean (default: false)`: For advanced users only -- it shows how to load the component-based version of the code to get zero-copy IPC between it and other composable nodes. 

# Example visualization with Foxglove

After launch the stack (with `rosbridge:=true`), navigate to [this Foxglove link](https://studio.foxglove.dev/?ds=rosbridge-websocket&ds.url=ws%3A%2F%2Flocalhost%3A9090
) and you should see the data streaming:

![alt text](doc/foxglove.png)

Now move the tracker around and you should see its corresponding transform move around inn the user interface.

# Common questions

- **I don't see any data streaming** Examine the console log. If you see a LIBUSB error, chances are high that you either haven't installed the udev rules, or you haven't mounted the /dev/bus/usb volume correctly into the docker container.

- **How do I configure this for my specific tracker ID?** There's no need -- the libsurvive driver will enumerate all devices, query their ID and publish this ID as the transform name using the TF2 standard topic `/tf`. Base station positions change less frequently, and so they are published at a lowe rate on `/tf_static`.

- **The base stations locations are not where I'd expect them to be** -- The calibration phase of libsurvive works out the relative location of the base stations. It has no idea of their orientation with respect to the room. To fix this, you will need to write your own static transform broadcaster to provide the relationship between your world frame and the `libsurvive_world` frame.

- **In need to send extra arguments to the driver** -- Have a look at the `libsurvive_ros2.launch.py` file, and particularly at the `parameters` variable. You should probably be writing your own launch file, and you can include custom modifications for your specific tracking setup by changing the parameters you pass to the driver.



