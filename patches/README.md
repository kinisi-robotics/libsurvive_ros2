# libsurvive patch series

CMake fetches upstream [cntools/libsurvive](https://github.com/cntools/libsurvive)
at the pinned commit in `CMakeLists.txt` and applies these patches in order
(`git apply`, after resetting the checkout to the pin, so the step is idempotent).

| Patch | Origin | Why we carry it |
|---|---|---|
| `0001-kalman-cap-process-noise-dt…` | upstream `bf27b41` | Bounds the Kalman process-noise growth on IMU gaps (t^7 blow-up → NaN filter). Upstream says it fixes tracker freezes on blackout recovery. Cherry-picked as low-risk hardening; not shown to be *our* wedge. |
| `0002-variance_measure_add-skip-non-finite…` | upstream `d63f79f` | A non-finite optical sample used to `assert()` and kill the process mid-config-write, corrupting the calibration file. |
| `0003-kinisi-freeze-calibration…` | ours | Three changes, see below. |
| `0004-kinisi-survive_calibration_freeze…` | ours | `survive_calibration_freeze(ctx)`: write the config once, then set `disable-calibrate` at runtime so a session can solve from scratch (`--force-calibrate`, tripods move between sessions) and lock the result in without a restart. Used by the node's `freeze_calibration` service. |
| `0005-kinisi-sparse-lighthouse-config-slots…` | ours | A sparse config file (`lighthouse0,1,3,4,5`, no `lighthouse2` — `config_save` writes only slots with OOTX, `config_read_lighthouse` matches a group to its own index) stalled calibration forever: the load loop *counted* entries into `activeLighthouses` although every consumer uses it as an index *bound*, so the station above the hole was invisible and the hole (mode `0xFF`, no OOTX) made `poser_mpfit` / the global scene solver wait for OOTX that never comes, while the simple API published it as a phantom `LHB-0`. Now the load loop tracks the highest slot (as `survive_get_bsd_idx` already does at runtime), the OOTX wait loops skip unpopulated slots, and no simple-API object is created for one. `config_save` is unchanged, so dense files keep their on-disk format. |
| `0006-driver_vive-clear_halt-before-submit_transfer…` | upstream [`08b0d8c`](https://github.com/collabora/libsurvive/commit/08b0d8c7130c464a3d702c42165021114c2b8f7d) | An endpoint left halted made the first submit on open, reopen or replug fail with `LIBUSB_ERROR_PIPE`; that `SV_ERROR` stops libsurvive's poll thread for good while the node stays up. |
| `0007-driver_vive-downgrade-unknown-lightcap-report…` | upstream [`3388071`](https://github.com/collabora/libsurvive/commit/33880717300ea94ac4b6224389fbd0fc771ea425) | An unknown lightcap report id (e.g. after a tracker firmware update) was an `SV_ERROR`, which stops the poll thread the same way. Now a warning. |
| `0008-driver_vive.libusb.h-handle_transfer-do-not-free…` | upstream PR [#383](https://github.com/collabora/libsurvive/pull/383) (`f427c46`, continues [#372](https://github.com/collabora/libsurvive/pull/372)), not merged | Any failed transfer (unplug, USB glitch, hub TT saturation) freed a transfer that had just been resubmitted: an abort in libusb ([#382](https://github.com/collabora/libsurvive/issues/382), on a Jetson), or silent memory corruption in our `-DNDEBUG` Bazel build. Also counts each error once (the retry budget was 5, not 10). |
| `0009-driver_vive.libusb.h-survive_disconnect_device-defer…` | upstream PR [#383](https://github.com/collabora/libsurvive/pull/383) (`d858c63`), not merged | Closing the device from inside the transfer callback re-entered libusb while it held the transfer's locks. The close now runs from the poll loop (`request_disconnect`). |
| `0010-driver_vive-resubmit-timed-out-transfers…` | ours, based on upstream PR [#378](https://github.com/collabora/libsurvive/pull/378), not merged | **The likely root cause of the total-occlusion wedge.** A timed-out transfer was never resubmitted, so ~1 s of total occlusion stopped a wired tracker's lightcap endpoint for the rest of the process while its IMU kept streaming. Timed-out transfers are now resubmitted. Unlike #378, timeouts on endpoints that are silent in normal use (wired lightcap, buttons) do not count toward the 3-strike "Device turned off" reopen; the IMU endpoint keeps it. A resubmit that fails closes and reopens the device rather than leaving it running without that endpoint. Also clears the halt before retrying a `STALL` (from #378). |
| `0011-test_cases-cover-the-libusb-transfer-callback…` | ours | `src/test_cases/driver_vive_transfer_test.c` + `mock_libusb.c`: drives `handle_transfer()` and the poll loop's deferred close (`survive_vive_usb_poll`) for a wired tracker against a fake libusb and checks 0006–0010. Not built by this package's CMake (libsurvive's `ENABLE_TESTS` is off); kinisi_ros builds and runs it with Bazel. |
| `0012-poser_mpfit.c-solve_global_scene-early-out…` | upstream [`721a58d`](https://github.com/collabora/libsurvive/commit/721a58d27cb4c0036848ca7120ab41dbff643c87) | A global scene solve with no usable reference object read `scenes[-1]`. |
| `0013-solve_global_scene-treat-MP_MAXITER…` | upstream [`2f4303c`](https://github.com/collabora/libsurvive/commit/2f4303c76f53be1919d89d801172fddd7b09aa7a) ([#354](https://github.com/collabora/libsurvive/pull/354)) | An unconverged global solve (iteration limit hit) was accepted; with the per-session freeze it could become the frozen calibration. |
| `0014-mp_fdjac2-guard-non-finite-numerical-derivatives…` | upstream [`1b9cef6`](https://github.com/collabora/libsurvive/commit/1b9cef68dbd4daac6f94b765df08da2446cca15f) ([#364](https://github.com/collabora/libsurvive/pull/364)), adapted | A non-finite finite-difference derivative (only an `assert`, gone with `-DNDEBUG`) could spin the poser at full CPU. Adapted to apply without upstream `0ee549c`, which is not carried (see the patch header). |
| `0015-fix-correct-MPFIT-covariance-extraction…` | upstream [`df22f2d`](https://github.com/collabora/libsurvive/commit/df22f2d6be34cb54d43c46e8838eae8b326b88ff) ([#373](https://github.com/collabora/libsurvive/pull/373)) | PoserMPFIT's covariance buffer was a fixed 28 × 28; four stations solving at once write past it on the stack. Also reads lighthouse covariance at the right offsets. |
| `0016-global_scene_solver-drop-stored-scenes…` | upstream [`f23d298`](https://github.com/collabora/libsurvive/commit/f23d298e6f0e69746eae1b7cf847e269d61e35f9) + [`44e9a29`](https://github.com/collabora/libsurvive/commit/44e9a2933918d555d9d20e4efc6faf35bf5ee29b) | The global scene solver read past its 32-entry scene ring once it wrapped (floor offset from garbage), and kept scenes of a tracker that was closed and reopened (freed `SurviveObject`). |
| `0017-global_scene_solver-prune-scenes-of-destroyed-object…` | ours, on top of 0016 | 0016 prunes the scenes of destroyed objects only when a new scene is added, so a solve after an unplug or reopen but before the next scene still read the freed `SurviveObject`. The prune is now a helper that also runs at the start of every solve, under the scene lock. |
| `0020-kinisi-simple-api-forgets-destroyed-devices` | ours | `survive_destroy_device()` frees a device's `SurviveObject` on unplug, USB reset or reopen, but the simple API kept pointing at it, so the node's diagnostics (serial, pose confidence, charge, relocks) and the pose event for a pending update read freed memory, and a replug reusing the address looked like the old device. The simple API now installs a `disconnect` hook (chained) that, under its `poll_mutex`, drops the pointer and the pending update and keeps the serial; its accessors return empty values for such an object and `survive_simple_get_survive_object()` returns NULL. A replug is a new simple object with the same serial. A config event still queued for the device gets a NULL `cfg` (it pointed at the freed config), and the node reads button and config events under `survive_simple_lock()` only while the device is alive. Tested by `test/test_simple_api_disconnect.cpp`. |
| `0021-kinisi-write-the-config-file-atomically` | ours | `config_save()` truncated the config file and rewrote it in place (`fopen(path, "w")`), so a crash, an `_exit` (the node's restarts) or a full disk mid-write left a truncated calibration. It now writes `<path>.tmp` and renames it over the file; a failed write keeps the old file. `survive_calibration_freeze()` (0004) writes durably (fsync of the file and its directory) and freezes nothing when the write fails. Tested by `test/test_freeze_calibration.cpp`. |

## 0003 — record-mode calibration freeze, OOTX conflicts, light relock

* **`disable-calibrate` freezes the calibration for real.** Previously the stock
  library still rewrote the config file on every start and on every lighthouse
  filter nudge (1e-8 pose changes, `unlock_count` reset to 0), and an OOTX packet
  from a *foreign* base station on one of our channels replaced that slot's id
  and calibration data and cleared its position, after which the poser re-solved
  every lighthouse. With the patch: `config_save()` is a no-op, lighthouse pose
  updates that differ from the stored pose are dropped, and a foreign OOTX id is
  recorded in `BaseStationData::ootx_conflict_id/count` (surfaced as an ERROR on
  that lighthouse's diagnostic row) instead of being applied.
* **Light relock self-heal** (`--light-relock-timeout <s>`, default off in the
  library, 3 s from the ROS node). A live LH2 device that reports IMU but no
  lightcap data for that long gets the lightcap mode switch re-sent — the same
  USB feature report a fresh process sends at startup, which is the only thing
  known to recover the tracker after a total-occlusion wedge. Counted in
  `SurviveObject::stats.light_relocks`. `--light-relock-force-interval <s>` is a
  test knob that relocks periodically so the cost of a relock during tracking can
  be measured.

Regenerate after editing the series: keep a branch on the pinned commit and run
`git format-patch <pin>..<branch> -o patches/`.
