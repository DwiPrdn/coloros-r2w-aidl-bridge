# ColorOS 17 Raise-to-Wake (R2W) & Sensors AIDL V3 Bridge (`tanzanite`)

A standalone, zero-`libc++_shared.so` native C++ AIDL V3 Sensors HAL bridge (`SensorsAidlBridge v3`) that wraps **MediaTek's legacy Sensors HAL (`sensors.mediatek.V2.0.so`)** behind **Android 17 `android.hardware.sensors.ISensors/default` V3 + lock-free Fast Message Queues (FMQ)**, adding:
1. **Raise-to-Wake (R2W) Translation**: Bridges Xiaomi/MediaTek's hardware **`pickup Wakeup` (`type 33171036`)** sensor into **ColorOS 17's `TYPE_TILT_DETECTOR` (`22`, `WAKE_UP`, `values[0] = 0.0f`)** wake pipeline.
2. **DT2W Proximity Coexistence (`oplus_prox_priority`)**: Exposes ColorOS 17's virtual **`oplus_prox_priority` (`type 33171066` / `0x01fa267a`)** wake-up sensor without activating Xiaomi's touchscreen/ultrasound `virtual_ps`, preventing `ft3519t.ko` from skipping gesture suspend and breaking Double-Tap-to-Wake (DT2W).

> [!TIP]
> **Recommended Companion for DT2W**:
> Pair this bridge with [**`coloros-dt2w-aidl-bridge`**](https://github.com/DwiPrdn/coloros-dt2w-aidl-bridge) (`OplusTouchAidlBridge v4`) for complete screen-off gesture support (both Raise-to-Wake and Double-Tap-to-Wake, including during SOFOD/AOD).

---

## Test Environment & ROM Baseline

| Component | Details |
| :--- | :--- |
| **Test Device** | Redmi Note 14 4G (`tanzanite`, SKU `tanzanite_n_gl`) |
| **SoC / ABI** | MediaTek Helio G99-Ultra (`MT6789`), `arm64-v8a`, VNDK 31 |
| **Display / Touch IC** | 1080×2400 AMOLED (`panel_o7_38_0c_0a_dsc_vdo`), FocalTech `ft3519t.ko` + Xiaomi `virtual_ps` |
| **Kernel** | `5.10.251-HayaseYuuka-v3.4-MillenniumTeam+` (**SELinux Enforcing**) — also tested on `5.10.269-EvernightKernel-Android-PERMISSIVE` |
| **Stock Firmware (Base Vendor)** | HyperOS 2 — `OS2.0.214.0.VOGEUXM` (`Redmi/tanzanite/tanzanite:12/SP1A.210812.016/OS2.0.214.0.VOGEUXM:user/release-keys`, Android 12 / SDK 31 vendor) |
| **ColorOS Version** | ColorOS 17 (`V17.0.0`, Android 17 / SDK 37) |
| **ColorOS Base ROM** | OnePlus Ace 5 Ultra CN (`PLC110`), `PLC110_11_A.01` (`PLC110_11.A.01_001_202610210112`, `CP2A.260605.016 release-keys`) |
| **Deployment Method** | DSU (`vendor.img` repacked with `mkfs.erofs`) |

---

## What Is Bridged

| Layer | Target / Backend |
| :--- | :--- |
| **Exposed Service** | `android.hardware.sensors.ISensors/default` (Stable AIDL V3, hash `b051523be857524c99057b69f253a7d0bd295400`, tx `1..10`) |
| **Data & WakeLock Transport** | Native `mmap`-backed `SynchronizedReadWrite` FMQ ringbuffers:<br>• Event FMQ: exact 96-byte `aidl::android::hardware::sensors::Event` items + `FUTEX_WAKE_BITSET` (`0x1`)<br>• WakeLock FMQ: 4-byte `int32` ack counts + `FUTEX_WAIT_BITSET` (`0x1`) |
| **Legacy Vendor HAL Backend** | `dlopen("/vendor/lib64/hw/sensors.mediatek.V2.0.so")` via `HMI` (`sensors_module_t` / `sensors_poll_device_1_t`: `open("poll")`, `get_sensors_list`, `activate`, `batch`, `setDelay`, `flush`, `poll`) |
| **Raise-to-Wake (R2W) Bridge** | Xiaomi MTK `pickup Wakeup` (`type 33171036`, auto-rearmed if `ONE_SHOT`) ⟶ ColorOS `TYPE_TILT_DETECTOR` (`type 22`, `SENSOR_FLAG_WAKE_UP` forced ON, emits `scalar = 0.0f` on pickup, suppresses raw MTK `tilt(22) 1.0f`) |
| **DT2W Proximity Guard** | Virtual sensor `oplus_prox_priority` (`type 33171066` / `0x01fa267a`, handle `0x7001`, `WAKE_UP | ON_CHANGE`) — emits FAR `[5.0, 5.0]` without touching Xiaomi `virtual_ps`, passively mirroring real `virtual_ps` only during active `TYPE_PROXIMITY` clients (e.g. phone calls) |
| **Kernel WakeLock Management** | `/sys/power/wake_lock` & `/sys/power/wake_unlock` (`"sensors_aidl_bridge"`, `CAP_BLOCK_SUSPEND`) — held while wake-up events are in flight and released on WakeLock FMQ ack (with 1 s safety timeout) |
| **Replaces Stock Binary** | `/vendor/bin/hw/android.hardware.sensors@2.0-service.multihal-mediatek` (HIDL 2.0 multihal; lacks ColorOS R2W `tilt=0.0f` translation and `oplus_prox_priority`) |

---

## Files Bridged / Modified

| File Path | Action | Mode / Owner | SELinux Context |
| :--- | :--- | :--- | :--- |
| `vendor/bin/hw/android.hardware.sensors-service.multihal` | **Added** | `0755` (`0:2000`) | `u:object_r:mtk_hal_sensors_exec:s0` |
| `vendor/etc/init/android.hardware.sensors@2.0-service.multihal-mediatek.rc` | **Replaced** | `0644` (`0:0`) | `u:object_r:vendor_configs_file:s0` |
| `vendor/etc/vintf/manifest/android.hardware.sensors-service.multihal.xml` | **Added** | `0644` (`0:0`) | `u:object_r:vendor_configs_file:s0` |

### Required Stock Vendor Files (Keep Unmodified from Base Vendor)
- `/vendor/lib64/hw/sensors.mediatek.V2.0.so` (and its stock MTK sensor hub / SCP dependencies)
- Stock `/vendor/bin/hw/android.hardware.sensors@2.0-service.multihal-mediatek` may remain untouched on `/vendor` since the `.rc` redirects the service to `/vendor/bin/hw/android.hardware.sensors-service.multihal`.

---

## How the Logic Works

### Why Stock MTK Sensors HAL Breaks Raise-to-Wake (and DT2W) on ColorOS 17
1. **R2W Protocol Mismatch (`TYPE_TILT_DETECTOR 22` vs. Xiaomi `pickup Wakeup 33171036`)**:
   - ColorOS 17's `ScreenOffGestureService` implements **Raise-to-Wake** by registering a listener on standard `TYPE_TILT_DETECTOR (22)` (`WAKE_UP`) and **only wakes the display when `values[0] == 0.0f`**.
   - On MediaTek/Xiaomi `tanzanite`, stock MTK `tilt (22)` emits `1.0f` (never waking ColorOS), while Xiaomi's actual raise-to-wake hardware algorithm in SCP/sensorhub is exposed as a vendor-specific sensor: **`pickup Wakeup` (`type 33171036`)**, which emits `1.0f` (or `2.0f`) when the phone is lifted.
2. **ColorOS Screen-Off Proximity Check Breaks Xiaomi DT2W**:
   - ColorOS `OplusScreenOffGestureManager` activates proprietary sensor **`oplus_prox_priority` (`type 33171066` / `0x01fa267a`, `WAKE_UP`)** when the screen turns off and checks `(values[0] != 0.0f && values[1] != 0.0f)` to verify the phone is not in a pocket before accepting DT2W.
   - On `tanzanite`, `TYPE_PROXIMITY (8)` is Xiaomi's `virtual_ps`, which enables touchscreen proximity mode (`fts_enter_proximity_mode(1)`) plus ultrasound audio. When `proximity_mode == 1`, `ft3519t.ko`'s `fts_ts_suspend()` returns early (`"enter proximity suspend"`) and **skips `fts_gesture_suspend()`**, breaking DT2W and burning battery on ultrasound while idle!
3. **Android 17 AIDL V3 Sensors HAL**:
   - Exposing `android.hardware.sensors.ISensors/default` V3 natively gives ColorOS 17's `SensorService` direct AIDL V3 + FMQ transport across all standard (`0..42`) and vendor (`>= 0x10000`) sensors without requiring legacy HIDL shims.

### Bridge Architecture

```mermaid
flowchart TD
    SS["ColorOS 17 SensorService<br/>ScreenOffGestureService + OplusScreenOffGestureManager + Apps"]
    SS <-->|"ISensors V3 Binder (tx 1..10)<br/>activate / batch / flush / getSensorsList / initialize"| BRIDGE["SensorsAidlBridge v3<br/>(android.hardware.sensors-service.multihal)"]

    BRIDGE -->|"96-byte AidlSensorEvent FMQ<br/>+ FUTEX_WAKE_BITSET (0x1)"| SS
    SS -->|"int32 WakeLock Ack FMQ<br/>+ FUTEX_WAIT_BITSET (0x1)"| WL["wakeLockReaderLoop<br/>/sys/power/wake_lock ('sensors_aidl_bridge')"]

    BRIDGE -->|"dlopen + HMI poll()<br/>(all physical & virtual MTK sensors)"| MTK["sensors.mediatek.V2.0.so<br/>(MTK SCP / SensorHub)"]

    MTK -->|"pickup Wakeup (33171036)<br/>data[0] != 0.0f"| R2W["R2W Translator<br/>300ms debounce + ONE_SHOT re-arm<br/>suppresses raw MTK tilt(22) 1.0f"]
    R2W -->|"TYPE_TILT_DETECTOR (22)<br/>scalar = 0.0f (WAKE_UP)"| BRIDGE

    PROX["Virtual oplus_prox_priority<br/>(handle 0x7001, type 33171066)"] -->|"Idle: immediate FAR [5.0, 5.0]<br/>(virtual_ps untouched -> DT2W safe)<br/>In-call: passive mirror of virtual_ps"| BRIDGE
    MTK -.->|"Only when real TYPE_PROXIMITY active"| PROX
```

### Detailed Implementation Breakdown
1. **Direct MediaTek HAL Loader (`loadMtkSensorsHal`)**:
   - Loads `/vendor/lib64/hw/sensors.mediatek.V2.0.so` via `dlopen` + `dlsym("HMI")`, calls `open("poll")` before `get_sensors_list()` (required by MTK's `SensorList` singleton), and caches every sensor into `gSensorsList` / `gSensorMap`.
   - Dynamically discovers:
     - `gTiltHandle`: `TYPE_TILT_DETECTOR (22)` — ensures `SENSOR_FLAG_WAKE_UP (0x1)` is advertised to ColorOS.
     - `gPickupHandle`: `type == 33171036` (or any wake-up sensor with `"pickup"` in its name), recording whether it is `ONE_SHOT`.
     - `gProxHandle`: `TYPE_PROXIMITY (8)` (preferring the wake-up variant) to populate the virtual `oplus_prox_priority` metadata.
2. **Raise-to-Wake Translation (`syncPickupHardwareLocked` + `sensorPollLoop`)**:
   - When ColorOS activates `gTiltHandle` (`TYPE_TILT_DETECTOR 22`), the bridge marks `gTiltClientActive = true` and powers on hardware `gPickupHandle` (`batch(20 ms)` + `activate(1)`).
   - When `gPickupHandle` emits an event with `data[0] != 0.0f` (`1.0f` or `2.0f` on lift) and at least `300 ms` has elapsed since the previous emit (`gLastR2wEmitNs`), the bridge synthesizes a `TYPE_TILT_DETECTOR (22)` `kTagScalar` event with **`scalar = 0.0f`** (the exact wake sentinel ColorOS `ScreenOffGestureService` checks) and increments the in-flight wake-event counter.
   - If `gPickupHandle` is a `ONE_SHOT` sensor and `gTiltClientActive` is still enabled, `syncPickupHardwareLocked()` immediately re-arms `gPickupHandle` for the next pickup.
   - Raw MTK `tilt (22)` events are suppressed while pickup translation is active so stray `1.0f` values never interfere.
3. **Virtual `oplus_prox_priority` (`type 33171066`, handle `0x7001`)**:
   - Appended to `getSensorsList()` as `name = "oplus_prox_priority"`, `vendor = "oplus"`, `typeAsString = "oplus.sensor.prox_priority"`, `flags = WAKE_UP | ON_CHANGE`.
   - On `activate(0x7001, true)`, immediately posts `[5.0, 5.0]` (or `gLastProxDist` if a real `TYPE_PROXIMITY` client is already active) **without ever activating Xiaomi's `virtual_ps`**.
   - On `flush(0x7001)` (or `flush(gTiltHandle)`), posts a synthetic `META_DATA_FLUSH_COMPLETE (what = 1)` event directly to the Event FMQ.
   - While a genuine `TYPE_PROXIMITY` client (such as Dialer during a phone call) has `virtual_ps` enabled, real proximity transitions are passively mirrored to `oplus_prox_priority`.
4. **Full Lock-Free AIDL V3 FMQ & Event Converter (`MappedFmq` + `convertLegacyToAidlEvent`)**:
   - Parses AIDL `MQDescriptor<Event, SynchronizedReadWrite>` (`GrantorDescriptor[]`, `NativeHandle` dup'd FDs, `quantum`, `flags`) and `mmap`s `readPtr`, `writePtr`, `data`, and `eventFlag` grantors with page-aligned offsets.
   - Static-asserted **96-byte** `AidlSensorEvent` layout matching `libsensorservice.so`'s `convertToSensorEvent` byte-for-byte across all sensor types `0..42` (`Vec3`, `Vec4`, `Uncal`, `MetaData`, `Scalar`, `StepCount`, `HeartRate`, `Pose6Dof`, `Dynamic`, `AdditionalInfo`, `Data[16]`, `HeadTracker`, `LimitedAxesImu`, `Heading`) plus vendor types `>= 0x10000`.
   - Holds kernel wakelock `"sensors_aidl_bridge"` via `/sys/power/wake_lock` (`CAP_BLOCK_SUSPEND`) whenever wake-up events are pushed to the FMQ, releasing it via `/sys/power/wake_unlock` as `wakeLockReaderLoop` drains acknowledgments from the WakeLock FMQ (with a 1-second safety timeout so a dropped ack can never leak a wakelock).
5. **Runtime Debug Log Toggle (`bridge_log.h`)**:
   - Quiet by default (only 1-line boot banner and errors logged). Toggle live without rebooting:
     ```bash
     adb shell setprop persist.vendor.cos.bridge.debug 1   # enable verbose logs
     adb shell setprop persist.vendor.cos.bridge.debug 0   # silence verbose logs
     ```

---

## SELinux Enforcing Policy

See [`config/selinux_enforcing.cil.snippet`](config/selinux_enforcing.cil.snippet) for the audited Android 17 / VNDK 31 CIL rules required on `mtk_hal_sensors` (`capability2 block_suspend`, `sysfs_wake_lock_31_0`, `servicemanager_31_0` binder registration, and debug prop read access).

---

## Installation (Vendor Overlay)

1. Copy the files from `vendor/` (or the `v1.0.0` release archive) into your port's vendor tree:
   - `vendor/bin/hw/android.hardware.sensors-service.multihal`
   - `vendor/etc/init/android.hardware.sensors@2.0-service.multihal-mediatek.rc`
   - `vendor/etc/vintf/manifest/android.hardware.sensors-service.multihal.xml`
2. Append the entries from [`config/vendor_fs_config.snippet`](config/vendor_fs_config.snippet) and [`config/vendor_file_contexts.snippet`](config/vendor_file_contexts.snippet) to your `vendor_fs_config` and `vendor_file_contexts`.
3. If running **SELinux Enforcing**, merge [`config/selinux_enforcing.cil.snippet`](config/selinux_enforcing.cil.snippet) into your vendor SELinux policy (and recompile `precompiled_sepolicy` with `secilc`).
4. Repack `vendor.img` (e.g., `mkfs.erofs`).

---

## Building from Source

Requires **Android NDK r27c** (`aarch64-linux-android31-clang++`) and a ColorOS 17 / Android 17 `libbinder_ndk.so`:

```bash
export NDK_DIR=/path/to/android-ndk-r27c
export BINDER_NDK=/path/to/stock_cos/system/system/lib64/libbinder_ndk.so
./build.sh
```

Zero `libc++_shared.so` dependency (`-static-libstdc++`).

---

## Verification & Self-Test

```bash
adb push vendor/bin/hw/android.hardware.sensors-service.multihal /data/local/tmp/sensors_test
adb shell 'chmod 755 /data/local/tmp/sensors_test && /data/local/tmp/sensors_test --self-test'
# Expected: exit code 0, sizeof(Event)=96, FMQ ringbuffer wrap test OK, MTK HAL HMI OK, ver=3

adb shell service check android.hardware.sensors.ISensors/default
adb shell 'dumpsys sensorservice | grep -iE "tilt|pickup|oplus_prox_priority"'
adb shell setprop persist.vendor.cos.bridge.debug 1
adb logcat -s SensorsAidlBridge
```

---

## Troubleshooting Guide

First, enable live verbose logging:
```bash
adb shell setprop persist.vendor.cos.bridge.debug 1
adb logcat -s SensorsAidlBridge SensorService ScreenOffGestureService
```

| Symptom | Likely Cause | How to Check & Fix |
| :--- | :--- | :--- |
| **Raise-to-Wake toggle is ON, but lifting the phone never wakes the screen** | `pickup Wakeup (33171036)` not found in MTK HAL, or ColorOS didn't activate `TYPE_TILT_DETECTOR (22)` | Run `adb shell dumpsys sensorservice \| grep -iE 'tilt\|pickup'` and check boot logs for `Loaded N sensors from MTK HAL (tilt=0x..., pickup=0x...)`. With `debug=1`, lock the phone, wait 2 seconds, lift it, and verify logs show:<br>`ISensors::activate(TILT handle=..., en=1) -> bridging via pickup`<br>`R2W: pickup Wakeup event ...`<br>`R2W: emitted TYPE_TILT_DETECTOR(..., val=0.0f) -> waking ColorOS` |
| **R2W works once after boot, then stops working** | `ONE_SHOT` sensor not re-armed or kernel went back to suspend before SensorService processed the wake event (missing `CAP_BLOCK_SUSPEND` / `sysfs_wake_lock` SELinux permission) | Check `adb logcat -d \| grep avc:.*mtk_hal_sensors`. Ensure `.rc` has `capabilities BLOCK_SUSPEND`, `group ... wakelock`, and SELinux grants `capability2 (block_suspend)` + `sysfs_wake_lock_31_0` write. |
| **All sensors dead (no auto-rotate, auto-brightness, compass)** | `dlopen("/vendor/lib64/hw/sensors.mediatek.V2.0.so")` failed, wrong SELinux domain, or duplicate HIDL+AIDL sensor VINTF manifests | Check `adb shell ps -AZ \| grep sensors` (must run in `u:r:mtk_hal_sensors:s0`) and `adb shell service check android.hardware.sensors.ISensors/default`. Check `logcat -d \| grep -iE 'SensorsAidlBridge\|avc:.*sensors'`. |
| **DT2W stops working while screen is off** | ColorOS activated real Xiaomi `virtual_ps` instead of virtual `oplus_prox_priority (0x7001)` | Run `adb shell dumpsys sensorservice \| grep -A 3 -iE 'oplus_prox_priority\|virtual_ps'`. With screen off & no active call, `oplus_prox_priority` should be active while `virtual_ps` stays **inactive** (`virtual_ps untouched` in `SensorsAidlBridge` log). |
| **Screen doesn't turn off near ear during phone calls** | Real `TYPE_PROXIMITY` (`virtual_ps`) failed to activate | With `debug=1`, place a test call and confirm `ISensors::activate(virtual_ps ..., en=1) -> direct MTK HAL` and `DT2W-Prox: mirrored active virtual_ps` appear in `SensorsAidlBridge` logs. |

---

## License

MIT License — see [LICENSE](LICENSE).

---

## Changelog

- **v1.1.1**: Fix `FUTEX_WAIT_BITSET` absolute `CLOCK_MONOTONIC` deadline (eliminates 100% CPU busy-spin).
