# Prism ROS Adapter

Adapter and message source: [Apache-2.0](LICENSE). The SDK core remains
proprietary; see [license scope](LICENSING.md) and
[third-party notices](THIRD_PARTY_NOTICES.md).

[![ROS release tag test](https://github.com/DIBULI/Prism-ROS-adapter/actions/workflows/release-tag-test.yml/badge.svg)](https://github.com/DIBULI/Prism-ROS-adapter/actions/workflows/release-tag-test.yml)

Prism ROS Adapter 1.4.2 supports **413GSV0** and **413GSV0-Mono** and exposes its data as standard ROS topics.
Devices without a reported model use the legacy 413GSV0 path. Other reported models are rejected before capture. The shared
driver supports the Host USB/network SDK (ROS 1/2) and the RK-local SDK (ROS 2 on RK
ARM64). The pinned SDK submodule provides public headers and binary libraries.

## Supported ROS releases

| ROS generation | Distribution | Base operating system | Status |
| --- | --- | --- | --- |
| ROS 1 | Noetic Ninjemys | Ubuntu 20.04 | Supported |
| ROS 2 | Foxy Fitzroy | Ubuntu 20.04 | Legacy build support |
| ROS 2 | Humble Hawksbill | Ubuntu 22.04 | Supported |
| ROS 2 | Jazzy Jalisco | Ubuntu 24.04 | Supported |
| ROS 2 | Kilted Kaiju | Ubuntu 24.04 | Supported |
| ROS 2 | Lyrical Luth | Ubuntu 26.04 | Supported |
| ROS 2 | Rolling Ridley | Ubuntu 26.04 currently | Supported, continuously changing |

ROS 1 releases other than Noetic are not supported. ROS 2 Foxy is retained
only for legacy Ubuntu 20.04 deployment builds, not as an upstream-maintained release. x86-64 uses one Prism USB SDK shared library built on Ubuntu 20.04;
OpenSSL is statically embedded so the same `.so` works across the supported
Ubuntu releases. ARM64 uses one static SDK archive and resolves OpenSSL, libusb,
libstdc++ and glibc while building in the target ROS environment.

## Prism SDK Git submodule

This repository pins Prism SDK `1.4.2` (commit
`5f7cdc110e74b6ae510304ea31594516e7324225`) as the `third_party/Prism-SDK` Git
submodule. It contains the Host SDK 1.4.2 runtime/ABI 19 for Agent 1.4.2.
The pinned [SDK v1.4.2](https://github.com/DIBULI/Prism-SDK/releases/tag/v1.4.2)
includes the aligned RK-local C++ API and interface guides under `docs/`.
The driver requires Agent 1.4.2. Upgrade older devices with Viewer 1.4.2 first. ROS camera output
retains the original four JPEG topics and shared frame metadata on both 413 models.
The adapter publishes raw GNSS observations, ephemerides and module CORS topics. RTK workflow/continuous-position examples retain English
usage comments in their source. Rebuild generated messages and consumers.
The default host build selects USB or Ethernet at runtime via `transport`.
A ROS 2 build with
`-DPRISM_TRANSPORT=rklocal` instead links the ARM64 RK-local SDK; the two
SDK backends are separate binaries; the RK-local binary cannot select TCP/USB.

This adapter does not provide offline dataset downloads (no service, topic or
CLI). SDK raw-file export is for SDK/Viewer consumers; ROS bag conversion is a
Viewer function, separate from this live ROS adapter.

Both 413 variants use Sensor Board 0.5.4. Use the firmware for the installed
camera modules. The driver reads the board identity automatically. The two
models require different board firmware even though their version numbers match.
Build with headers and libraries from the same SDK commit.

Clone recursively:

```bash
git clone --recurse-submodules git@github.com:DIBULI/Prism-ROS-adapter.git
```

For an existing checkout, initialize the exact pinned SDK commit with:

```bash
git submodule update --init --recursive
```

The SDK repository contains only:

- public SDK headers;
- the platform-specific shared or static Prism USB SDK library;
- exported CMake package configuration files; and
- the Prism USB udev rule.

The release includes the public SDK headers and libraries needed to build the
adapter; separate device implementation sources are not required.
The supported binary mapping is:

| Architecture | ROS distribution | SDK submodule runtime prefix |
| --- | --- | --- |
| x86-64 | All supported distributions | `runtime/ros/linux-x64` |
| ARM64 | All supported distributions | `runtime/ros/linux-arm64` |

Both platform payloads are part of the pinned Prism SDK `1.4.2` release and include
the Host SDK 1.4.2 runtime (Runtime API 19), retaining `800 Hz` IMU support. The
build scripts detect x86-64 or ARM64 automatically;
`PRISM_ROS_ARCH=arm64` can be used when building ARM64 through emulation on an
x86-64 host. Verify the submodule and all ROS runtime prefixes with:

```bash
./scripts/verify_sdk_submodule.sh all
```

## Ethernet / 网口连接（ROS 1、ROS 2）

Use the normal host build; no `-DPRISM_TRANSPORT=network` rebuild is needed.
Set `transport: network`, `network_host` to the device's numeric IPv4/IPv6 address,
and `network_port: 7443`. `transport: auto` retains USB by default (or the Unix
socket in an RK-local build). Network failures never fall back to another device.
An optional `device_serial` verifies the connected device identity before START.

The matching Agent must have its network SDK listener enabled. This is not the
Web HTTP port or a LiDAR address setting, and the adapter does not reconfigure
device networking. Use the **Web admin login password**, not an old TLS pairing
token. The password is read from `PRISM_NETWORK_TOKEN` (or the environment name
specified by `network_token_env`); never put it in YAML, ROS parameters, URLs,
shell history or command-line arguments. The SDK uses **plaintext TCP**: only
connect on a trusted LAN. Environment variables are not a secure vault; restrict
access to the ROS host and unset the variable when finished.

Example in Bash (replace the example IP; no real device is selected by default):

```bash
read -r -s -p 'Device Web password: ' PRISM_NETWORK_TOKEN
printf '\n'
export PRISM_NETWORK_TOKEN
# ROS 2, after sourcing the workspace:
ros2 launch prism_ros_driver network.launch.py host:=192.168.1.5
# OR ROS 1:
# roslaunch prism_ros_driver network.launch host:=192.168.1.5
unset PRISM_NETWORK_TOKEN
```

`config:=/absolute/path/to/your.yaml` retains all normal sensor/topic options.
`port:=7443` and `token_env:=PRISM_NETWORK_TOKEN` are optional launch arguments.
`network_connect_timeout_ms` is bounded to 100..60000 ms (default 5000).
For a Docker deployment, forward the variable by name with
`--env PRISM_NETWORK_TOKEN` and ensure the device address is reachable. No USB
device mapping is required for a network-only session.

All transports use the same topics and receive/ACK pipeline. IMU publication
defaults to compact batches; legacy single-sample topics are opt-in.
Both 413 models use the JPEG preview path.
SDK negotiation caps wired camera delivery at 20 FPS (Wi-Fi/unknown:
10 FPS). IMU/GNSS/LiDAR rates
are not changed. This connection feature does not guarantee lossless network
delivery; existing gap, CRC and queue warnings remain enabled. Ctrl-C follows
the same STOP/cleanup path as USB; a disconnected link cannot confirm STOP.

## Four monochrome cameras

A 413GSV0-Mono exposes four additional `sensor_msgs/Image` topics. Each
`image_mono` subscriber receives 1280 × 1024 single-channel `mono8` pixels
with the same frame ID and trigger timestamp as its compressed image.
Use `/prism/camera/metadata` for the exposure and gains for that trigger.
The driver decodes JPEG luminance only for cameras with subscribers. These
pixels have undergone JPEG compression. For low-bandwidth capture, record
the original `image/compressed` topics and metadata. Subscribing to all
topics also enables the decoded streams.

The minimum exposure for manual control and automatic exposure limits is
**30 µs** on Mono and **50 µs** on color 413GSV0. Use
`/prism/camera/get_exposure` to check the current limits. With a Mono
device, set camera 0 to 30 µs and 1× gain using the appropriate command.

ROS 1

```bash
rosservice call /prism/camera/set_exposure \
  '{camera_index: 0, automatic: false, exposure_time_us: 30, gain_x1024: 1024}'
```

ROS 2

```bash
ros2 service call /prism/camera/set_exposure prism_ros_msgs/srv/SetCameraExposure \
  '{camera_index: 0, automatic: false, exposure_time_us: 30, gain_x1024: 1024}'
```

## Published topics

Raw receiver observations/ephemerides and module CORS output are described in
[Raw GNSS and CORS topics](docs/gnss-raw.md). They require the matching updated SDK
and device application; `gnss_raw_enabled` defaults to `true`.

Paths below use the default `/prism` prefix. Types use ROS 1 notation;
for ROS 2, insert `/msg/` between the package and message name.

| Topic | Type | Description |
| --- | --- | --- |
| `/prism/camera0/image/compressed` ... `/prism/camera3/image/compressed` | `sensor_msgs/CompressedImage` | Original camera JPEG bytes |
| `/prism/camera0/image_mono` ... `/prism/camera3/image_mono` | `sensor_msgs/Image` | 413GSV0-Mono only, decoded on demand as mono8 |
| `/prism/camera/metadata` | `prism_ros_msgs/CameraFrameMetadata` | Shared trigger timestamp, frame IDs, exposure and gains for all cameras |
| `/prism/imu0/batch`, `/prism/imu1/batch` | `prism_ros_msgs/BatchIMUMessage` | Board IMU samples in m/s² and rad/s; one sensor per message |
| `/prism/imu0/data`, `/prism/imu1/data` | `sensor_msgs/Imu` | Optional legacy topics (`publish_legacy_imu: true`) |
| `/prism/lidar/points` | `sensor_msgs/PointCloud2` | Mid-360/Mid-360S/XT32 100 ms clouds with original channel and point-time information |
| `/prism/lidar/imu/batch` | `prism_ros_msgs/BatchIMUMessage` | LiDAR-integrated IMU samples |
| `/prism/lidar/imu` | `sensor_msgs/Imu` | Optional legacy LiDAR IMU (`publish_legacy_imu: true`) |
| `/prism/gnss/timing` | `prism_ros_msgs/GnssTimingStatus` | External synchronization, PPS presence/validity/width, first-RMC delay, NMEA age and basic fix |
| `/prism/gnss/reception` | `prism_ros_msgs/GnssReceptionStatus` | GNSS UART/NMEA freshness, accepted/rejected counts, UART errors and FIFO overflow |
| `/prism/gnss/observations` | `prism_ros_msgs/GnssObservations` | Original receiver text sentences (including available RMC/GGA/GST/GSV/GSA/ADRNAV), with cursor, session and gap information |
| `/prism/gnss/raw` | `prism_ros_msgs/GnssRawData` | Original receiver ASCII/binary bytes, including enabled observations and ephemerides, with receive-time and gap metadata |
| `/prism/rtk/cors_rtcm` | `prism_ros_msgs/GnssRawData` | Module-received, CRC-accepted RTCM3 bytes with receive-time and gap metadata |
| `/prism/gnss/receiver` | `prism_ros_msgs/ReceiverPosition` | Receiver GGA position, solution type, satellites, age, ellipsoidal height and epoch-matched GST standard deviations when available |
| `/prism/gnss/fix` | `sensor_msgs/NavSatFix` | Standard GGA position; covariance is populated only when valid precision information is available |
| `/prism/rtk/receiver` | `prism_ros_msgs/ReceiverPosition` | Independent receiver ADRNAV position, native solution type (including SINGLE/DGNSS/FLOAT/FIX), satellites, epoch and ENU standard deviations |
| `/prism/rtk/fix` | `sensor_msgs/NavSatFix` | Standard ADRNAV position; use `rtk/receiver` to distinguish FLOAT/FIX, which NavSatFix alone cannot represent |
| `/prism/rtk/status` | `prism_ros_msgs/TimeSyncRtkStatus` | RTK-module link, control state/errors/generations, GNSS, SIM/4G, CORS and transfer/drop counters |
| `/prism/gnss/rover_rtcm` | `prism_ros_msgs/RtcmData` | Optional receiver-emitted RTCM3 frames; disabled by default, not a CORS input topic |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | USB, sensor-board, stream counters and drop counters |

`navigation_enabled=true` polls GNSS/RTK results every 100 ms and module/reception
diagnostics every second; it does not start RTK/CORS or change TimeSync mode.
Polling is not a guarantee of new solutions at 10 Hz: use `sequence` and `epoch`
to identify new results. Invalid or stale fixes are not retained as valid
positions. Receiver RTCM output must be explicitly enabled and only carries
frames the receiver actually emits; it does not convert proprietary observations
to RTCM. See [GNSS / RTK interfaces](docs/navigation.md) for freshness, covariance,
timestamp and recording limitations.

ROS 2 publishes compressed images with reliable, volatile QoS and depth 8.
Camera metadata, both IMU families and point clouds also default to reliable,
volatile delivery with independent bounded queues. Subscribers used for recording
should request reliable QoS as well; best-effort subscribers remain compatible
but do not request retransmission. `reliable_sensor_qos=false` restores best-effort
metadata/IMU/point-cloud publishing for latency-first uses; camera and GNSS policies
are unchanged. Reliable delivery reduces transport loss but cannot guarantee
lossless recording when consumers or storage cannot keep up.

Camera and IMU publication workers wait up to 100 ms for DDS acknowledgment
after each image, each IMU batch or 64 optional legacy board-IMU samples.
The SDK receive thread runs independently. After a timeout or exception, the
affected stream keeps publishing and checks for acknowledgment at most once
per second until it recovers. Deferred checks leave delivery unconfirmed.
Best-effort streams and streams without subscribers skip the wait.

`dds_ack_unconfirmed_streams` counts streams currently awaiting recovery.
A successful check clears that stream's warning. If the last subscriber
disconnects, the check becomes inactive and earlier delivery stays unconfirmed.
`dds_ack_timeouts` and `dds_ack_errors` remain cumulative. On older ROS 2
APIs such as Foxy, the driver reports `dds_ack_supported=false`.
DDS handles acknowledgments automatically. Acknowledgment confirms middleware
reception only. Subscriber callbacks or disk writes can still fall behind.

For Fast DDS, the node loads the installed `config/fastdds.xml` before starting
ROS, using a 10 ms heartbeat so Humble's default 3-second heartbeat does not
stall these 100 ms acknowledgment windows. Explicit `FASTRTPS_DEFAULT_PROFILES_FILE`,
`FASTDDS_DEFAULT_PROFILES_FILE`, and working-directory default profiles take priority.
When supplying a custom profile, configure a suitably short writer heartbeat;
the adapter does not relax the ACK deadline or hide delivery errors.
See the [Fast DDS maintainer explanation](https://github.com/ros2/rmw_fastrtps/issues/844).

### Sensor data loss warnings (ROS 1 and ROS 2)

The driver checks all sensor paths automatically and writes `sensor-data`
warnings through the normal ROS logger. No separate monitor or additional SDK
connection is needed. Checks use source metadata, not the spacing between host
callbacks; bursty USB delivery alone is not called sensor loss.

| Data path | Driver-side evidence checked |
| --- | --- |
| Each detected camera + shared metadata | Frame-ID gaps, duplicate/backward source timestamps, timestamp-gap estimates at the configured/reported FPS, missing/incomplete JPEGs or metadata, and per-camera silence |
| Each detected board IMU | 16-bit sample-sequence gaps/wrap, source gap flag, duplicate/backward timestamps, timestamp-gap estimates at the configured/reported IMU rate, and silence |
| LiDAR points | Transport batch-ID gaps/reset, backward batch timestamps, empty batches and silence; equal-time returns are legal and output cloud IDs are not sequential packet IDs |
| LiDAR IMU | Sample-ID gaps/reset, duplicate/backward timestamps and silence; no IMU is expected from XT32 |
| GNSS observations, raw bytes, CORS RTCM and optional rover RTCM | Cache-gap flags, session changes, source sequence gaps, upstream gap/UART flags and reported lost bytes; raw GNSS/CORS share one sequence counter |
| GNSS/RTK positions, timing and reception/status | New-position timestamp regression, query failures/stalls, reported raw/NMEA freshness, UART/FIFO/rejection/RTCM-CRC counters and upstream-drop counters |
| Every publish queue | Queue overflow and publish callback exceptions, including navigation/status queues |

Warnings identify the stream, increments since the previous warning, and totals
per issue. They are limited to one summary per stream per five seconds; pending
counts are retained and flushed on driver exit. Active camera/IMU/LiDAR paths
warn after five seconds without data (or three nominal periods if longer).
An unchanged silence condition is reported once, then re-armed on recovery.
Absent/disabled sensors and intentional stop/restart intervals do not count as
missing data. Restart, configuration changes and GNSS session changes establish
new continuity baselines. Use a clean install prefix when replacing an older
build, so obsolete auxiliary executables are not left in the install tree.

`sequence_missing` counts missing source IDs; `estimated_missing` is a separate
timestamp-based estimate, **not an additional loss count**. Unknown nominal
rates are not guessed. Reset/reordering is reported separately from loss.
GNSS polling may legitimately return the same result repeatedly; a gap between
two GGA/ADRNAV sequence IDs is not a count of lost positions. Optional GNSS/CORS
input is not assumed to run at a fixed rate. PA2 `upstream_drop` is not a UART
error or differential-TX drop. These checks cannot detect losses that occur
before a source assigns IDs without other gap/counter evidence.

**Driver logs cannot detect a downstream DDS subscriber or rosbag dropping
messages after publication.** No warnings is not proof of lossless recording;
audit recorded timestamps/sequences/counts as well. A queue warning for camera
metadata covers the entire shared camera-set queue; raw-dispatch warnings cover
both GNSS and CORS, and board-IMU-dispatch warnings cover both board IMUs.

The camera stamp is the sensor-board trigger edge. The adapter combines the
small Agent LiDAR transport batches into fixed 100 ms windows and publishes
`/prism/lidar/points` at 10 Hz. A cloud's header stamp is its first point time;
each point carries a `uint32 offset_time` in nanoseconds relative to that stamp,
so the first point always has an offset of zero.
Livox point time uses the SDK first-to-last span divided by N−1; XT32 uses
each point's explicit signed offset from the packet tail, retaining equal-time
returns. XT32 packets are stably sorted by point time before aggregation.
The adapter does not alter point coordinates or perform motion deskew.

The PointCloud2 stride is **28 bytes**. Read the message field descriptors:
`x/y/z` FLOAT32 at 0/4/8, `intensity/tag` UINT8 at 12/13,
`line/line_valid` UINT8 at 14/15, `offset_time` UINT32 at 16,
`ring` UINT16 at 20, `return_id/confidence` UINT8 at 22/23.
Livox has `line_valid=1` only when supplied by Agent; XT32 uses `ring` instead.
XT32 `confidence` is a raw vendor byte, not a percentage or accuracy estimate.
XT32 does not produce the Livox integrated-IMU topic.

LiDAR transports expose both a raw PTP timestamp and an SDK normalized
timestamp; the adapter automatically selects the representation that matches
the camera/board-IMU device clock. This comparison uses monotonic arrival
intervals and never uses the host wall clock. By default, samples that cannot
be placed in the common device time domain are dropped so camera, board IMU,
LiDAR points and LiDAR IMU do not silently mix clock domains.

The adapter intentionally publishes compressed camera images. Consumers that
need raw images can use `image_transport`/`compressed_image_transport`. Camera
calibration is not invented by the driver; publish the calibrated
`CameraInfo` from your calibration package.

## ROS 2 recording with deeper sensor queues

Use native `ros2 bag record`; no extra recording wrapper or monitor is needed.
The recorder's subscriber history is independent of the driver's publisher
history. Reliable delivery alone does not provide an unlimited buffer.

The installed [`recording_qos.yaml`](ros2_ws/src/prism_ros_driver/config/recording_qos.yaml)
covers **24 sensor/diagnostic topics, including optional legacy IMU topics**, with
`keep_last`, `reliable` and `volatile` policies:

| Recorded topics | Depth per topic (messages) |
| --- | ---: |
| IMU batches `/prism/imu0/batch`, `/prism/imu1/batch`, `/prism/lidar/imu/batch` | 256 batches |
| Optional legacy board IMUs `/prism/imu0/data`, `/prism/imu1/data`; LiDAR IMU `/prism/lidar/imu` | 2048 |
| Four camera `image/compressed` topics; `/prism/lidar/points` | 64 |
| Camera metadata; all GNSS/RTK data and status topics; `/diagnostics` | 256 |

At 800 Hz, 2048 IMU samples cover about **2.56 seconds**. A 64-message camera
queue covers about 2.13 seconds at 30 FPS; a 64-cloud queue covers about 6.4
seconds at 10 Hz. Large images/clouds have deliberately smaller queues than
IMUs: memory grows with message size and the number of subscribed topics.

After updating the source, rebuild and source your ROS workspace so the new
YAML is installed under `share/prism_ros_driver/config/`. In a second terminal
with the ROS environment and workspace sourced, record all topics:

```bash
ros2 bag record -a -o ./capture_bag \
  --qos-profile-overrides-path "$(ros2 pkg prefix --share prism_ros_driver)/config/recording_qos.yaml" \
  --max-cache-size 134217728
```

To record only LiDAR points and board IMU0 (using the same preset):

```bash
ros2 bag record /prism/lidar/points /prism/imu0/batch -o ./lidar_imu0_bag \
  --qos-profile-overrides-path "$(ros2 pkg prefix --share prism_ros_driver)/config/recording_qos.yaml" \
  --max-cache-size 134217728
```

To create subscriptions before recording begins, use the native paused-start
option in ROS 2 Humble. Press SPACE to resume/pause; use Ctrl-C to stop cleanly
and finalize the bag:

```bash
ros2 bag record --start-paused -a -o ./capture_bag_paused \
  --qos-profile-overrides-path "$(ros2 pkg prefix --share prism_ros_driver)/config/recording_qos.yaml" \
  --max-cache-size 134217728
```

Paused intervals are intentionally not recorded; resuming does not backfill
them. Use a **new output directory** for every recording. Confirm topic
discovery/subscription before the measurement of interest begins. You can
inspect the completed bag with `ros2 bag info ./capture_bag`.

The override applies only when `--qos-profile-overrides-path` is passed; it
does not change global rosbag2 defaults, driver publishing queues, firmware,
sensor rates or timestamps. Unknown/non-Prism topics recorded by `-a` retain
rosbag2 defaults. Absent sensors are not enabled by listing them in the file.

Keep the driver's default `reliable_sensor_qos: true`. A Reliable subscriber
cannot match a Best Effort publisher. For Best Effort publishers, a non-default
topic prefix, remapped topics or multiple devices, copy the YAML and change
the exact topic keys/policies, then pass that file instead. `/diagnostics`
does not follow `topic_prefix`.

`depth` counts **messages**; `--max-cache-size` counts **bytes** in a separate
storage-writer cache. In Humble the 128 MiB value above is per buffer, with
double buffering using up to about 256 MiB, **in addition to** DDS message
queues and other memory. Inspect RAM/CPU/storage load and tune these bounded
values for your workload; increasing depth is not a fix for sustained overload.

Deep queues absorb short bursts but cannot guarantee lossless recording during
long stalls, USB/network outages, or startup/shutdown. Check recorded source
timestamps, sequence IDs when available and message counts. `ros2 topic hz`
measures arrival behavior and is not a completeness audit; Reliable QoS and
silence in the driver log do not prove that a downstream bag contains every
sample.

## Services

ROS 1 and ROS 2 expose the same device-control services. Every SDK command is
serialized onto the USB receive thread, so a service callback never races the
camera, IMU, or LiDAR stream reader.
Types below use ROS 1 notation; for ROS 2, insert `/srv/` between the package
and service name.

| Service | Type | Description |
| --- | --- | --- |
| `/prism/camera/get_exposure` | `prism_ros_msgs/GetExposure` | Read the automatic-camera mask, target brightness, four camera values, and shared limits |
| `/prism/camera/set_target_brightness` | `prism_ros_msgs/SetTargetBrightness` | Set the shared automatic-exposure target brightness (1–255) |
| `/prism/camera/set_exposure` | `prism_ros_msgs/SetCameraExposure` | Select automatic or manual exposure for one camera (index 0–3); manual mode accepts exposure in microseconds and gain in x1024 units |
| `/prism/camera/set_exposure_limits` | `prism_ros_msgs/SetExposureLimits` | Set the runtime automatic-exposure time/gain limits shared by all cameras |
| `/prism/camera/set_unified_exposure` | `prism_ros_msgs/SetUnifiedExposure` | Enable/disable four-camera unified automatic exposure with highlight protection; runtime only |
| `/prism/system/sync_time` | `prism_ros_msgs/SyncSystemTime` | Explicit Host UTC request to Sensor Board master; reject when GNSS locked; verify RK alignment |
| `/prism/system/get_timesync_port` | `prism_ros_msgs/GetTimeSyncPort` | Read the applied/persisted TimeSync port mode |
| `/prism/system/set_timesync_port` | `prism_ros_msgs/SetTimeSyncPort` | Explicitly select input (0), PPS/NMEA output (1), or RTK (2); requires `confirm: true` |
| `/prism/gnss/get_timing` | `prism_ros_msgs/GetGnssTiming` | Read live external synchronization, PPS and NMEA timing status |
| `/prism/gnss/get_reception` | `prism_ros_msgs/GetGnssReception` | Read GNSS reception freshness, errors and counters |
| `/prism/gnss/set_rover_rtcm` | `prism_ros_msgs/SetRoverRtcm` | Enable/disable receiver-emitted RTCM3 output; does not feed CORS corrections |
| `/prism/rtk/get_receiver_position` | `prism_ros_msgs/GetReceiverPosition` | Read the current receiver position: `rtk: false` for GGA, `rtk: true` for ADRNAV |
| `/prism/rtk/get_status` | `prism_ros_msgs/GetRtkModuleStatus` | Read RTK-module control, GNSS/4G/CORS status and transfer counters |
| `/prism/rtk/get_versions` | `prism_ros_msgs/GetRtkModuleVersions` | Read module application/bootloader versions and validity flags |
| `/prism/rtk/get_cors` | `prism_ros_msgs/GetCorsConfiguration` | Read saved CORS settings, application status and configuration generations; never returns the password |
| `/prism/rtk/set_cors` | `prism_ros_msgs/SetCorsConfiguration` | Save a complete CORS configuration (enable, IP, port, mountpoint, username and password) on RK; requires `confirm: true` |
| `/prism/rtk/control` | `prism_ros_msgs/ControlRtk` | Explicitly start/stop RTK; requires confirmation, timeout, and for start the saved configuration generation plus GGA permission |
| `/prism/device/get_info` | `prism_ros_msgs/GetDeviceInfo` | Read device identity, USB link, sensor-board health, detected sensors, and Host SDK/Agent/sensor-board versions |
| `/prism/device/get_configuration` | `prism_ros_msgs/GetDeviceConfiguration` | Read persisted Camera FPS, board-IMU rate, MJPEG quality, GNSS UART baud and generation |
| `/prism/device/set_configuration` | `prism_ros_msgs/SetDeviceConfiguration` | Persist selected Camera FPS, board-IMU rate, MJPEG quality and GNSS UART baud |
| `/prism/lidar/get_status` | `prism_ros_msgs/GetLidarStatus` | Read the live LiDAR model, connection/receive state, address, serial, packet/point counters, and errors |
| `/prism/lidar/get_power` | `prism_ros_msgs/GetLidarPower` | Read hardware power state without waking; all capture streams must be stopped |
| `/prism/lidar/set_standby` | `prism_ros_msgs/SetLidarStandby` | Independent hardware standby/wake; requires confirmation and idle streams; never automatically resumes capture |
| `/prism/lidar/get_speed` | `prism_ros_msgs/GetLidarSpeed` | Read MID360S normal/low speed; all capture streams must be stopped |
| `/prism/lidar/set_speed` | `prism_ros_msgs/SetLidarSpeed` | Set MID360S normal (`1`) / low (`2`) speed with confirmed readback; requires `confirm: true` and idle streams; no automatic retries |
| `/prism/lidar/get_network` | `prism_ros_msgs/GetLidarNetwork` | Read the persisted LiDAR network configuration and current interface/link/subnet/reachability state |
| `/prism/lidar/set_network` | `prism_ros_msgs/SetLidarNetwork` | Persist LiDAR enable, host IPv4, netmask, and LiDAR IPv4 settings |
| `/prism/lidar/probe_network` | `prism_ros_msgs/ProbeLidarNetwork` | Apply/check the configured host interface and test whether the LiDAR target is reachable |
| `/prism/streams/get_state` | `prism_ros_msgs/GetStreamState` | Read enabled and active state for camera, board IMU, and LiDAR streams |
| `/prism/streams/control` | `prism_ros_msgs/ControlStreams` | Start, stop, or restart the selected camera, board-IMU, and LiDAR streams |
| `/prism/wifi/get_hotspot` | `prism_ros_msgs/GetWifiHotspot` | Read Wi-Fi interface presence, persisted enable state, AP/DHCP runtime state, SSID, and address |
| `/prism/wifi/set_hotspot` | `prism_ros_msgs/SetWifiHotspot` | Persistently enable or disable the RK Wi-Fi hotspot |

For RTK service request fields and ROS 2 command examples, see
[GNSS / RTK services](docs/navigation.md#services). The RTK-module, not the ROS
node, logs into NTRIP and feeds corrections to the receiver. Saving CORS
settings does not prove they were applied or that CORS is connected. Starting
requires the exact saved configuration generation and explicit `allow_gga: true`
permission to send live position to that caster. Stopping retains GNSS timing
and saved credentials. RTK control and TimeSync mode changes briefly pause and
restore this node's sensor streams. There is no Host RTCM input topic/service.

Exposure changes are runtime-only and are not persisted by the Agent. Service
responses contain the values actually accepted by the device, including the
effective maximum exposure after the active FPS headroom is applied. When
switching a camera back to automatic mode, `exposure_time_us: 0` and
`gain_x1024: 0` preserve that camera's stored manual values.

System time synchronization requires `confirm: true`. It temporarily pauses
all active camera, board-IMU, and LiDAR streams because the USB SDK only permits
clock synchronization while idle. The adapter restores the original stream
configuration before returning. Make sure the ROS host clock is correct before
calling it.

Persistent device, LiDAR-network, and Wi-Fi service writes also require
`confirm: true`. For the separate startup path,
`lidar_network_apply_on_start: true` is the explicit authorization to compare
and, when needed, persist the network fields from YAML.
Device configuration currently accepts Camera FPS 1–30, board-IMU rate
800 Hz, MJPEG quality 1–99, and the GNSS UART rates listed below; unsupported values are rejected.
The request has one `set_*` selector per device field, so omitted fields remain
unchanged. LiDAR network and Wi-Fi control commands require an idle USB session;
the adapter pauses all active streams, performs the operation, and restores the
requested stream state before responding. The corresponding status messages
report persistence generations and device/Agent error details.

`/prism/streams/control` accepts `command: start`, `stop`, or `restart` and at
least one selected stream. Camera and board IMU share one sensor-board capture
session, so every stream transition is implemented as one coordinated stop and
restart; the final enabled/active state still follows the requested selection.
Stopping all streams leaves the node and its services running.

Firmware upgrade is intentionally not exposed as a ROS service; version queries remain available.

### Service request reference

All responses begin with `success` and `message`. Query responses then contain
an `info`, `configuration`, `status`, or `state` message with the complete
device result. A command can be transported successfully by ROS while the
device rejects it, so callers must check `success` and not only the ROS CLI
exit status.

| Service | Request fields | Usage notes |
| --- | --- | --- |
| `device/get_info` | none | Version strings distinguish Host SDK, Agent, sensor-board, and combined versions. Presence, receiving, synchronization, and initialization masks describe each detected sensor. |
| `device/get_configuration` | none | Returns the current persisted/default Camera FPS, board-IMU rate, MJPEG quality, and generation. |
| `device/set_configuration` | `confirm`; `set_camera_fps` + `camera_fps`; `set_imu_rate_hz` + `imu_rate_hz`; `set_mjpeg_quality` + `mjpeg_quality` | Set at least one selector. Unselected fields are preserved. The currently supported ranges are FPS 1–30, IMU 800 Hz, and MJPEG quality 1–99. |
| `lidar/get_status` | none | Safe during streaming; returns model, live receive state, serial/IP, and counters. |
| `lidar/get_power` | `timeout_ms` | Idle only; fresh hardware state, not receive state. Timeout 1..30000 ms. |
| `lidar/set_standby` | `confirm`, `standby`, `timeout_ms` | Idle only. True enters standby; false wakes; no automatic capture start. See [usage and limitations](docs/lidar-power.md). |
| `lidar/get_speed` | `timeout_ms` | MID360S and idle streams only. Read back normal/low mode. |
| `lidar/set_speed` | `confirm`, `mode`, `timeout_ms` | MID360S and idle streams only. `1` normal, `2` low; timeout 1..10000 ms. See [commands and limitations](docs/lidar-power.md#mid360s-normal--low-speed). |
| `lidar/get_network` | none | Returns saved network values and the current `end0`-side interface/link status. It briefly pauses and restores streams. |
| `lidar/set_network` | `confirm`, `enabled`, `host_ip`, `netmask`, `lidar_ip` | Persists all LiDAR-network fields as one configuration. Select the LiDAR model separately with `lidar_model` in the startup YAML. |
| `lidar/probe_network` | none | Applies/checks the host-side configuration and reports `same_subnet` and `target_reachable`. |
| `streams/get_state` | none | `*_enabled` is the requested runtime configuration; `*_active` confirms that the SDK stream actually started. |
| `streams/control` | `command`, `camera`, `board_imu`, `lidar` | `command` is exactly `start`, `stop`, or `restart`; select at least one stream. `restart` requires every selected stream to be enabled already. |
| `wifi/get_hotspot` | none | Returns interface presence, persisted enable, AP/DHCP runtime state, SSID, and address. It briefly pauses and restores streams. |
| `wifi/set_hotspot` | `confirm`, `enabled` | Persists hotspot enable/disable. `present: false` means the device has no controllable Wi-Fi interface. |

The device-configuration, LiDAR-network, and Wi-Fi write services reject
`confirm: false` before sending a write to the device. Errors such as an
unsupported IMU rate or invalid IPv4 address are returned in `message`, and
the adapter attempts to restore the previous active streams before returning.

ROS 2 examples:

```bash
ros2 service call /prism/camera/get_exposure \
  prism_ros_msgs/srv/GetExposure '{}'
ros2 service call /prism/camera/set_target_brightness \
  prism_ros_msgs/srv/SetTargetBrightness '{target_brightness: 35}'
ros2 service call /prism/camera/set_exposure \
  prism_ros_msgs/srv/SetCameraExposure \
  '{camera_index: 0, automatic: false, exposure_time_us: 5000, gain_x1024: 1024}'
ros2 service call /prism/system/sync_time \
  prism_ros_msgs/srv/SyncSystemTime '{confirm: true}'
ros2 service call /prism/device/get_info \
  prism_ros_msgs/srv/GetDeviceInfo '{}'
ros2 service call /prism/device/get_configuration \
  prism_ros_msgs/srv/GetDeviceConfiguration '{}'
ros2 service call /prism/device/set_configuration \
  prism_ros_msgs/srv/SetDeviceConfiguration \
  '{confirm: true, set_camera_fps: true, camera_fps: 20, set_imu_rate_hz: true, imu_rate_hz: 800, set_mjpeg_quality: true, mjpeg_quality: 88}'
ros2 service call /prism/lidar/get_status \
  prism_ros_msgs/srv/GetLidarStatus '{}'
ros2 service call /prism/lidar/get_network \
  prism_ros_msgs/srv/GetLidarNetwork '{}'
ros2 service call /prism/lidar/set_network \
  prism_ros_msgs/srv/SetLidarNetwork \
  '{confirm: true, enabled: true, host_ip: 192.168.1.5, netmask: 255.255.255.0, lidar_ip: 192.168.1.194}'
ros2 service call /prism/lidar/probe_network \
  prism_ros_msgs/srv/ProbeLidarNetwork '{}'
ros2 service call /prism/streams/control \
  prism_ros_msgs/srv/ControlStreams \
  '{command: restart, camera: true, board_imu: true, lidar: true}'
ros2 service call /prism/streams/get_state \
  prism_ros_msgs/srv/GetStreamState '{}'
ros2 service call /prism/streams/control \
  prism_ros_msgs/srv/ControlStreams \
  '{command: stop, camera: false, board_imu: false, lidar: true}'
ros2 service call /prism/streams/control \
  prism_ros_msgs/srv/ControlStreams \
  '{command: start, camera: false, board_imu: false, lidar: true}'
ros2 service call /prism/wifi/get_hotspot \
  prism_ros_msgs/srv/GetWifiHotspot '{}'
ros2 service call /prism/wifi/set_hotspot \
  prism_ros_msgs/srv/SetWifiHotspot '{confirm: true, enabled: true}'
```

Use the corresponding ROS 1 service names without `/srv/`, for example:

```bash
rosservice call /prism/camera/get_exposure
rosservice call /prism/camera/set_target_brightness "target_brightness: 35"
rosservice call /prism/system/sync_time "confirm: true"
rosservice call /prism/device/get_info
rosservice call /prism/streams/get_state
rosservice call /prism/lidar/get_status
rosservice call /prism/lidar/get_network
rosservice call /prism/lidar/set_network \
  "confirm: true
enabled: true
host_ip: '192.168.1.5'
netmask: '255.255.255.0'
lidar_ip: '192.168.1.194'"
rosservice call /prism/lidar/probe_network
rosservice call /prism/device/set_configuration \
  "confirm: true
set_camera_fps: true
camera_fps: 20
set_imu_rate_hz: true
imu_rate_hz: 800
set_mjpeg_quality: true
mjpeg_quality: 88"
rosservice call /prism/streams/control \
  "command: 'restart'
camera: true
board_imu: true
lidar: true"
```


## GNSS / CORS / RTK in v1.2.0

See [the current topic/service guide](docs/navigation.md) for receiver-native
GGA/ADRNAV results, covariance, GPST/UTC timestamps, reception diagnostics,
RTK-module versions, CORS account configuration and explicit start/stop.
The old RK solver raw/smoothed messages and Host correction input are removed.
See [v1.2.0 breaking changes](docs/update/v1.2.0.md) before upgrading.

## Prerequisites

1. This adapter pins Prism SDK `1.4.2`, for Agent `1.4.2`.
   Host connections also support legacy `1.2.0/1.2.1` HELLO profiles; older
   devices retain their feature limits. This client update does not require a
   device firmware update for the HELLO connection fix.
2. Select the SDK submodule runtime prefix for the host using the table above and
   install that complete binary prefix under `/opt/prism-sdk`. For example,
   on x86-64:

   ```bash
   PRISM_SDK_PREFIX=third_party/Prism-SDK/runtime/ros/linux-x64
   sudo mkdir -p /opt/prism-sdk
   sudo cp -a "${PRISM_SDK_PREFIX}/." /opt/prism-sdk/
   ```

   On ARM64, use `runtime/ros/linux-arm64`. Both architecture prefixes cover
   every supported Ubuntu/ROS release. Do not mix a library from one prefix
   with another prefix's headers or CMake files.
3. Install the SDK udev rule and reconnect the USB cable:

   ```bash
   sudo install -m 0644 \
     /opt/prism-sdk/lib/udev/rules.d/99-prism-usb.rules \
     /etc/udev/rules.d/99-prism-usb.rules
   sudo udevadm control --reload-rules
   sudo udevadm trigger
   sudo usermod -aG plugdev "$USER"
   ```

   Log out and back in after changing group membership. Verify the device is
   on USB 3 before running ROS.

Only one process may own the Prism USB device. Close Prism Viewer and all SDK
CLI tools before starting the ROS adapter.

## Install ROS 1 Noetic

Install ROS Noetic and the required binary packages:

```bash
sudo apt update
sudo apt install libssl-dev libusb-1.0-0-dev libzstd-dev libjpeg-dev pkg-config \
  ros-noetic-ros-base ros-noetic-diagnostic-msgs \
  ros-noetic-message-generation ros-noetic-message-runtime \
  ros-noetic-sensor-msgs
```

Build and install the adapter. The first argument is the SDK prefix and the
second is the adapter install prefix:

```bash
cd /path/to/Prism-ROS-adapter
./scripts/install_ros1_noetic.sh /opt/prism-sdk /opt/prism-ros/noetic
source /opt/prism-ros/noetic/setup.bash
export LD_LIBRARY_PATH="/opt/prism-sdk/lib:${LD_LIBRARY_PATH:-}"
```

Start the default camera + board IMU configuration. LiDAR streaming is disabled
by default:

```bash
roslaunch prism_ros_driver prism.launch
```

To enable and configure LiDAR at launch, copy the ROS 1 YAML, edit its
`lidar_*` fields, and pass the copied file to the launch command:

```bash
cp "$(rospack find prism_ros_driver)/config/default.yaml" /tmp/prism-ros1.yaml
roslaunch prism_ros_driver prism.launch config:=/tmp/prism-ros1.yaml
```

## Install ROS 2

Install one supported ROS 2 distribution and its build dependencies. Replace
`jazzy` below with `foxy`, `humble`, `kilted`, `lyrical`, or `rolling`. Foxy
runs on Ubuntu 20.04 and is supported for reproducible legacy deployments, but
is end-of-life upstream:

```bash
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install libssl-dev libusb-1.0-0-dev libzstd-dev libjpeg-dev pkg-config \
  ros-jazzy-diagnostic-msgs ros-jazzy-launch-ros \
  ros-jazzy-builtin-interfaces ros-jazzy-rosidl-default-generators \
  ros-jazzy-rosidl-default-runtime ros-jazzy-sensor-msgs \
  ros-jazzy-std-msgs
```

Build and install:

```bash
cd /path/to/Prism-ROS-adapter
source /opt/ros/jazzy/setup.bash
./scripts/install_ros2.sh /opt/prism-sdk /opt/prism-ros/jazzy
source /opt/prism-ros/jazzy/setup.bash
export AMENT_PREFIX_PATH="/opt/prism-ros/jazzy:${AMENT_PREFIX_PATH}"
export LD_LIBRARY_PATH="/opt/prism-sdk/lib:${LD_LIBRARY_PATH:-}"
```

Start the adapter:

```bash
ros2 launch prism_ros_driver prism.launch.py
```

To enable and configure LiDAR at launch, copy the ROS 2 YAML, edit its
`lidar_*` fields, and pass the copied file to the launch command:

```bash
cp "$(ros2 pkg prefix prism_ros_driver)/share/prism_ros_driver/config/default.yaml" \
  /tmp/prism-ros2.yaml
ros2 launch prism_ros_driver prism.launch.py config:=/tmp/prism-ros2.yaml
```

## Configuration

Defaults are in:

- ROS 1: `ros1_ws/src/prism_ros_driver/config/default.yaml`
- ROS 2: `ros2_ws/src/prism_ros_driver/config/default.yaml`

Important parameters:

| Parameter | Default | Meaning |
| --- | --- | --- |
| `device_serial` | empty | Empty selects the first Prism; otherwise uses the USB serial |
| `rklocal_socket` | `/run/prism/stream.sock` | RK-local builds only: local Agent Unix socket; not a network address |
| `navigation_enabled` | `true` | Poll native GNSS/RTK results and module status; does not start CORS |
| `gps_utc_leap_seconds` | `-1` | Verified GPS-minus-UTC seconds for ADRNAV; unknown leaves UTC stamp zero |
| `rover_rtcm_enabled` | `false` | Publish receiver RTCM3 output when available; not Host correction input |
| `camera_enabled` | `true` | Publish all four compressed camera streams |
| `camera_fps` | `0` | `0` uses device configuration; otherwise request 1–30 FPS |
| `board_imu_enabled` | `true` | Publish detected board IMUs |
| `imu_sensor_count` | `0` | `0` uses detected count; normally one or two |
| `imu_rate_hz` | `0` | `0` uses device configuration; production devices use 800 Hz |
| `lidar_enabled` | `false` | Start and publish the configured LiDAR |
| `lidar_model` | `mid360` | Must be `mid360`, `mid360s`, `mid360l` or `xt32` |
| `lidar_network_apply_on_start` | `false` | Compare the YAML network settings with the device and persist them before streams start |
| `lidar_network_enabled` | `true` | Saved RK LiDAR-interface enable state; separate from `lidar_enabled` |
| `lidar_host_ip` | `192.168.1.5` | IPv4 address assigned to the RK `end0` interface |
| `lidar_netmask` | `255.255.255.0` | Netmask for the RK-to-LiDAR link |
| `lidar_ip` | `192.168.1.3` | IPv4 address of the connected LiDAR |
| `require_synchronized_timestamps` | `true` | Drop samples that are not in the common RK time domain |
| `topic_prefix` | `/prism` | Prefix for all data topics |

`lidar_model` selects the SDK stream implementation when the adapter starts; it
is not a persisted device setting and cannot be changed while the adapter is
running. Set it in the ROS 1 or ROS 2 YAML together with `lidar_enabled: true`.
The launch files deliberately leave all `lidar_*` parameters to the YAML file
instead of silently overriding them with launch-argument defaults.

The network fields are also startup parameters, but they are read-only unless
`lidar_network_apply_on_start` is `true`. When enabled, the adapter first reads
the device configuration. It performs no write when the requested values
already match a persisted configuration; otherwise it saves the complete
network configuration before any stream starts. Invalid IPv4 values, a device
rejection, or an unverified save aborts startup with an error. For example, the
ROS 1 fields are:

```yaml
lidar_enabled: true
lidar_model: "mid360s"
lidar_network_apply_on_start: true
lidar_network_enabled: true
lidar_host_ip: "192.168.1.5"
lidar_netmask: "255.255.255.0"
lidar_ip: "192.168.1.3"
```

Put the same fields below `prism_ros_driver.ros__parameters` in the ROS 2 YAML.
`lidar_network_enabled` controls the persisted RK LiDAR interface, while
`lidar_enabled` controls whether this adapter process starts the LiDAR data
stream. In normal operation, set both to `true`.

LiDAR network settings can be managed through the ROS Adapter. The
`/prism/lidar/set_network` service persists `enabled`, the RK `end0` address,
netmask, and LiDAR address; `confirm` must be `true`. The adapter temporarily
pauses active streams for the configuration operation and then restores them.
Use `/prism/lidar/get_network` to read the saved and live interface state and
`/prism/lidar/probe_network` to apply/check the host-side configuration and
test target reachability. The adapter does not infer the model or IP address,
so both must match the connected LiDAR.

## Internal alignment and missing data

With the current matching device firmware, only internally aligned onboard IMU
samples are emitted. Startup or re-alignment can briefly produce no IMU messages;
other healthy streams continue. This does not require GNSS lock and does not
establish a UTC epoch. Preserve the device time domain when recording or fusing
external measurements. See the SDK time guide for the alignment/UTC distinction.
Unified automatic exposure uses the active cameras; the missing-camera state
remains visible. A shared USB/socket disconnection still ends the session.

## Docker build

This section covers **USB host Docker**.

Docker automatically selects the matching binary SDK prefix from the pinned
`third_party/Prism-SDK` submodule and copies it into the ROS image. It never
needs device implementation sources or compiles the USB SDK. To test an
alternative binary-only SDK prefix, set `PRISM_USB_SDK_PREFIX`; the directory
must contain the public headers, matching shared or static library, CMake
package files and udev rule:

```bash
PRISM_USB_SDK_PREFIX=/path/to/prism-sdk-prefix \
  ./scripts/docker_build.sh jazzy
```

On an ARM64 host no extra option is needed. To cross-test the ARM64 image on an
x86-64 Docker host with binfmt/QEMU enabled, set:

```bash
PRISM_ROS_ARCH=arm64 ./scripts/docker_build.sh jazzy
PRISM_ROS_ARCH=arm64 ./scripts/docker_smoke_test.sh jazzy
```

The build script first pulls ROS base images through `docker.1ms.run` and then
tags them with the standard `ros:*` name. It falls back to DaoCloud if the
primary pull does not finish within 15 minutes. Override the mirror prefixes
with `PRISM_DOCKER_MIRROR` and `PRISM_DOCKER_MIRROR_FALLBACK` when needed.
APT packages use the Tsinghua mirror by default. If it is unavailable, build with
`PRISM_APT_MIRROR=upstream` to retain the base image's signed upstream sources.
Hosted release builds use this option; package signature checks stay enabled.
For Rolling, pin a tested image digest in production because both its API and
base image move over time.

Build one image:

```bash
cd /path/to/Prism-ROS-adapter
./scripts/docker_build.sh noetic
./scripts/docker_build.sh jazzy
```

Run the ROS-independent clock-selection regression test:

```bash
cmake -S . -B build-common -DBUILD_TESTING=ON
cmake --build build-common
ctest --test-dir build-common --output-on-failure
```

Build the complete matrix:

```bash
./scripts/docker_build.sh all
```

Run with USB access:

```bash
./scripts/docker_run_ros1.sh
./scripts/docker_run_ros2.sh jazzy
```

Pass another command after the image/distro to inspect topics:

```bash
./scripts/docker_run_ros2.sh jazzy ros2 topic list
```

The run scripts use host networking and privileged USB access so they are
intended for development and hardware verification. The ROS 2 script also uses
the host IPC namespace; Fast DDS shared-memory transport otherwise discovers
publishers across the container boundary but cannot exchange large image
samples. Any ROS 2 subscriber in another container must use the same
`--network host --ipc host` settings. Production deployments should replace
`--privileged` with a narrower device/cgroup policy appropriate for the host.

## Quick verification

ROS 1:

```bash
rostopic hz /prism/camera0/image/compressed
rostopic hz /prism/imu0/data
rostopic hz /prism/lidar/points
rostopic hz /prism/lidar/imu
```

ROS 2:

```bash
ros2 topic hz /prism/camera0/image/compressed
ros2 topic hz /prism/imu0/data
ros2 topic hz /prism/lidar/points
ros2 topic hz /prism/lidar/imu
```

Inspect metadata and diagnostics:

```bash
ros2 topic echo --once /prism/camera/metadata
ros2 topic echo --once /diagnostics
ros2 service list | grep '^/prism/'
```

A healthy run has monotonically increasing device timestamps, nonzero camera,
IMU and LiDAR counters, no continuously growing dispatch-drop counter, and no
USB permission/version error. If the device opens in Viewer but not in Docker,
confirm no other process owns it and that `/dev/bus/usb` was passed into the
container.

For `/prism/lidar/points`, a healthy Mid-360/Mid-360S run reports approximately
10 Hz, normally contains about 20,000 points per message, and exposes
`offset_time` as `UINT32` at byte offset 16 with values in `[0, 100000000)` ns.
With a running ROS 2 node, validate all of these invariants over 30 messages:

```bash
python3 scripts/verify_lidar_pointcloud_ros2.py
```

## Update notes

- [Version 1.3.0 — network support, receive-loop and publication fixes](docs/update/v1.3.0.txt)
- [Version 1.4.2 — Color 413GSV0 and 413GSV0-Mono](docs/update/v1.4.2.txt)
- [Version 1.4.1 — SDK update and ROS 2 subscriber recovery](docs/update/v1.4.1.txt)
- [Version 1.4.0 — SDK and release update](docs/update/v1.4.0.txt)
- [Version 1.3.1 — network HELLO version negotiation](docs/update/v1.3.1.txt)
- [Version 1.2.0](docs/update/v1.2.0.md)
- [版本 1.2.0（中文）](docs/update/v1.2.0.zh-CN.md)

- [Version 1.0.1](docs/update/v1.0.1.md)
- [版本 1.0.1（中文）](docs/update/v1.0.1.zh-CN.md)
- [Version 1.0.0](docs/update/v1.0.0.md)
- [版本 1.0.0（中文）](docs/update/v1.0.0.zh-CN.md)

## Release-tag CI

Pushing a tag matching `v*` runs `.github/workflows/release-tag-test.yml`.
The workflow checks that the tag version matches all four ROS package
manifests, runs the ROS-independent unit tests, then builds and smoke-tests
ROS 1 Noetic and every supported ROS 2 distribution on both x86-64 and native
ARM64 runners. It verifies the pinned SDK submodule checksums and binary-only
runtime-prefix boundary before building. The workflow uses only the public
headers and platform-specific binary libraries in the SDK repository; it never
checks out Agent source.
After every matrix job succeeds, the tag workflow publishes a recursive source
archive containing the exact pinned SDK submodule as a GitHub Release.

GitHub-hosted runners have no Prism USB device or Mid-360. They verify source
compatibility, package installation, message interfaces, launch descriptions
and dynamic-library resolution. Camera, IMU and LiDAR streaming tests remain a
separate hardware qualification step on a controlled machine with the device
attached.
## Validation

Run `python3 scripts/verify_navigation_ros2.py` after sourcing the built ROS2
workspace for offline message serialization tests.
These tests do not connect hardware or start CORS.

Historical validation records under `docs/testing/` describe their original
versions only; they are not current interface documentation.

### Compact IMU batches

ROS1 and ROS2 publish `prism_ros_msgs/BatchIMUMessage` by default. Its seven
parallel arrays contain `timestamp_ns` (uint64) and six float64 SI components:
`acceleration_x/y/z` (m/s²), `angular_velocity_x/y/z` (rad/s). All arrays have the
same nonzero length. `header.stamp` is the first sample time and `header.frame_id`
identifies the sensor. Every sample keeps its original timestamp and precision;
there is no averaging, resampling, orientation, covariance or temperature field.
Existing source-sequence, timestamp and dispatch-loss diagnostics remain active.

`imu_batch_size` defaults to 16 (range 1–256); `imu_batch_max_delay_ms` defaults to
20 (range 1–100). These bound aggregation, not end-to-end middleware latency.
Board IMUs share a dispatch worker but publish on separate sensor topics; a batch
can be smaller when both sensors are present. Sparse streams and STOP flush
partial batches. Restart drains the previous acquisition before starting another.

Legacy `sensor_msgs/Imu` publishers are **not created by default**. Enable them
alongside batch topics with `publish_legacy_imu: true` in the YAML, ROS1
`_publish_legacy_imu:=true`, or ROS2 `--ros-args -p publish_legacy_imu:=true`.
The legacy samples keep the same timestamps/values and share batching latency.
For new rosbag recordings, subscribe to `/prism/imu0/batch` (and the other batch
topics as needed); legacy consumers must opt in explicitly.
