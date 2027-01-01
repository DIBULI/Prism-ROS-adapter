#pragma once

#include "prism_ros_adapter/navigation.hpp"

#include <array>
#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace prism_ros_adapter {

enum class LidarModel {
  Mid360,
  Mid360S,
  Xt32,
  Mid360L,
};

enum class LogLevel {
  Info,
  Warning,
  Error,
};

struct DriverConfig {
  // auto preserves the build's existing default (USB or RK-local).
  std::string transport = "auto";
  std::string network_host;
  int64_t network_port = 7443;
  int64_t network_connect_timeout_ms = 5000;
  // Name only: the password is never a ROS parameter or saved YAML value.
  std::string network_token_env = "PRISM_NETWORK_TOKEN";
  std::string device_serial;
  std::string rklocal_socket = "/run/prism/stream.sock";
  bool enable_navigation = true;
  bool enable_gnss_raw = true;
  // -1 leaves receiver GPST-to-UTC conversion unknown; never guess leap seconds.
  int32_t gps_utc_leap_seconds = -1;
  bool enable_rover_rtcm = false;
  bool enable_camera = true;
  bool enable_board_imu = true;
  bool enable_lidar = false;
  uint32_t camera_fps = 0;
  uint32_t imu_sensor_count = 0;
  uint32_t imu_rate_hz = 0;
  int64_t imu_batch_size = 16;
  int64_t imu_batch_max_delay_ms = 20;
  LidarModel lidar_model = LidarModel::Mid360;
  bool lidar_network_apply_on_start = false;
  bool lidar_network_enabled = true;
  std::string lidar_host_ip = "192.168.1.5";
  std::string lidar_netmask = "255.255.255.0";
  std::string lidar_ip = "192.168.1.3";
  bool require_synchronized_timestamps = true;
};

enum class CameraExposureMode {
  Automatic,
  Manual,
};

struct ExposureState {
  bool unified_automatic = false;
  uint8_t automatic_camera_mask = 0;
  uint8_t target_brightness = 0;
  std::array<uint32_t, 4> manual_exposure_time_us{};
  std::array<uint32_t, 4> gain_x1024{};
};

struct ExposureLimitsState {
  uint32_t min_exposure_time_us = 0;
  uint32_t max_exposure_time_us = 0;
  uint32_t effective_max_exposure_time_us = 0;
  uint32_t min_gain_x1024 = 0;
  uint32_t max_gain_x1024 = 0;
};

struct SystemTimeSyncState {
  int64_t before_offset_us = 0;
  int64_t applied_correction_us = 0;
  int64_t after_offset_us = 0;
  int64_t round_trip_us = 0;
  int64_t jitter_us = 0;
  uint32_t correction_passes = 0;
  bool system_time_set = false;
  bool ptp_hardware_clock_set = false;
  bool hardware_clock_set = false;
  bool verified = false;
  std::string rtc_device;
};

struct DeviceState {
  std::string host_sdk_version;
  std::string agent_version;
  std::string sensor_board_version;
  std::string combined_version;
  uint16_t agent_protocol_version = 0;
  std::string product_serial;
  std::string usb_serial;
  uint16_t vendor_id = 0;
  uint16_t product_id = 0;
  uint16_t info_version = 0;
  std::string usb_speed;
  bool usb3_connected = false;
  bool sensor_board_online = false;
  bool sensor_board_time_synced = false;
  uint8_t detected_camera_count = 0;
  uint8_t detected_imu_count = 0;
  uint8_t camera_present_mask = 0;
  uint8_t camera_streaming_mask = 0;
  uint8_t imu_present_mask = 0;
  uint8_t imu_receiving_mask = 0;
  uint8_t imu_time_synced_mask = 0;
  uint8_t imu_init_error_mask = 0;
  std::array<std::string, 2> imu_init_error_reason;
  uint16_t camera_fps = 0;
  uint16_t imu_fps = 0;
  uint8_t sensor_board_error_code = 0;
  uint32_t sensor_board_error_flags = 0;
  std::string sensor_board_error;
};

struct DeviceConfigurationState {
  uint32_t camera_fps = 0;
  uint32_t imu_rate_hz = 0;
  uint32_t mjpeg_quality = 0;
  uint32_t gnss_uart_baud = 460800;
  uint32_t generation = 0;
  bool persisted = false;
};

struct LidarStatusState {
  bool available = false;
  bool enabled = false;
  bool connected = false;
  bool receiving = false;
  std::string model;
  uint8_t device_type = 0;
  uint32_t handle = 0;
  uint64_t packet_count = 0;
  uint64_t point_count = 0;
  uint64_t dropped_point_count = 0;
  std::string serial;
  std::string lidar_ip;
  std::string error;
};

struct LidarPowerState {
  uint8_t model = 0;
  uint8_t state = 0; // 0 unknown, 1 running, 2 standby, 3 transitioning, 4 error.
  uint32_t vendor_state = 0;
};

struct LidarSpeedState {
  uint8_t model = 0;
  uint8_t mode = 0; // 0 unknown, 1 normal, 2 low; MID360S only.
  uint32_t device_type = 0;
};

struct LidarNetworkState {
  bool enabled = false;
  std::string host_ip;
  std::string netmask;
  std::string lidar_ip;
  bool interface_present = false;
  bool link_up = false;
  bool address_applied = false;
  bool same_subnet = false;
  bool target_reachable = false;
  bool persisted = false;
  int32_t error_code = 0;
  uint32_t generation = 0;
  std::string interface_name;
  std::string error;
};

enum class StreamCommand {
  Start,
  Stop,
  Restart,
};

struct StreamState {
  bool camera_enabled = false;
  bool board_imu_enabled = false;
  bool lidar_enabled = false;
  bool camera_active = false;
  bool board_imu_active = false;
  bool lidar_active = false;
  std::string lidar_model;
};

struct WifiHotspotState {
  bool present = false;
  bool enabled = false;
  bool running = false;
  bool access_point_running = false;
  bool dhcp_running = false;
  bool persisted = false;
  int32_t error_code = 0;
  std::string interface_name;
  std::string ssid;
  std::string address;
  std::string error;
};

struct CameraFrameSet {
  uint64_t timestamp_ns = 0;
  uint32_t host_frame_id = 0;
  uint32_t carrier_frame_id = 0;
  uint32_t width = 0;
  uint32_t height = 0;
  std::array<std::vector<uint8_t>, 4> jpeg;
  std::array<uint32_t, 4> exposure_us{};
  std::array<uint32_t, 4> analog_gain_x1024{};
  std::array<uint32_t, 4> digital_gain_x1024{};
};

struct BoardImuSample {
  uint8_t sensor_id = 0;
  uint32_t sample_id = 0;
  uint64_t timestamp_ns = 0;
  bool fsync_event = false;
  bool sample_gap = false;
  std::array<double, 3> acceleration_m_s2{};
  std::array<double, 3> angular_velocity_rad_s{};
  double temperature_c = 0.0;
};

struct LidarPoint {
  float x_m = 0.0F;
  float y_m = 0.0F;
  float z_m = 0.0F;
  uint8_t reflectivity = 0;
  uint8_t tag = 0;
  uint32_t offset_time_ns = 0;
  uint16_t ring = 0;
  uint8_t line = 0, line_valid = 0, return_id = 0, confidence = 0;
};

struct LidarPointBatch {
  uint32_t batch_id = 0;
  uint64_t timestamp_ns = 0;
  uint64_t timestamp_raw = 0;
  uint32_t time_interval_100ns = 0;
  bool explicit_point_times = false;
  std::vector<LidarPoint> points;
};

struct LidarImuSample {
  uint32_t sample_id = 0;
  uint64_t timestamp_ns = 0;
  uint64_t timestamp_raw_ns = 0;
  std::array<double, 3> acceleration_m_s2{};
  std::array<double, 3> angular_velocity_rad_s{};
};

struct DriverStatus {
  bool running = false;
  bool usb3_connected = false;
  bool sensor_board_online = false;
  bool sensor_board_time_synced = false;
  std::string product_serial;
  std::string state;
  std::string error;
  uint64_t camera_frame_sets = 0;
  std::array<uint64_t, 2> board_imu_samples{};
  uint64_t lidar_batches = 0;
  uint64_t lidar_points = 0;
  uint64_t lidar_imu_samples = 0;
  uint64_t lidar_raw_timestamp_selected = 0;
  uint64_t lidar_sdk_timestamp_selected = 0;
  uint64_t dropped_unsynchronized = 0;
  uint64_t dropped_camera_dispatch = 0;
  uint64_t camera_dispatch_depth = 0;
  uint64_t camera_dispatch_peak = 0;
  uint64_t dropped_lidar_dispatch = 0;
  uint64_t dropped_imu_dispatch = 0;
};

struct DriverCallbacks {
  std::function<void(const GnssTimingStatusState&)> gnss;
  std::function<void(const ReceiverPositionState&)> receiver;
  std::function<void(const GnssObservationsState&)> observations;
  std::function<void(const GnssRawState&)> gnss_raw;
  std::function<void(const GnssReceptionStatusState&)> reception;
  std::function<void(const TimeSyncRtkStatusState&)> rtk_module;
  std::function<void(const RtcmData&)> rover_rtcm;
  // Set up model-specific publishers after identity checks, before dispatch.
  std::function<void(bool)> configure_mono;
  std::function<void(const CameraFrameSet&)> camera;
  std::function<void(const BoardImuSample&)> board_imu;
  std::function<void(const std::vector<BoardImuSample>&)> board_imu_batch;
  std::function<void(const LidarPointBatch&)> lidar_points;
  std::function<void(const LidarImuSample&)> lidar_imu;
  std::function<void(const std::vector<LidarImuSample>&)> lidar_imu_batch;
  std::function<void(const DriverStatus&)> status;
  std::function<void(LogLevel, const std::string&)> log;
};

class Driver {
 public:
  Driver(DriverConfig config, DriverCallbacks callbacks);
  ~Driver();

  Driver(const Driver&) = delete;
  Driver& operator=(const Driver&) = delete;

  void run(const std::function<bool()>& keep_running);
  void requestStop() noexcept;

  ExposureState getExposure();
  ExposureState setTargetBrightness(uint8_t target_brightness);
  ExposureState setCameraExposure(uint8_t camera_index,
                                  CameraExposureMode mode,
                                  uint32_t exposure_time_us,
                                  uint32_t gain_x1024);
  ExposureLimitsState getExposureLimits();
  ExposureLimitsState setExposureLimits(uint32_t min_exposure_time_us,
                                        uint32_t max_exposure_time_us,
                                        uint32_t min_gain_x1024,
                                        uint32_t max_gain_x1024);
  SystemTimeSyncState synchronizeSystemTime();
  GnssTimingStatusState getGnssTiming();
  GnssReceptionStatusState getGnssReception();
  TimeSyncRtkStatusState getRtkModuleStatus();
  TimeSyncRtkVersionsState getRtkModuleVersions();
  TimeSyncCorsStatusState getCorsConfiguration();
  TimeSyncCorsStatusState setCorsConfiguration(CorsConfiguration configuration);
  TimeSyncRtkStatusState controlRtk(std::string command, uint32_t generation,
                                   bool allow_gga, uint32_t timeout_ms);
  ReceiverPositionState getReceiverPosition(bool rtk);
  TimeSyncPortStatusState getTimeSyncPort();
  TimeSyncPortStatusState setTimeSyncPort(uint32_t mode);
  ExposureState setUnifiedExposure(bool enabled);
  RoverRtcmStatusState setRoverRtcm(bool enable);
  DeviceState getDeviceInfo();
  DeviceConfigurationState getDeviceConfiguration();
  DeviceConfigurationState setDeviceConfiguration(
      bool set_camera_fps, uint32_t camera_fps, bool set_imu_rate_hz,
      uint32_t imu_rate_hz, bool set_mjpeg_quality, uint32_t mjpeg_quality,
      bool set_gnss_uart_baud, uint32_t gnss_uart_baud);
  LidarStatusState getLidarStatus();
  LidarPowerState getLidarPower(uint32_t timeout_ms);
  LidarPowerState setLidarStandby(bool standby, uint32_t timeout_ms);
  LidarSpeedState getLidarSpeed(uint32_t timeout_ms);
  LidarSpeedState setLidarSpeed(uint8_t mode, uint32_t timeout_ms);
  LidarNetworkState getLidarNetwork();
  LidarNetworkState setLidarNetwork(bool enabled, std::string host_ip,
                                    std::string netmask,
                                    std::string lidar_ip);
  LidarNetworkState probeLidarNetwork();
  StreamState getStreamState();
  StreamState controlStreams(StreamCommand command, bool camera,
                             bool board_imu, bool lidar);
  WifiHotspotState getWifiHotspot();
  WifiHotspotState setWifiHotspot(bool enabled);

 private:
#ifdef PRISM_ROS_DATA_HEALTH_TEST
  friend struct DriverDataHealthTest;
#endif
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace prism_ros_adapter
