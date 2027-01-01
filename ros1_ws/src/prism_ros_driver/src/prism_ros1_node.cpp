#include <prism_ros_msgs/BatchIMUMessage.h>
#include "prism_ros_adapter/imu_batch.hpp"
#include <prism_ros_msgs/GnssReceptionStatus.h>
#include <prism_ros_msgs/TimeSyncRtkStatus.h>
#include <prism_ros_msgs/TimeSyncRtkVersions.h>
#include <prism_ros_msgs/TimeSyncCorsStatus.h>
#include <prism_ros_msgs/GnssObservations.h>
#include <prism_ros_msgs/ReceiverPosition.h>
#include <prism_ros_msgs/GnssRawData.h>
#include <prism_ros_msgs/GetGnssReception.h>
#include <prism_ros_msgs/GetRtkModuleStatus.h>
#include <prism_ros_msgs/GetRtkModuleVersions.h>
#include <prism_ros_msgs/GetCorsConfiguration.h>
#include <prism_ros_msgs/SetCorsConfiguration.h>
#include <prism_ros_msgs/ControlRtk.h>
#include <prism_ros_msgs/SetTimeSyncPort.h>
#include <prism_ros_msgs/GetReceiverPosition.h>
#include <prism_ros_msgs/SetUnifiedExposure.h>
#include "prism_ros_adapter/driver.hpp"
#include "prism_ros_adapter/mono_image.hpp"
#include "prism_ros_adapter/navigation_conversion.hpp"
#include "prism_ros_adapter/navigation_fix.hpp"
#include <prism_ros_msgs/GnssTimingStatus.h>
#include <prism_ros_msgs/RtcmData.h>
#include <prism_ros_msgs/GetGnssTiming.h>
#include <prism_ros_msgs/GetTimeSyncPort.h>
#include <prism_ros_msgs/SetRoverRtcm.h>
#include <sensor_msgs/NavSatFix.h>


#include <diagnostic_msgs/DiagnosticArray.h>
#include <diagnostic_msgs/DiagnosticStatus.h>
#include <diagnostic_msgs/KeyValue.h>
#include <prism_ros_msgs/CameraFrameMetadata.h>
#include <prism_ros_msgs/ControlStreams.h>
#include <prism_ros_msgs/GetDeviceConfiguration.h>
#include <prism_ros_msgs/GetDeviceInfo.h>
#include <prism_ros_msgs/GetExposure.h>
#include <prism_ros_msgs/GetLidarNetwork.h>
#include <prism_ros_msgs/GetLidarStatus.h>
#include <prism_ros_msgs/GetLidarPower.h>
#include <prism_ros_msgs/GetLidarSpeed.h>
#include <prism_ros_msgs/SetLidarSpeed.h>
#include <prism_ros_msgs/SetLidarStandby.h>
#include <prism_ros_msgs/GetStreamState.h>
#include <prism_ros_msgs/GetWifiHotspot.h>
#include <prism_ros_msgs/ProbeLidarNetwork.h>
#include <prism_ros_msgs/SetCameraExposure.h>
#include <prism_ros_msgs/SetDeviceConfiguration.h>
#include <prism_ros_msgs/SetExposureLimits.h>
#include <prism_ros_msgs/SetLidarNetwork.h>
#include <prism_ros_msgs/SetTargetBrightness.h>
#include <prism_ros_msgs/SetWifiHotspot.h>
#include <prism_ros_msgs/SyncSystemTime.h>
#include <ros/ros.h>
#include <sensor_msgs/CompressedImage.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/PointField.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

namespace {

std::string topic(const std::string& prefix, const std::string& suffix) {
  if (prefix.empty() || prefix == "/") return "/" + suffix;
  return prefix.back() == '/' ? prefix + suffix : prefix + "/" + suffix;
}

ros::Time rosTime(uint64_t timestamp_ns) {
  ros::Time output;
  output.fromNSec(timestamp_ns);
  return output;
}

diagnostic_msgs::KeyValue keyValue(const std::string& key,
                                   const std::string& value) {
  diagnostic_msgs::KeyValue output;
  output.key = key;
  output.value = value;
  return output;
}

template <typename Response>
void fillExposure(Response& response,
                  const prism_ros_adapter::ExposureState& state) {
  response.unified_automatic = state.unified_automatic;
  response.automatic_camera_mask = state.automatic_camera_mask;
  response.target_brightness = state.target_brightness;
  std::copy(state.manual_exposure_time_us.begin(),
            state.manual_exposure_time_us.end(),
            response.manual_exposure_time_us.begin());
  std::copy(state.gain_x1024.begin(), state.gain_x1024.end(),
            response.gain_x1024.begin());
}

template <typename Response>
void fillExposureLimits(Response& response,
                        const prism_ros_adapter::ExposureLimitsState& state) {
  response.min_exposure_time_us = state.min_exposure_time_us;
  response.max_exposure_time_us = state.max_exposure_time_us;
  response.effective_max_exposure_time_us =
      state.effective_max_exposure_time_us;
  response.min_gain_x1024 = state.min_gain_x1024;
  response.max_gain_x1024 = state.max_gain_x1024;
}

template <typename Response>
void failService(Response& response, const std::exception& error) {
  response.success = false;
  response.message = error.what();
}

template <typename Message>
void fillDeviceInfo(Message& message,
                    const prism_ros_adapter::DeviceState& state) {
  message.host_sdk_version = state.host_sdk_version;
  message.agent_version = state.agent_version;
  message.sensor_board_version = state.sensor_board_version;
  message.combined_version = state.combined_version;
  message.agent_protocol_version = state.agent_protocol_version;
  message.product_serial = state.product_serial;
  message.usb_serial = state.usb_serial;
  message.vendor_id = state.vendor_id;
  message.product_id = state.product_id;
  message.info_version = state.info_version;
  message.usb_speed = state.usb_speed;
  message.usb3_connected = state.usb3_connected;
  message.sensor_board_online = state.sensor_board_online;
  message.sensor_board_time_synced = state.sensor_board_time_synced;
  message.detected_camera_count = state.detected_camera_count;
  message.detected_imu_count = state.detected_imu_count;
  message.camera_present_mask = state.camera_present_mask;
  message.camera_streaming_mask = state.camera_streaming_mask;
  message.imu_present_mask = state.imu_present_mask;
  message.imu_receiving_mask = state.imu_receiving_mask;
  message.imu_time_synced_mask = state.imu_time_synced_mask;
  message.imu_init_error_mask = state.imu_init_error_mask;
  std::copy(state.imu_init_error_reason.begin(),
            state.imu_init_error_reason.end(),
            message.imu_init_error_reason.begin());
  message.camera_fps = state.camera_fps;
  message.imu_fps = state.imu_fps;
  message.sensor_board_error_code = state.sensor_board_error_code;
  message.sensor_board_error_flags = state.sensor_board_error_flags;
  message.sensor_board_error = state.sensor_board_error;
}

template <typename Message>
void fillDeviceConfiguration(
    Message& message,
    const prism_ros_adapter::DeviceConfigurationState& state) {
  message.camera_fps = state.camera_fps;
  message.imu_rate_hz = state.imu_rate_hz;
  message.mjpeg_quality = state.mjpeg_quality;
  message.gnss_uart_baud = state.gnss_uart_baud;
  message.generation = state.generation;
  message.persisted = state.persisted;
}

template <typename Message>
void fillLidarStatus(Message& message,
                     const prism_ros_adapter::LidarStatusState& state) {
  message.available = state.available;
  message.enabled = state.enabled;
  message.connected = state.connected;
  message.receiving = state.receiving;
  message.model = state.model;
  message.device_type = state.device_type;
  message.handle = state.handle;
  message.packet_count = state.packet_count;
  message.point_count = state.point_count;
  message.dropped_point_count = state.dropped_point_count;
  message.serial = state.serial;
  message.lidar_ip = state.lidar_ip;
  message.error = state.error;
}

template <typename Message>
void fillLidarNetwork(Message& message,
                      const prism_ros_adapter::LidarNetworkState& state) {
  message.enabled = state.enabled;
  message.host_ip = state.host_ip;
  message.netmask = state.netmask;
  message.lidar_ip = state.lidar_ip;
  message.interface_present = state.interface_present;
  message.link_up = state.link_up;
  message.address_applied = state.address_applied;
  message.same_subnet = state.same_subnet;
  message.target_reachable = state.target_reachable;
  message.persisted = state.persisted;
  message.error_code = state.error_code;
  message.generation = state.generation;
  message.interface_name = state.interface_name;
  message.error = state.error;
}

template <typename Message>
void fillStreamState(Message& message,
                     const prism_ros_adapter::StreamState& state) {
  message.camera_enabled = state.camera_enabled;
  message.board_imu_enabled = state.board_imu_enabled;
  message.lidar_enabled = state.lidar_enabled;
  message.camera_active = state.camera_active;
  message.board_imu_active = state.board_imu_active;
  message.lidar_active = state.lidar_active;
  message.lidar_model = state.lidar_model;
}

template <typename Message>
void fillWifiHotspot(Message& message,
                     const prism_ros_adapter::WifiHotspotState& state) {
  message.present = state.present;
  message.enabled = state.enabled;
  message.running = state.running;
  message.access_point_running = state.access_point_running;
  message.dhcp_running = state.dhcp_running;
  message.persisted = state.persisted;
  message.error_code = state.error_code;
  message.interface_name = state.interface_name;
  message.ssid = state.ssid;
  message.address = state.address;
  message.error = state.error;
}

prism_ros_adapter::StreamCommand parseStreamCommand(
    const std::string& command) {
  if (command == "start") return prism_ros_adapter::StreamCommand::Start;
  if (command == "stop") return prism_ros_adapter::StreamCommand::Stop;
  if (command == "restart") return prism_ros_adapter::StreamCommand::Restart;
  throw std::invalid_argument("stream command must be start, stop, or restart");
}

class PrismRos1Node {
 public:
  PrismRos1Node() : private_node_("~") {
    prism_ros_adapter::DriverConfig config;
    private_node_.param("navigation_enabled", config.enable_navigation, true);
    private_node_.param("gnss_raw_enabled", config.enable_gnss_raw, true);
    private_node_.param("gps_utc_leap_seconds", config.gps_utc_leap_seconds, -1);
    private_node_.param("rover_rtcm_enabled", config.enable_rover_rtcm, false);
    private_node_.param("device_serial", config.device_serial, std::string{});
    private_node_.param("transport", config.transport, std::string("auto"));
    private_node_.param("network_host", config.network_host, std::string{});
    int network_port = 7443;
    int network_timeout = 5000;
    private_node_.param("network_port", network_port, network_port);
    private_node_.param("network_connect_timeout_ms", network_timeout, network_timeout);
    config.network_port = network_port;
    config.network_connect_timeout_ms = network_timeout;
    private_node_.param("network_token_env", config.network_token_env,
                        std::string("PRISM_NETWORK_TOKEN"));
    private_node_.param("camera_enabled", config.enable_camera, true);
    private_node_.param("board_imu_enabled", config.enable_board_imu, true);
    private_node_.param("lidar_enabled", config.enable_lidar, false);
    int camera_fps = 0;
    int imu_sensor_count = 0;
    int imu_rate_hz = 0;
    private_node_.param("camera_fps", camera_fps, 0);
    private_node_.param("imu_sensor_count", imu_sensor_count, 0);
    private_node_.param("imu_rate_hz", imu_rate_hz, 0);
    config.camera_fps = static_cast<uint32_t>(std::max(0, camera_fps));
    config.imu_sensor_count =
        static_cast<uint32_t>(std::max(0, imu_sensor_count));
    config.imu_rate_hz = static_cast<uint32_t>(std::max(0, imu_rate_hz));
    bool publish_legacy_imu = false;
    int imu_batch_size = 16, imu_batch_max_delay_ms = 20;
    private_node_.param("publish_legacy_imu", publish_legacy_imu, false);
    private_node_.param("imu_batch_size", imu_batch_size, 16);
    private_node_.param("imu_batch_max_delay_ms", imu_batch_max_delay_ms, 20);
    config.imu_batch_size = imu_batch_size;
    config.imu_batch_max_delay_ms = imu_batch_max_delay_ms;
    private_node_.param("require_synchronized_timestamps",
                        config.require_synchronized_timestamps, true);
    std::string lidar_model = "mid360";
    private_node_.param("lidar_model", lidar_model, lidar_model);
    if (lidar_model == "mid360") {
      config.lidar_model = prism_ros_adapter::LidarModel::Mid360;
    } else if (lidar_model == "xt32") {
      config.lidar_model = prism_ros_adapter::LidarModel::Xt32;
    } else if (lidar_model == "mid360s") {
      config.lidar_model = prism_ros_adapter::LidarModel::Mid360S;
    } else if (lidar_model == "mid360l") {
      config.lidar_model = prism_ros_adapter::LidarModel::Mid360L;
    } else {
      throw std::invalid_argument("~lidar_model must be mid360, mid360s, mid360l or xt32");
    }
    private_node_.param("lidar_network_apply_on_start",
                        config.lidar_network_apply_on_start, false);
    private_node_.param("lidar_network_enabled",
                        config.lidar_network_enabled, true);
    private_node_.param("lidar_host_ip", config.lidar_host_ip,
                        std::string("192.168.1.5"));
    private_node_.param("lidar_netmask", config.lidar_netmask,
                        std::string("255.255.255.0"));
    private_node_.param("lidar_ip", config.lidar_ip,
                        std::string("192.168.1.3"));

    private_node_.param("topic_prefix", topic_prefix_, std::string("/prism"));
    private_node_.param("camera_frame_prefix", camera_frame_prefix_,
                        std::string("prism_camera_"));
    private_node_.param("board_imu_frame_prefix", board_imu_frame_prefix_,
                        std::string("prism_imu_"));
    private_node_.param("lidar_frame", lidar_frame_,
                        std::string("prism_lidar"));
    private_node_.param("lidar_imu_frame", lidar_imu_frame_,
                        std::string("prism_lidar_imu"));

    for (size_t i = 0; i < camera_publishers_.size(); ++i) {
      camera_publishers_[i] = node_.advertise<sensor_msgs::CompressedImage>(
          topic(topic_prefix_, "camera" + std::to_string(i) +
                                   "/image/compressed"),
          8);
    }
    camera_metadata_publisher_ =
        node_.advertise<prism_ros_msgs::CameraFrameMetadata>(
            topic(topic_prefix_, "camera/metadata"), 8);
    for (size_t i = 0; i < board_imu_publishers_.size(); ++i) {
      board_imu_batch_publishers_[i] = node_.advertise<prism_ros_msgs::BatchIMUMessage>(
          topic(topic_prefix_, "imu" + std::to_string(i) + "/batch"), 128);
      if (publish_legacy_imu) board_imu_publishers_[i] = node_.advertise<sensor_msgs::Imu>(
          topic(topic_prefix_, "imu" + std::to_string(i) + "/data"), 512);
    }
    lidar_publisher_ = node_.advertise<sensor_msgs::PointCloud2>(
        topic(topic_prefix_, "lidar/points"), 4);
    lidar_imu_batch_publisher_ = node_.advertise<prism_ros_msgs::BatchIMUMessage>(
        topic(topic_prefix_, "lidar/imu/batch"), 128);
    if (publish_legacy_imu) lidar_imu_publisher_ = node_.advertise<sensor_msgs::Imu>(
        topic(topic_prefix_, "lidar/imu"), 256);
    diagnostics_publisher_ = node_.advertise<diagnostic_msgs::DiagnosticArray>(
        "/diagnostics", 4);

    createNavigation();
    prism_ros_adapter::DriverCallbacks callbacks;
    callbacks.gnss = [this](const auto& value) { publishGnss(value); };
    callbacks.receiver = [this](const auto& value) { publishReceiver(value); };
    callbacks.reception = [this](const auto& value) {
      prism_ros_msgs::GnssReceptionStatus message;
      prism_ros_adapter::copyGnssReceptionStatus(message, value);
      reception_publisher_.publish(message);
    };
    callbacks.rtk_module = [this](const auto& value) {
      prism_ros_msgs::TimeSyncRtkStatus message;
      prism_ros_adapter::copyTimeSyncRtkStatus(message, value);
      rtk_module_publisher_.publish(message);
    };
    callbacks.observations = [this](const auto& value) {
      prism_ros_msgs::GnssObservations message;
      prism_ros_adapter::copyGnssObservations(message, value);
      observations_publisher_.publish(message);
    };
    callbacks.rover_rtcm = [this](const auto& value) { publishRoverRtcm(value); };
    callbacks.gnss_raw = [this](const auto& value) {
      prism_ros_msgs::GnssRawData message;
      prism_ros_adapter::copyGnssRaw(message,value);
      message.header.stamp=rosTime(value.host_received_ns);
      if(value.channel==0||value.channel==1) gnss_raw_publisher_.publish(message);
      if(value.channel==0||value.channel==2) cors_raw_publisher_.publish(message);
    };
    callbacks.configure_mono = [this](bool mono) {
      mono_publishers_ = {};
      if (!mono) return;
      for (size_t i = 0; i < mono_publishers_.size(); ++i) {
        mono_publishers_[i] = node_.advertise<sensor_msgs::Image>(
            topic(topic_prefix_, "camera" + std::to_string(i) + "/image_mono"), 2);
      }
    };
    callbacks.camera = [this](const auto& value) { publishCamera(value); };
    callbacks.board_imu_batch = [this](const auto& values) { publishBoardImuBatch(values); };
    if (publish_legacy_imu) callbacks.board_imu = [this](const auto& value) { publishBoardImu(value); };
    callbacks.lidar_points =
        [this](const auto& value) { publishLidar(value); };
    callbacks.lidar_imu_batch = [this](const auto& values) { publishLidarImuBatch(values); };
    if (publish_legacy_imu) callbacks.lidar_imu =
        [this](const auto& value) { publishLidarImu(value); };
    callbacks.status = [this](const auto& value) { publishStatus(value); };
    callbacks.log = [](prism_ros_adapter::LogLevel level,
                       const std::string& text) {
      if (level == prism_ros_adapter::LogLevel::Error) {
        ROS_ERROR_STREAM(text);
      } else if (level == prism_ros_adapter::LogLevel::Warning) {
        ROS_WARN_STREAM(text);
      } else {
        ROS_INFO_STREAM(text);
      }
    };
    driver_ = std::make_unique<prism_ros_adapter::Driver>(
        std::move(config), std::move(callbacks));
    createServices();
  }

  void run() { driver_->run([]() { return ros::ok(); }); }

 private:
  void createServices() {
    createNavigationServices();
    get_exposure_service_ = node_.advertiseService(
        topic(topic_prefix_, "camera/get_exposure"),
        &PrismRos1Node::getExposure, this);
    set_target_brightness_service_ = node_.advertiseService(
        topic(topic_prefix_, "camera/set_target_brightness"),
        &PrismRos1Node::setTargetBrightness, this);
    set_camera_exposure_service_ = node_.advertiseService(
        topic(topic_prefix_, "camera/set_exposure"),
        &PrismRos1Node::setCameraExposure, this);
    set_exposure_limits_service_ = node_.advertiseService(
        topic(topic_prefix_, "camera/set_exposure_limits"),
        &PrismRos1Node::setExposureLimits, this);
    sync_system_time_service_ = node_.advertiseService(
        topic(topic_prefix_, "system/sync_time"),
        &PrismRos1Node::syncSystemTime, this);
    get_device_info_service_ = node_.advertiseService(
        topic(topic_prefix_, "device/get_info"),
        &PrismRos1Node::getDeviceInfo, this);
    get_device_configuration_service_ = node_.advertiseService(
        topic(topic_prefix_, "device/get_configuration"),
        &PrismRos1Node::getDeviceConfiguration, this);
    set_device_configuration_service_ = node_.advertiseService(
        topic(topic_prefix_, "device/set_configuration"),
        &PrismRos1Node::setDeviceConfiguration, this);
    get_lidar_status_service_ = node_.advertiseService(
        topic(topic_prefix_, "lidar/get_status"),
        &PrismRos1Node::getLidarStatus, this);
    get_lidar_network_service_ = node_.advertiseService(
        topic(topic_prefix_, "lidar/get_network"),
        &PrismRos1Node::getLidarNetwork, this);
    set_lidar_network_service_ = node_.advertiseService(
        topic(topic_prefix_, "lidar/set_network"),
        &PrismRos1Node::setLidarNetwork, this);
    probe_lidar_network_service_ = node_.advertiseService(
        topic(topic_prefix_, "lidar/probe_network"),
        &PrismRos1Node::probeLidarNetwork, this);
    get_stream_state_service_ = node_.advertiseService(
        topic(topic_prefix_, "streams/get_state"),
        &PrismRos1Node::getStreamState, this);
    control_streams_service_ = node_.advertiseService(
        topic(topic_prefix_, "streams/control"),
        &PrismRos1Node::controlStreams, this);
    get_wifi_hotspot_service_ = node_.advertiseService(
        topic(topic_prefix_, "wifi/get_hotspot"),
        &PrismRos1Node::getWifiHotspot, this);
    set_wifi_hotspot_service_ = node_.advertiseService(
        topic(topic_prefix_, "wifi/set_hotspot"),
        &PrismRos1Node::setWifiHotspot, this);
  }

  bool getExposure(prism_ros_msgs::GetExposure::Request&,
                   prism_ros_msgs::GetExposure::Response& response) {
    try {
      fillExposure(response, driver_->getExposure());
      fillExposureLimits(response, driver_->getExposureLimits());
      response.success = true;
      response.message = "ok";
    } catch (const std::exception& error) {
      failService(response, error);
    }
    return true;
  }

  bool setTargetBrightness(
      prism_ros_msgs::SetTargetBrightness::Request& request,
      prism_ros_msgs::SetTargetBrightness::Response& response) {
    try {
      fillExposure(response,
                   driver_->setTargetBrightness(request.target_brightness));
      response.success = true;
      response.message = "ok";
    } catch (const std::exception& error) {
      failService(response, error);
    }
    return true;
  }

  bool setCameraExposure(
      prism_ros_msgs::SetCameraExposure::Request& request,
      prism_ros_msgs::SetCameraExposure::Response& response) {
    try {
      const auto mode =
          request.automatic
              ? prism_ros_adapter::CameraExposureMode::Automatic
              : prism_ros_adapter::CameraExposureMode::Manual;
      fillExposure(response,
                   driver_->setCameraExposure(
                       request.camera_index, mode, request.exposure_time_us,
                       request.gain_x1024));
      response.success = true;
      response.message = "ok";
    } catch (const std::exception& error) {
      failService(response, error);
    }
    return true;
  }

  bool setExposureLimits(
      prism_ros_msgs::SetExposureLimits::Request& request,
      prism_ros_msgs::SetExposureLimits::Response& response) {
    try {
      fillExposureLimits(
          response,
          driver_->setExposureLimits(
              request.min_exposure_time_us, request.max_exposure_time_us,
              request.min_gain_x1024, request.max_gain_x1024));
      response.success = true;
      response.message = "ok";
    } catch (const std::exception& error) {
      failService(response, error);
    }
    return true;
  }

  bool syncSystemTime(prism_ros_msgs::SyncSystemTime::Request& request,
                      prism_ros_msgs::SyncSystemTime::Response& response) {
    if (!request.confirm) {
      response.success = false;
      response.message =
          "set confirm=true to pause streams and synchronize the device to "
          "the host clock";
      return true;
    }
    try {
      const auto state = driver_->synchronizeSystemTime();
      response.before_offset_us = state.before_offset_us;
      response.applied_correction_us = state.applied_correction_us;
      response.after_offset_us = state.after_offset_us;
      response.round_trip_us = state.round_trip_us;
      response.jitter_us = state.jitter_us;
      response.correction_passes = state.correction_passes;
      response.system_time_set = state.system_time_set;
      response.ptp_hardware_clock_set = state.ptp_hardware_clock_set;
      response.hardware_clock_set = state.hardware_clock_set;
      response.verified = state.verified;
      response.rtc_device = state.rtc_device;
      response.success = state.verified;
      response.message = state.verified
                             ? "device synchronized to host clock"
                             : "time synchronization was not verified";
    } catch (const std::exception& error) {
      failService(response, error);
    }
    return true;
  }

  bool getDeviceInfo(prism_ros_msgs::GetDeviceInfo::Request&,
                     prism_ros_msgs::GetDeviceInfo::Response& response) {
    try {
      fillDeviceInfo(response.info, driver_->getDeviceInfo());
      response.success = true;
      response.message = "ok";
    } catch (const std::exception& error) {
      failService(response, error);
    }
    return true;
  }

  bool getDeviceConfiguration(
      prism_ros_msgs::GetDeviceConfiguration::Request&,
      prism_ros_msgs::GetDeviceConfiguration::Response& response) {
    try {
      fillDeviceConfiguration(response.configuration,
                              driver_->getDeviceConfiguration());
      response.success = true;
      response.message = "ok";
    } catch (const std::exception& error) {
      failService(response, error);
    }
    return true;
  }

  bool setDeviceConfiguration(
      prism_ros_msgs::SetDeviceConfiguration::Request& request,
      prism_ros_msgs::SetDeviceConfiguration::Response& response) {
    if (!request.confirm) {
      response.success = false;
      response.message =
          "set confirm=true to persist the selected device fields";
      return true;
    }
    try {
      const auto state = driver_->setDeviceConfiguration(
          request.set_camera_fps, request.camera_fps,
          request.set_imu_rate_hz, request.imu_rate_hz,
          request.set_mjpeg_quality, request.mjpeg_quality,
          request.set_gnss_uart_baud, request.gnss_uart_baud);
      fillDeviceConfiguration(response.configuration, state);
      response.success = state.persisted;
      response.message = state.persisted
                             ? "device configuration persisted"
                             : "device configuration was not persisted";
    } catch (const std::exception& error) {
      failService(response, error);
    }
    return true;
  }

  bool getLidarSpeed(prism_ros_msgs::GetLidarSpeed::Request& request,
                     prism_ros_msgs::GetLidarSpeed::Response& response) {
    try {
      const auto s = driver_->getLidarSpeed(request.timeout_ms);
      response.model=s.model; response.mode=s.mode; response.device_type=s.device_type;
      response.success=true; response.message="ok";
    } catch (const std::exception& error) { failService(response, error); }
    return true;
  }
  bool setLidarSpeed(prism_ros_msgs::SetLidarSpeed::Request& request,
                     prism_ros_msgs::SetLidarSpeed::Response& response) {
    try {
      if (!request.confirm) throw std::invalid_argument("confirm must be true");
      const auto s = driver_->setLidarSpeed(request.mode, request.timeout_ms);
      response.model=s.model; response.mode=s.mode; response.device_type=s.device_type;
      response.success=true; response.message="ok";
    } catch (const std::exception& error) { failService(response, error); }
    return true;
  }
  bool getLidarPower(prism_ros_msgs::GetLidarPower::Request& request,
                     prism_ros_msgs::GetLidarPower::Response& response) {
    try {
      const auto s = driver_->getLidarPower(request.timeout_ms);
      response.model=s.model; response.state=s.state; response.vendor_state=s.vendor_state;
      response.success=true; response.message="ok";
    } catch (const std::exception& error) { failService(response, error); }
    return true;
  }
  bool setLidarStandby(prism_ros_msgs::SetLidarStandby::Request& request,
                       prism_ros_msgs::SetLidarStandby::Response& response) {
    try {
      if (!request.confirm) throw std::invalid_argument("confirm must be true");
      const auto s = driver_->setLidarStandby(request.standby, request.timeout_ms);
      response.model=s.model; response.state=s.state; response.vendor_state=s.vendor_state;
      response.success=true; response.message="ok";
    } catch (const std::exception& error) { failService(response, error); }
    return true;
  }
  bool getLidarStatus(prism_ros_msgs::GetLidarStatus::Request&,
                      prism_ros_msgs::GetLidarStatus::Response& response) {
    try {
      fillLidarStatus(response.status, driver_->getLidarStatus());
      response.success = true;
      response.message = "ok";
    } catch (const std::exception& error) {
      failService(response, error);
    }
    return true;
  }

  bool getLidarNetwork(prism_ros_msgs::GetLidarNetwork::Request&,
                       prism_ros_msgs::GetLidarNetwork::Response& response) {
    try {
      const auto state = driver_->getLidarNetwork();
      fillLidarNetwork(response.status, state);
      response.success = state.error_code == 0;
      response.message = state.error.empty() ? "ok" : state.error;
    } catch (const std::exception& error) {
      failService(response, error);
    }
    return true;
  }

  bool setLidarNetwork(prism_ros_msgs::SetLidarNetwork::Request& request,
                       prism_ros_msgs::SetLidarNetwork::Response& response) {
    if (!request.confirm) {
      response.success = false;
      response.message =
          "set confirm=true to persist the LiDAR network settings";
      return true;
    }
    try {
      const auto state = driver_->setLidarNetwork(
          request.enabled, request.host_ip, request.netmask,
          request.lidar_ip);
      fillLidarNetwork(response.status, state);
      response.success = state.persisted && state.error_code == 0;
      response.message =
          state.error.empty()
              ? (state.persisted ? "LiDAR network persisted"
                                 : "LiDAR network was not persisted")
              : state.error;
    } catch (const std::exception& error) {
      failService(response, error);
    }
    return true;
  }

  bool probeLidarNetwork(prism_ros_msgs::ProbeLidarNetwork::Request&,
                         prism_ros_msgs::ProbeLidarNetwork::Response& response) {
    try {
      const auto state = driver_->probeLidarNetwork();
      fillLidarNetwork(response.status, state);
      response.success = state.error_code == 0 && state.target_reachable;
      response.message =
          state.error.empty()
              ? (state.target_reachable ? "LiDAR is reachable"
                                        : "LiDAR is not reachable")
              : state.error;
    } catch (const std::exception& error) {
      failService(response, error);
    }
    return true;
  }

  bool getStreamState(prism_ros_msgs::GetStreamState::Request&,
                      prism_ros_msgs::GetStreamState::Response& response) {
    try {
      fillStreamState(response.state, driver_->getStreamState());
      response.success = true;
      response.message = "ok";
    } catch (const std::exception& error) {
      failService(response, error);
    }
    return true;
  }

  bool controlStreams(prism_ros_msgs::ControlStreams::Request& request,
                      prism_ros_msgs::ControlStreams::Response& response) {
    try {
      const auto command = parseStreamCommand(request.command);
      fillStreamState(response.state,
                      driver_->controlStreams(command, request.camera,
                                              request.board_imu,
                                              request.lidar));
      response.success = true;
      response.message = "stream command completed";
    } catch (const std::exception& error) {
      failService(response, error);
    }
    return true;
  }

  bool getWifiHotspot(prism_ros_msgs::GetWifiHotspot::Request&,
                      prism_ros_msgs::GetWifiHotspot::Response& response) {
    try {
      const auto state = driver_->getWifiHotspot();
      fillWifiHotspot(response.status, state);
      response.success = state.error_code == 0;
      response.message = state.error.empty() ? "ok" : state.error;
    } catch (const std::exception& error) {
      failService(response, error);
    }
    return true;
  }

  bool setWifiHotspot(prism_ros_msgs::SetWifiHotspot::Request& request,
                      prism_ros_msgs::SetWifiHotspot::Response& response) {
    if (!request.confirm) {
      response.success = false;
      response.message =
          "set confirm=true to persist the Wi-Fi hotspot setting";
      return true;
    }
    try {
      const auto state = driver_->setWifiHotspot(request.enabled);
      fillWifiHotspot(response.status, state);
      response.success = state.persisted && state.error_code == 0;
      response.message =
          state.error.empty()
              ? (state.persisted ? "Wi-Fi hotspot setting persisted"
                                 : "Wi-Fi setting was not persisted")
              : state.error;
    } catch (const std::exception& error) {
      failService(response, error);
    }
    return true;
  }

  void createNavigation() {
    gnss_publisher_ = node_.advertise<prism_ros_msgs::GnssTimingStatus>(topic(topic_prefix_, "gnss/timing"), 32);
    reception_publisher_ = node_.advertise<prism_ros_msgs::GnssReceptionStatus>(topic(topic_prefix_, "gnss/reception"), 32);
    rtk_module_publisher_ = node_.advertise<prism_ros_msgs::TimeSyncRtkStatus>(topic(topic_prefix_, "rtk/status"), 32);
    observations_publisher_ = node_.advertise<prism_ros_msgs::GnssObservations>(topic(topic_prefix_, "gnss/observations"), 32);
    gnss_raw_publisher_ = node_.advertise<prism_ros_msgs::GnssRawData>(topic(topic_prefix_, "gnss/raw"), 1024);
    cors_raw_publisher_ = node_.advertise<prism_ros_msgs::GnssRawData>(topic(topic_prefix_, "rtk/cors_rtcm"), 1024);
    gnss_receiver_publisher_ = node_.advertise<prism_ros_msgs::ReceiverPosition>(topic(topic_prefix_, "gnss/receiver"), 32);
    rtk_receiver_publisher_ = node_.advertise<prism_ros_msgs::ReceiverPosition>(topic(topic_prefix_, "rtk/receiver"), 32);
    rover_rtcm_publisher_ = node_.advertise<prism_ros_msgs::RtcmData>(topic(topic_prefix_, "gnss/rover_rtcm"), 1024);
    gnss_fix_publisher_ = node_.advertise<sensor_msgs::NavSatFix>(topic(topic_prefix_, "gnss/fix"), 10);
    rtk_fix_publisher_ = node_.advertise<sensor_msgs::NavSatFix>(topic(topic_prefix_, "rtk/fix"), 10);
  }

  void createNavigationServices() {
    navigation_services_.push_back(node_.advertiseService(topic(topic_prefix_, "lidar/get_speed"), &PrismRos1Node::getLidarSpeed, this));
    navigation_services_.push_back(node_.advertiseService(topic(topic_prefix_, "lidar/set_speed"), &PrismRos1Node::setLidarSpeed, this));
    navigation_services_.push_back(node_.advertiseService(topic(topic_prefix_, "lidar/get_power"), &PrismRos1Node::getLidarPower, this));
    navigation_services_.push_back(node_.advertiseService(topic(topic_prefix_, "lidar/set_standby"), &PrismRos1Node::setLidarStandby, this));
    navigation_services_.push_back(node_.advertiseService(topic(topic_prefix_, "gnss/get_timing"), &PrismRos1Node::handleGetGnssTiming, this));
    navigation_services_.push_back(node_.advertiseService(topic(topic_prefix_, "system/get_timesync_port"), &PrismRos1Node::handleGetTimeSyncPort, this));
    navigation_services_.push_back(node_.advertiseService(topic(topic_prefix_, "gnss/set_rover_rtcm"), &PrismRos1Node::handleSetRoverRtcm, this));
    navigation_services_.push_back(node_.advertiseService(topic(topic_prefix_, "gnss/get_reception"), &PrismRos1Node::handleGetGnssReception, this));
    navigation_services_.push_back(node_.advertiseService(topic(topic_prefix_, "rtk/get_status"), &PrismRos1Node::handleGetRtkModuleStatus, this));
    navigation_services_.push_back(node_.advertiseService(topic(topic_prefix_, "rtk/get_versions"), &PrismRos1Node::handleGetRtkModuleVersions, this));
    navigation_services_.push_back(node_.advertiseService(topic(topic_prefix_, "rtk/get_cors"), &PrismRos1Node::handleGetCorsConfiguration, this));
    navigation_services_.push_back(node_.advertiseService(topic(topic_prefix_, "rtk/set_cors"), &PrismRos1Node::handleSetCorsConfiguration, this));
    navigation_services_.push_back(node_.advertiseService(topic(topic_prefix_, "rtk/control"), &PrismRos1Node::handleControlRtk, this));
    navigation_services_.push_back(node_.advertiseService(topic(topic_prefix_, "system/set_timesync_port"), &PrismRos1Node::handleSetTimeSyncPort, this));
    navigation_services_.push_back(node_.advertiseService(topic(topic_prefix_, "rtk/get_receiver_position"), &PrismRos1Node::handleGetReceiverPosition, this));
    navigation_services_.push_back(node_.advertiseService(topic(topic_prefix_, "camera/set_unified_exposure"), &PrismRos1Node::handleSetUnifiedExposure, this));
  }

  bool handleGetGnssTiming(prism_ros_msgs::GetGnssTiming::Request& request, prism_ros_msgs::GetGnssTiming::Response& response) {
    (void)request;
    try {
      prism_ros_adapter::copyGnssTimingStatus(response.status, driver_->getGnssTiming());
      response.success = true;
      response.message = "ok";
    } catch (const std::exception& error) { failService(response, error); }
    return true;
  }

  bool handleGetTimeSyncPort(prism_ros_msgs::GetTimeSyncPort::Request& request, prism_ros_msgs::GetTimeSyncPort::Response& response) {
    (void)request;
    try {
      prism_ros_adapter::copyTimeSyncPortStatus(response.status, driver_->getTimeSyncPort());
      response.success = true;
      response.message = "ok";
    } catch (const std::exception& error) { failService(response, error); }
    return true;
  }

  bool handleSetRoverRtcm(prism_ros_msgs::SetRoverRtcm::Request& request, prism_ros_msgs::SetRoverRtcm::Response& response) {
    (void)request;
    try {
      prism_ros_adapter::copyRoverRtcmStatus(response.status, driver_->setRoverRtcm(request.enable));
      response.success = true;
      response.message = "ok";
    } catch (const std::exception& error) { failService(response, error); }
    return true;
  }

  bool handleGetGnssReception(prism_ros_msgs::GetGnssReception::Request& request, prism_ros_msgs::GetGnssReception::Response& response) {
    (void)request;
    try {
      prism_ros_adapter::copyGnssReceptionStatus(response.status, driver_->getGnssReception());
      response.success = true;
      response.message = "ok";
    } catch (const std::exception& error) { failService(response, error); }
    return true;
  }

  bool handleGetRtkModuleStatus(prism_ros_msgs::GetRtkModuleStatus::Request& request, prism_ros_msgs::GetRtkModuleStatus::Response& response) {
    (void)request;
    try {
      prism_ros_adapter::copyTimeSyncRtkStatus(response.status, driver_->getRtkModuleStatus());
      response.success = true;
      response.message = "ok";
    } catch (const std::exception& error) { failService(response, error); }
    return true;
  }

  bool handleGetRtkModuleVersions(prism_ros_msgs::GetRtkModuleVersions::Request& request, prism_ros_msgs::GetRtkModuleVersions::Response& response) {
    (void)request;
    try {
      prism_ros_adapter::copyTimeSyncRtkVersions(response.status, driver_->getRtkModuleVersions());
      response.success = true;
      response.message = "ok";
    } catch (const std::exception& error) { failService(response, error); }
    return true;
  }

  bool handleGetCorsConfiguration(prism_ros_msgs::GetCorsConfiguration::Request& request, prism_ros_msgs::GetCorsConfiguration::Response& response) {
    (void)request;
    try {
      prism_ros_adapter::copyTimeSyncCorsStatus(response.status, driver_->getCorsConfiguration());
      response.success = true;
      response.message = "ok";
    } catch (const std::exception& error) { failService(response, error); }
    return true;
  }

  bool handleSetCorsConfiguration(prism_ros_msgs::SetCorsConfiguration::Request& request, prism_ros_msgs::SetCorsConfiguration::Response& response) {
    (void)request;
    try {
      if (!request.confirm) throw std::invalid_argument("set confirm=true for this operation");
      prism_ros_adapter::copyTimeSyncCorsStatus(response.status, driver_->setCorsConfiguration({static_cast<bool>(request.enabled), request.ip, request.mountpoint, request.username, request.password, request.port}));
      response.success = true;
      response.message = "ok";
    } catch (const std::exception& error) { failService(response, error); }
    return true;
  }

  bool handleControlRtk(prism_ros_msgs::ControlRtk::Request& request, prism_ros_msgs::ControlRtk::Response& response) {
    (void)request;
    try {
      if (!request.confirm) throw std::invalid_argument("set confirm=true for this operation");
      prism_ros_adapter::copyTimeSyncRtkStatus(response.status, driver_->controlRtk(request.command, request.expected_cors_generation, request.allow_gga, request.timeout_ms));
      response.success = true;
      response.message = "ok";
    } catch (const std::exception& error) { failService(response, error); }
    return true;
  }

  bool handleSetTimeSyncPort(prism_ros_msgs::SetTimeSyncPort::Request& request, prism_ros_msgs::SetTimeSyncPort::Response& response) {
    (void)request;
    try {
      if (!request.confirm) throw std::invalid_argument("set confirm=true for this operation");
      prism_ros_adapter::copyTimeSyncPortStatus(response.status, driver_->setTimeSyncPort(request.mode));
      response.success = true;
      response.message = "ok";
    } catch (const std::exception& error) { failService(response, error); }
    return true;
  }

  bool handleGetReceiverPosition(prism_ros_msgs::GetReceiverPosition::Request& request, prism_ros_msgs::GetReceiverPosition::Response& response) {
    (void)request;
    try {
      prism_ros_adapter::copyReceiverPosition(response.status, driver_->getReceiverPosition(request.rtk));
      response.success = true;
      response.message = "ok";
    } catch (const std::exception& error) { failService(response, error); }
    return true;
  }

  bool handleSetUnifiedExposure(prism_ros_msgs::SetUnifiedExposure::Request& request, prism_ros_msgs::SetUnifiedExposure::Response& response) {
    (void)request;
    try {
      response.unified_automatic = driver_->setUnifiedExposure(request.enabled).unified_automatic;
      response.success = true;
      response.message = "ok";
    } catch (const std::exception& error) { failService(response, error); }
    return true;
  }

  void publishGnss(const prism_ros_adapter::GnssTimingStatusState& status) {
    prism_ros_msgs::GnssTimingStatus message;
    prism_ros_adapter::copyGnssTimingStatus(message, status);
    gnss_publisher_.publish(message);
  }

  void publishReceiver(const prism_ros_adapter::ReceiverPositionState& status) {
    prism_ros_msgs::ReceiverPosition message;
    prism_ros_adapter::copyReceiverPosition(message, status);
    const bool rtk = status.source == "ADRNAV";
    if (rtk) rtk_receiver_publisher_.publish(message);
    else gnss_receiver_publisher_.publish(message);
    sensor_msgs::NavSatFix fix;
    prism_ros_adapter::fillReceiverFix(fix, status);
    fix.header.frame_id = "prism_gnss";
    fix.header.stamp = rosTime(status.timestamp_valid ? status.epoch_us * 1000ull : 0);
    if (rtk) rtk_fix_publisher_.publish(fix);
    else gnss_fix_publisher_.publish(fix);
  }

  void publishRoverRtcm(const prism_ros_adapter::RtcmData& data) {
    prism_ros_msgs::RtcmData message;
    message.header.stamp = rosTime(data.host_received_ns);
    message.header.frame_id = "prism_gnss";
    message.sequence = data.sequence;
    message.flags = data.flags;
    message.dropped_bytes = data.dropped_bytes;
    message.adapter_dropped_chunks = data.adapter_dropped_chunks;
    message.data = data.data;
    rover_rtcm_publisher_.publish(message);
  }

  void publishCamera(const prism_ros_adapter::CameraFrameSet& frame) {
    const ros::Time stamp = rosTime(frame.timestamp_ns);
    for (size_t i = 0; i < camera_publishers_.size(); ++i) {
      if (frame.jpeg[i].empty()) continue;
      sensor_msgs::CompressedImage message;
      message.header.stamp = stamp;
      message.header.frame_id = camera_frame_prefix_ + std::to_string(i);
      message.format = "jpeg";
      message.data = frame.jpeg[i];
      camera_publishers_[i].publish(message);
      auto& mono = mono_publishers_[i];
      if (mono && mono.getNumSubscribers()) {
        sensor_msgs::Image image;
        if (prism_ros_adapter::makeMonoImage(frame.jpeg[i], frame.width, frame.height,
                                             message.header, image)) {
          mono.publish(image);
        } else {
          ROS_WARN_THROTTLE(5.0, "Could not decode Mono JPEG on camera %zu", i);
        }
      }
    }

    prism_ros_msgs::CameraFrameMetadata metadata;
    metadata.header.stamp = stamp;
    metadata.header.frame_id = "prism_camera_trigger";
    metadata.host_frame_id = frame.host_frame_id;
    metadata.carrier_frame_id = frame.carrier_frame_id;
    std::copy(frame.exposure_us.begin(), frame.exposure_us.end(),
              metadata.exposure_us.begin());
    std::copy(frame.analog_gain_x1024.begin(), frame.analog_gain_x1024.end(),
              metadata.analog_gain_x1024.begin());
    std::copy(frame.digital_gain_x1024.begin(), frame.digital_gain_x1024.end(),
              metadata.digital_gain_x1024.begin());
    camera_metadata_publisher_.publish(metadata);
  }

  void publishBoardImuBatch(const std::vector<prism_ros_adapter::BoardImuSample>& samples) {
    for (size_t id = 0; id < board_imu_batch_publishers_.size(); ++id) {
      prism_ros_msgs::BatchIMUMessage message;
      for (const auto& sample : samples)
        if (sample.sensor_id == id) prism_ros_adapter::appendImuSample(message, sample);
      if (message.timestamp_ns.empty()) continue;
      message.header.stamp = rosTime(message.timestamp_ns.front());
      message.header.frame_id = board_imu_frame_prefix_ + std::to_string(id);
      board_imu_batch_publishers_[id].publish(message);
    }
  }

  void publishLidarImuBatch(const std::vector<prism_ros_adapter::LidarImuSample>& samples) {
    if (samples.empty()) return;
    prism_ros_msgs::BatchIMUMessage message;
    for (const auto& sample : samples) prism_ros_adapter::appendImuSample(message, sample);
    message.header.stamp = rosTime(message.timestamp_ns.front());
    message.header.frame_id = lidar_imu_frame_;
    lidar_imu_batch_publisher_.publish(message);
  }

  void publishBoardImu(const prism_ros_adapter::BoardImuSample& sample) {
    if (sample.sensor_id >= board_imu_publishers_.size()) return;
    sensor_msgs::Imu message;
    message.header.stamp = rosTime(sample.timestamp_ns);
    message.header.frame_id =
        board_imu_frame_prefix_ + std::to_string(sample.sensor_id);
    message.orientation_covariance[0] = -1.0;
    message.linear_acceleration.x = sample.acceleration_m_s2[0];
    message.linear_acceleration.y = sample.acceleration_m_s2[1];
    message.linear_acceleration.z = sample.acceleration_m_s2[2];
    message.angular_velocity.x = sample.angular_velocity_rad_s[0];
    message.angular_velocity.y = sample.angular_velocity_rad_s[1];
    message.angular_velocity.z = sample.angular_velocity_rad_s[2];
    board_imu_publishers_[sample.sensor_id].publish(message);
  }

  void publishLidar(const prism_ros_adapter::LidarPointBatch& batch) {
    sensor_msgs::PointCloud2 message;
    message.header.stamp = rosTime(batch.timestamp_ns);
    message.header.frame_id = lidar_frame_;
    message.height = 1;
    message.width = static_cast<uint32_t>(batch.points.size());
    message.is_bigendian = false;
    message.is_dense = true;
    message.point_step = 28;
    message.row_step = message.point_step * message.width;
    message.fields.resize(11);
    const std::array<std::string, 11> names{
        "x", "y", "z", "intensity", "tag", "offset_time",
        "line", "line_valid", "ring", "return_id", "confidence"};
    const std::array<uint32_t, 11> offsets{0, 4, 8, 12, 13, 16, 14, 15, 20, 22, 23};
    const std::array<uint8_t, 11> datatypes{
        sensor_msgs::PointField::FLOAT32,
        sensor_msgs::PointField::FLOAT32,
        sensor_msgs::PointField::FLOAT32,
        sensor_msgs::PointField::UINT8,
        sensor_msgs::PointField::UINT8,
        sensor_msgs::PointField::UINT32,
        sensor_msgs::PointField::UINT8,
        sensor_msgs::PointField::UINT8,
        sensor_msgs::PointField::UINT16,
        sensor_msgs::PointField::UINT8,
        sensor_msgs::PointField::UINT8};
    for (size_t i = 0; i < message.fields.size(); ++i) {
      message.fields[i].name = names[i];
      message.fields[i].offset = offsets[i];
      message.fields[i].count = 1;
      message.fields[i].datatype = datatypes[i];
    }
    message.data.assign(message.row_step, 0u);
    for (size_t i = 0; i < batch.points.size(); ++i) {
      const auto& point = batch.points[i];
      uint8_t* output = message.data.data() + i * message.point_step;
      std::memcpy(output + 0, &point.x_m, sizeof(float));
      std::memcpy(output + 4, &point.y_m, sizeof(float));
      std::memcpy(output + 8, &point.z_m, sizeof(float));
      output[12] = point.reflectivity;
      output[13] = point.tag;
      output[14] = point.line;
      output[15] = point.line_valid;
      std::memcpy(output + 20, &point.ring, sizeof(uint16_t));
      output[22] = point.return_id;
      output[23] = point.confidence;
      std::memcpy(output + 16, &point.offset_time_ns, sizeof(uint32_t));
    }
    lidar_publisher_.publish(message);
  }

  void publishLidarImu(const prism_ros_adapter::LidarImuSample& sample) {
    sensor_msgs::Imu message;
    message.header.stamp = rosTime(sample.timestamp_ns);
    message.header.frame_id = lidar_imu_frame_;
    message.orientation_covariance[0] = -1.0;
    message.linear_acceleration.x = sample.acceleration_m_s2[0];
    message.linear_acceleration.y = sample.acceleration_m_s2[1];
    message.linear_acceleration.z = sample.acceleration_m_s2[2];
    message.angular_velocity.x = sample.angular_velocity_rad_s[0];
    message.angular_velocity.y = sample.angular_velocity_rad_s[1];
    message.angular_velocity.z = sample.angular_velocity_rad_s[2];
    lidar_imu_publisher_.publish(message);
  }

  void publishStatus(const prism_ros_adapter::DriverStatus& status) {
    diagnostic_msgs::DiagnosticArray array;
    array.header.stamp = ros::Time::now();
    diagnostic_msgs::DiagnosticStatus diagnostic;
    diagnostic.name = "Prism USB adapter";
    diagnostic.hardware_id = status.product_serial;
    diagnostic.level = status.error.empty()
                           ? diagnostic_msgs::DiagnosticStatus::OK
                           : diagnostic_msgs::DiagnosticStatus::ERROR;
    diagnostic.message = status.error.empty() ? status.state : status.error;
    diagnostic.values.push_back(
        keyValue("usb3_connected", status.usb3_connected ? "true" : "false"));
    diagnostic.values.push_back(keyValue(
        "sensor_board_online", status.sensor_board_online ? "true" : "false"));
    diagnostic.values.push_back(
        keyValue("sensor_board_time_synced",
                 status.sensor_board_time_synced ? "true" : "false"));
    diagnostic.values.push_back(
        keyValue("camera_frame_sets", std::to_string(status.camera_frame_sets)));
    diagnostic.values.push_back(keyValue("camera_dispatch_depth", std::to_string(status.camera_dispatch_depth)));
    diagnostic.values.push_back(keyValue("camera_dispatch_peak", std::to_string(status.camera_dispatch_peak)));
    diagnostic.values.push_back(keyValue("camera_dispatch_capacity", "8"));
    diagnostic.values.push_back(
        keyValue("imu0_samples", std::to_string(status.board_imu_samples[0])));
    diagnostic.values.push_back(
        keyValue("imu1_samples", std::to_string(status.board_imu_samples[1])));
    diagnostic.values.push_back(
        keyValue("lidar_points", std::to_string(status.lidar_points)));
    diagnostic.values.push_back(keyValue(
        "lidar_raw_timestamp_selected",
        std::to_string(status.lidar_raw_timestamp_selected)));
    diagnostic.values.push_back(keyValue(
        "lidar_sdk_timestamp_selected",
        std::to_string(status.lidar_sdk_timestamp_selected)));
    diagnostic.values.push_back(keyValue(
        "dropped_unsynchronized",
        std::to_string(status.dropped_unsynchronized)));
    diagnostic.values.push_back(keyValue(
        "dropped_dispatch",
        std::to_string(status.dropped_camera_dispatch +
                       status.dropped_lidar_dispatch +
                       status.dropped_imu_dispatch)));
    array.status.push_back(std::move(diagnostic));
    diagnostics_publisher_.publish(array);
  }

  ros::NodeHandle node_;
  ros::NodeHandle private_node_;
  std::array<ros::Publisher, 2> board_imu_batch_publishers_;
  ros::Publisher lidar_imu_batch_publisher_;
  std::string topic_prefix_;
  std::string camera_frame_prefix_;
  std::string board_imu_frame_prefix_;
  std::string lidar_frame_;
  std::string lidar_imu_frame_;
  std::array<ros::Publisher, 4> camera_publishers_;
  std::array<ros::Publisher, 4> mono_publishers_;
  ros::Publisher camera_metadata_publisher_;
  std::array<ros::Publisher, 2> board_imu_publishers_;
  ros::Publisher lidar_publisher_;
  ros::Publisher lidar_imu_publisher_;
  ros::Publisher diagnostics_publisher_;
  ros::ServiceServer get_exposure_service_;
  ros::ServiceServer set_target_brightness_service_;
  ros::ServiceServer set_camera_exposure_service_;
  ros::ServiceServer set_exposure_limits_service_;
  ros::ServiceServer sync_system_time_service_;
  ros::ServiceServer get_device_info_service_;
  ros::ServiceServer get_device_configuration_service_;
  ros::ServiceServer set_device_configuration_service_;
  ros::ServiceServer get_lidar_status_service_;
  ros::ServiceServer get_lidar_network_service_;
  ros::ServiceServer set_lidar_network_service_;
  ros::ServiceServer probe_lidar_network_service_;
  ros::ServiceServer get_stream_state_service_;
  ros::ServiceServer control_streams_service_;
  ros::ServiceServer get_wifi_hotspot_service_;
  ros::ServiceServer set_wifi_hotspot_service_;
  ros::Publisher gnss_publisher_;
  ros::Publisher reception_publisher_;
  ros::Publisher rtk_module_publisher_;
  ros::Publisher observations_publisher_;
  ros::Publisher gnss_raw_publisher_, cors_raw_publisher_;
  ros::Publisher gnss_receiver_publisher_;
  ros::Publisher rtk_receiver_publisher_;
  ros::Publisher rover_rtcm_publisher_;
  ros::Publisher gnss_fix_publisher_;
  ros::Publisher rtk_fix_publisher_;
  std::vector<ros::ServiceServer> navigation_services_;
  std::unique_ptr<prism_ros_adapter::Driver> driver_;
};

}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "prism_ros_driver");
  try {
    PrismRos1Node node;
    ros::AsyncSpinner spinner(1);
    spinner.start();
    node.run();
    return 0;
  } catch (const std::exception& error) {
    ROS_FATAL_STREAM(error.what());
    return 1;
  }
}
