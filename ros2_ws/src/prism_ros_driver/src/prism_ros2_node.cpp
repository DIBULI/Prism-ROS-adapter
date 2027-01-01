#include <prism_ros_msgs/msg/batch_imu_message.hpp>
#include "prism_ros_adapter/imu_batch.hpp"
#if __has_include(<ament_index_cpp/get_package_share_path.hpp>)
#include <ament_index_cpp/get_package_share_path.hpp>
#else
#include <ament_index_cpp/get_package_share_directory.hpp>
#endif
#include <cstdlib>
#include <filesystem>
#include <prism_ros_msgs/msg/gnss_reception_status.hpp>
#include <prism_ros_msgs/msg/time_sync_rtk_status.hpp>
#include <prism_ros_msgs/msg/time_sync_rtk_versions.hpp>
#include <prism_ros_msgs/msg/time_sync_cors_status.hpp>
#include <prism_ros_msgs/msg/gnss_observations.hpp>
#include <prism_ros_msgs/msg/receiver_position.hpp>
#include <prism_ros_msgs/msg/gnss_raw_data.hpp>
#include <prism_ros_msgs/srv/get_gnss_reception.hpp>
#include <prism_ros_msgs/srv/get_rtk_module_status.hpp>
#include <prism_ros_msgs/srv/get_rtk_module_versions.hpp>
#include <prism_ros_msgs/srv/get_cors_configuration.hpp>
#include <prism_ros_msgs/srv/set_cors_configuration.hpp>
#include <prism_ros_msgs/srv/control_rtk.hpp>
#include <prism_ros_msgs/srv/set_time_sync_port.hpp>
#include <prism_ros_msgs/srv/get_receiver_position.hpp>
#include <prism_ros_msgs/srv/set_unified_exposure.hpp>
#include "prism_ros_adapter/driver.hpp"
#include "prism_ros_adapter/mono_image.hpp"
#include "prism_ros_adapter/publication_ack.hpp"
#include "prism_ros_adapter/navigation_conversion.hpp"
#include "prism_ros_adapter/navigation_fix.hpp"
#include <prism_ros_msgs/msg/gnss_timing_status.hpp>
#include <prism_ros_msgs/msg/rtcm_data.hpp>
#include <prism_ros_msgs/srv/get_gnss_timing.hpp>
#include <prism_ros_msgs/srv/get_time_sync_port.hpp>
#include <prism_ros_msgs/srv/set_rover_rtcm.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>


#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <prism_ros_msgs/msg/camera_frame_metadata.hpp>
#include <prism_ros_msgs/srv/control_streams.hpp>
#include <prism_ros_msgs/srv/get_device_configuration.hpp>
#include <prism_ros_msgs/srv/get_device_info.hpp>
#include <prism_ros_msgs/srv/get_exposure.hpp>
#include <prism_ros_msgs/srv/get_lidar_network.hpp>
#include <prism_ros_msgs/srv/get_lidar_status.hpp>
#include <prism_ros_msgs/srv/get_lidar_power.hpp>
#include <prism_ros_msgs/srv/get_lidar_speed.hpp>
#include <prism_ros_msgs/srv/set_lidar_speed.hpp>
#include <prism_ros_msgs/srv/set_lidar_standby.hpp>
#include <prism_ros_msgs/srv/get_stream_state.hpp>
#include <prism_ros_msgs/srv/get_wifi_hotspot.hpp>
#include <prism_ros_msgs/srv/probe_lidar_network.hpp>
#include <prism_ros_msgs/srv/set_camera_exposure.hpp>
#include <prism_ros_msgs/srv/set_device_configuration.hpp>
#include <prism_ros_msgs/srv/set_exposure_limits.hpp>
#include <prism_ros_msgs/srv/set_lidar_network.hpp>
#include <prism_ros_msgs/srv/set_target_brightness.hpp>
#include <prism_ros_msgs/srv/set_wifi_hotspot.hpp>
#include <prism_ros_msgs/srv/sync_system_time.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <cstdint>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

namespace {

std::string topic(const std::string& prefix, const std::string& suffix) {
  if (prefix.empty() || prefix == "/") return "/" + suffix;
  return prefix.back() == '/' ? prefix + suffix : prefix + "/" + suffix;
}

builtin_interfaces::msg::Time rosTime(uint64_t timestamp_ns) {
  builtin_interfaces::msg::Time output;
  output.sec = static_cast<int32_t>(timestamp_ns / 1000000000ull);
  output.nanosec = static_cast<uint32_t>(timestamp_ns % 1000000000ull);
  return output;
}

diagnostic_msgs::msg::KeyValue keyValue(const std::string& key,
                                        const std::string& value) {
  diagnostic_msgs::msg::KeyValue output;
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

class PrismRos2Node : public rclcpp::Node {
 public:
  PrismRos2Node() : rclcpp::Node("prism_ros_driver") {
    prism_ros_adapter::DriverConfig config;
    config.enable_navigation = declare_parameter<bool>("navigation_enabled", true);
    config.enable_gnss_raw = declare_parameter<bool>("gnss_raw_enabled", true);
    config.gps_utc_leap_seconds = declare_parameter<int>("gps_utc_leap_seconds", -1);
    config.enable_rover_rtcm = declare_parameter<bool>("rover_rtcm_enabled", false);
    config.device_serial = declare_parameter<std::string>("device_serial", "");
    config.transport = declare_parameter<std::string>("transport", "auto");
    config.network_host = declare_parameter<std::string>("network_host", "");
    config.network_port = declare_parameter<int64_t>("network_port", 7443);
    config.network_connect_timeout_ms = declare_parameter<int64_t>(
        "network_connect_timeout_ms", 5000);
    config.network_token_env = declare_parameter<std::string>(
        "network_token_env", "PRISM_NETWORK_TOKEN");
    config.rklocal_socket = declare_parameter<std::string>(
        "rklocal_socket", "/run/prism/stream.sock");
#ifdef PRISM_ROS_RKLOCAL
    RCLCPP_INFO(get_logger(), "SDK transport: RK-local (ARM64 Unix socket)");
#else
    RCLCPP_INFO(get_logger(), "SDK host transport: %s",
                config.transport == "auto" ? "usb" : config.transport.c_str());
#endif
    config.enable_camera = declare_parameter<bool>("camera_enabled", true);
    config.enable_board_imu =
        declare_parameter<bool>("board_imu_enabled", true);
    config.enable_lidar = declare_parameter<bool>("lidar_enabled", false);
    config.camera_fps = static_cast<uint32_t>(std::max<int64_t>(
        0, declare_parameter<int64_t>("camera_fps", 0)));
    config.imu_sensor_count = static_cast<uint32_t>(std::max<int64_t>(
        0, declare_parameter<int64_t>("imu_sensor_count", 0)));
    config.imu_rate_hz = static_cast<uint32_t>(std::max<int64_t>(
        0, declare_parameter<int64_t>("imu_rate_hz", 0)));
    const bool publish_legacy_imu = declare_parameter<bool>("publish_legacy_imu", false);
    config.imu_batch_size = declare_parameter<int64_t>("imu_batch_size", 16);
    config.imu_batch_max_delay_ms = declare_parameter<int64_t>("imu_batch_max_delay_ms", 20);
    config.require_synchronized_timestamps =
        declare_parameter<bool>("require_synchronized_timestamps", true);
    const std::string lidar_model =
        declare_parameter<std::string>("lidar_model", "mid360");
    if (lidar_model == "mid360") {
      config.lidar_model = prism_ros_adapter::LidarModel::Mid360;
    } else if (lidar_model == "xt32") {
      config.lidar_model = prism_ros_adapter::LidarModel::Xt32;
    } else if (lidar_model == "mid360s") {
      config.lidar_model = prism_ros_adapter::LidarModel::Mid360S;
    } else if (lidar_model == "mid360l") {
      config.lidar_model = prism_ros_adapter::LidarModel::Mid360L;
    } else {
      throw std::invalid_argument("lidar_model must be mid360, mid360s, mid360l or xt32");
    }
    config.lidar_network_apply_on_start =
        declare_parameter<bool>("lidar_network_apply_on_start", false);
    config.lidar_network_enabled =
        declare_parameter<bool>("lidar_network_enabled", true);
    config.lidar_host_ip =
        declare_parameter<std::string>("lidar_host_ip", "192.168.1.5");
    config.lidar_netmask =
        declare_parameter<std::string>("lidar_netmask", "255.255.255.0");
    config.lidar_ip =
        declare_parameter<std::string>("lidar_ip", "192.168.1.3");

    topic_prefix_ = declare_parameter<std::string>("topic_prefix", "/prism");
    camera_frame_prefix_ =
        declare_parameter<std::string>("camera_frame_prefix", "prism_camera_");
    board_imu_frame_prefix_ = declare_parameter<std::string>(
        "board_imu_frame_prefix", "prism_imu_");
    lidar_frame_ = declare_parameter<std::string>("lidar_frame", "prism_lidar");
    lidar_imu_frame_ =
        declare_parameter<std::string>("lidar_imu_frame", "prism_lidar_imu");

    // MJPEG frames can exceed one megabyte in noisy scenes. Reliable delivery
    // avoids losing the complete DDS sample when one UDP fragment is dropped.
    auto camera_qos = rclcpp::QoS(rclcpp::KeepLast(8))
                          .reliable()
                          .durability_volatile();
    // Large point clouds and IMU packets can lose samples with best-effort
    // delivery during simultaneous camera traffic. Keep independent bounded
    // publisher queues, but request retransmission by default. Latency-first
    // consumers may explicitly retain the previous best-effort policy.
    const bool reliable_sensor_qos =
        declare_parameter<bool>("reliable_sensor_qos", true);
    reliable_sensor_qos_ = reliable_sensor_qos;
    if constexpr (!dds_ack_supported_) {
      RCLCPP_WARN(get_logger(),
                  "This ROS2 build lacks DDS acknowledgment support; bounded publication "
                  "confirmation is unavailable. Use a newer ROS2 distribution for this protection.");
    }
    const auto sensor_qos = [reliable_sensor_qos](size_t depth) {
      auto qos = rclcpp::QoS(rclcpp::KeepLast(depth)).durability_volatile();
      return reliable_sensor_qos ? qos.reliable() : qos.best_effort();
    };
    for (size_t i = 0; i < camera_publishers_.size(); ++i) {
      camera_publishers_[i] =
          create_publisher<sensor_msgs::msg::CompressedImage>(
              topic(topic_prefix_, "camera" + std::to_string(i) +
                                       "/image/compressed"),
              camera_qos);
    }
    camera_metadata_publisher_ =
        create_publisher<prism_ros_msgs::msg::CameraFrameMetadata>(
            topic(topic_prefix_, "camera/metadata"),
            sensor_qos(8));
    for (size_t i = 0; i < board_imu_publishers_.size(); ++i) {
      board_imu_batch_publishers_[i] = create_publisher<prism_ros_msgs::msg::BatchIMUMessage>(
          topic(topic_prefix_, "imu" + std::to_string(i) + "/batch"), sensor_qos(128));
      if (publish_legacy_imu) board_imu_publishers_[i] = create_publisher<sensor_msgs::msg::Imu>(
          topic(topic_prefix_, "imu" + std::to_string(i) + "/data"),
          sensor_qos(512));
    }
    lidar_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        topic(topic_prefix_, "lidar/points"),
        sensor_qos(4));
    lidar_imu_batch_publisher_ = create_publisher<prism_ros_msgs::msg::BatchIMUMessage>(
        topic(topic_prefix_, "lidar/imu/batch"), sensor_qos(128));
    if (publish_legacy_imu) lidar_imu_publisher_ = create_publisher<sensor_msgs::msg::Imu>(
        topic(topic_prefix_, "lidar/imu"),
        sensor_qos(256));
    diagnostics_publisher_ =
        create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
            "/diagnostics", rclcpp::QoS(4).reliable());

    createNavigation();
    prism_ros_adapter::DriverCallbacks callbacks;
    callbacks.gnss = [this](const auto& value) { publishGnss(value); };
    callbacks.receiver = [this](const auto& value) { publishReceiver(value); };
    callbacks.reception = [this](const auto& value) {
      prism_ros_msgs::msg::GnssReceptionStatus message;
      prism_ros_adapter::copyGnssReceptionStatus(message, value);
      reception_publisher_->publish(message);
    };
    callbacks.rtk_module = [this](const auto& value) {
      prism_ros_msgs::msg::TimeSyncRtkStatus message;
      prism_ros_adapter::copyTimeSyncRtkStatus(message, value);
      rtk_module_publisher_->publish(message);
    };
    callbacks.observations = [this](const auto& value) {
      prism_ros_msgs::msg::GnssObservations message;
      prism_ros_adapter::copyGnssObservations(message, value);
      observations_publisher_->publish(message);
    };
    callbacks.rover_rtcm = [this](const auto& value) { publishRoverRtcm(value); };
    callbacks.gnss_raw = [this](const auto& value) {
      prism_ros_msgs::msg::GnssRawData message;
      prism_ros_adapter::copyGnssRaw(message,value);
      message.header.stamp=rosTime(value.host_received_ns);
      if(value.channel==0||value.channel==1) gnss_raw_publisher_->publish(message);
      if(value.channel==0||value.channel==2) cors_raw_publisher_->publish(message);
    };
    callbacks.configure_mono = [this](bool mono) {
      mono_publishers_ = {};
      if (!mono) return;
      for (size_t i = 0; i < mono_publishers_.size(); ++i) {
        mono_publishers_[i] = create_publisher<sensor_msgs::msg::Image>(
            topic(topic_prefix_, "camera" + std::to_string(i) + "/image_mono"),
            rclcpp::QoS(2).reliable().durability_volatile());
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
    callbacks.log = [this](prism_ros_adapter::LogLevel level,
                           const std::string& text) {
      if (level == prism_ros_adapter::LogLevel::Error) {
        RCLCPP_ERROR(get_logger(), "%s", text.c_str());
      } else if (level == prism_ros_adapter::LogLevel::Warning) {
        RCLCPP_WARN(get_logger(), "%s", text.c_str());
      } else {
        RCLCPP_INFO(get_logger(), "%s", text.c_str());
      }
    };
    driver_ = std::make_unique<prism_ros_adapter::Driver>(
        std::move(config), std::move(callbacks));
    createServices();
  }

  void run() { driver_->run([]() { return rclcpp::ok(); }); }
  void requestStop() noexcept { driver_->requestStop(); }

 private:
  void createServices() {
    createNavigationServices();
    using GetExposure = prism_ros_msgs::srv::GetExposure;
    using SetTargetBrightness = prism_ros_msgs::srv::SetTargetBrightness;
    using SetCameraExposure = prism_ros_msgs::srv::SetCameraExposure;
    using SetExposureLimits = prism_ros_msgs::srv::SetExposureLimits;
    using SyncSystemTime = prism_ros_msgs::srv::SyncSystemTime;
    using GetDeviceInfo = prism_ros_msgs::srv::GetDeviceInfo;
    using GetDeviceConfiguration =
        prism_ros_msgs::srv::GetDeviceConfiguration;
    using SetDeviceConfiguration =
        prism_ros_msgs::srv::SetDeviceConfiguration;
    using GetLidarStatus = prism_ros_msgs::srv::GetLidarStatus;
    using GetLidarNetwork = prism_ros_msgs::srv::GetLidarNetwork;
    using SetLidarNetwork = prism_ros_msgs::srv::SetLidarNetwork;
    using ProbeLidarNetwork = prism_ros_msgs::srv::ProbeLidarNetwork;
    using GetStreamState = prism_ros_msgs::srv::GetStreamState;
    using ControlStreams = prism_ros_msgs::srv::ControlStreams;
    using GetWifiHotspot = prism_ros_msgs::srv::GetWifiHotspot;
    using SetWifiHotspot = prism_ros_msgs::srv::SetWifiHotspot;
    get_exposure_service_ =
        create_service<GetExposure>(
            topic(topic_prefix_, "camera/get_exposure"),
            [this](const std::shared_ptr<GetExposure::Request>,
                   std::shared_ptr<GetExposure::Response> response) {
              try {
                fillExposure(*response, driver_->getExposure());
                fillExposureLimits(*response, driver_->getExposureLimits());
                response->success = true;
                response->message = "ok";
              } catch (const std::exception& error) {
                failService(*response, error);
              }
            });
    set_target_brightness_service_ =
        create_service<SetTargetBrightness>(
            topic(topic_prefix_, "camera/set_target_brightness"),
            [this](const std::shared_ptr<SetTargetBrightness::Request> request,
                   std::shared_ptr<SetTargetBrightness::Response> response) {
              try {
                fillExposure(
                    *response,
                    driver_->setTargetBrightness(request->target_brightness));
                response->success = true;
                response->message = "ok";
              } catch (const std::exception& error) {
                failService(*response, error);
              }
            });
    set_camera_exposure_service_ =
        create_service<SetCameraExposure>(
            topic(topic_prefix_, "camera/set_exposure"),
            [this](const std::shared_ptr<SetCameraExposure::Request> request,
                   std::shared_ptr<SetCameraExposure::Response> response) {
              try {
                const auto mode =
                    request->automatic
                        ? prism_ros_adapter::CameraExposureMode::Automatic
                        : prism_ros_adapter::CameraExposureMode::Manual;
                fillExposure(
                    *response,
                    driver_->setCameraExposure(
                        request->camera_index, mode, request->exposure_time_us,
                        request->gain_x1024));
                response->success = true;
                response->message = "ok";
              } catch (const std::exception& error) {
                failService(*response, error);
              }
            });
    set_exposure_limits_service_ =
        create_service<SetExposureLimits>(
            topic(topic_prefix_, "camera/set_exposure_limits"),
            [this](const std::shared_ptr<SetExposureLimits::Request> request,
                   std::shared_ptr<SetExposureLimits::Response> response) {
              try {
                fillExposureLimits(
                    *response,
                    driver_->setExposureLimits(
                        request->min_exposure_time_us,
                        request->max_exposure_time_us,
                        request->min_gain_x1024, request->max_gain_x1024));
                response->success = true;
                response->message = "ok";
              } catch (const std::exception& error) {
                failService(*response, error);
              }
            });
    sync_system_time_service_ =
        create_service<SyncSystemTime>(
            topic(topic_prefix_, "system/sync_time"),
            [this](const std::shared_ptr<SyncSystemTime::Request> request,
                   std::shared_ptr<SyncSystemTime::Response> response) {
              if (!request->confirm) {
                response->success = false;
                response->message =
                    "set confirm=true to pause streams and synchronize the "
                    "device to the host clock";
                return;
              }
              try {
                const auto state = driver_->synchronizeSystemTime();
                response->before_offset_us = state.before_offset_us;
                response->applied_correction_us =
                    state.applied_correction_us;
                response->after_offset_us = state.after_offset_us;
                response->round_trip_us = state.round_trip_us;
                response->jitter_us = state.jitter_us;
                response->correction_passes = state.correction_passes;
                response->system_time_set = state.system_time_set;
                response->ptp_hardware_clock_set =
                    state.ptp_hardware_clock_set;
                response->hardware_clock_set = state.hardware_clock_set;
                response->verified = state.verified;
                response->rtc_device = state.rtc_device;
                response->success = state.verified;
                response->message = state.verified
                                        ? "device synchronized to host clock"
                                        : "time synchronization was not verified";
              } catch (const std::exception& error) {
                failService(*response, error);
              }
            });
    get_device_info_service_ =
        create_service<GetDeviceInfo>(
            topic(topic_prefix_, "device/get_info"),
            [this](const std::shared_ptr<GetDeviceInfo::Request>,
                   std::shared_ptr<GetDeviceInfo::Response> response) {
              try {
                fillDeviceInfo(response->info, driver_->getDeviceInfo());
                response->success = true;
                response->message = "ok";
              } catch (const std::exception& error) {
                failService(*response, error);
              }
            });
    get_device_configuration_service_ =
        create_service<GetDeviceConfiguration>(
            topic(topic_prefix_, "device/get_configuration"),
            [this](const std::shared_ptr<GetDeviceConfiguration::Request>,
                   std::shared_ptr<GetDeviceConfiguration::Response> response) {
              try {
                fillDeviceConfiguration(response->configuration,
                                        driver_->getDeviceConfiguration());
                response->success = true;
                response->message = "ok";
              } catch (const std::exception& error) {
                failService(*response, error);
              }
            });
    set_device_configuration_service_ =
        create_service<SetDeviceConfiguration>(
            topic(topic_prefix_, "device/set_configuration"),
            [this](
                const std::shared_ptr<SetDeviceConfiguration::Request> request,
                std::shared_ptr<SetDeviceConfiguration::Response> response) {
              if (!request->confirm) {
                response->success = false;
                response->message =
                    "set confirm=true to persist the selected device fields";
                return;
              }
              try {
                const auto state = driver_->setDeviceConfiguration(
                    request->set_camera_fps, request->camera_fps,
                    request->set_imu_rate_hz, request->imu_rate_hz,
                    request->set_mjpeg_quality, request->mjpeg_quality,
                    request->set_gnss_uart_baud, request->gnss_uart_baud);
                fillDeviceConfiguration(response->configuration, state);
                response->success = state.persisted;
                response->message = state.persisted
                                        ? "device configuration persisted"
                                        : "device configuration was not persisted";
              } catch (const std::exception& error) {
                failService(*response, error);
              }
            });
    get_lidar_status_service_ =
        create_service<GetLidarStatus>(
            topic(topic_prefix_, "lidar/get_status"),
            [this](const std::shared_ptr<GetLidarStatus::Request>,
                   std::shared_ptr<GetLidarStatus::Response> response) {
              try {
                fillLidarStatus(response->status, driver_->getLidarStatus());
                response->success = true;
                response->message = "ok";
              } catch (const std::exception& error) {
                failService(*response, error);
              }
            });
    get_lidar_network_service_ =
        create_service<GetLidarNetwork>(
            topic(topic_prefix_, "lidar/get_network"),
            [this](const std::shared_ptr<GetLidarNetwork::Request>,
                   std::shared_ptr<GetLidarNetwork::Response> response) {
              try {
                const auto state = driver_->getLidarNetwork();
                fillLidarNetwork(response->status, state);
                response->success = state.error_code == 0;
                response->message = state.error.empty() ? "ok" : state.error;
              } catch (const std::exception& error) {
                failService(*response, error);
              }
            });
    set_lidar_network_service_ =
        create_service<SetLidarNetwork>(
            topic(topic_prefix_, "lidar/set_network"),
            [this](const std::shared_ptr<SetLidarNetwork::Request> request,
                   std::shared_ptr<SetLidarNetwork::Response> response) {
              if (!request->confirm) {
                response->success = false;
                response->message =
                    "set confirm=true to persist the LiDAR network settings";
                return;
              }
              try {
                const auto state = driver_->setLidarNetwork(
                    request->enabled, request->host_ip, request->netmask,
                    request->lidar_ip);
                fillLidarNetwork(response->status, state);
                response->success = state.persisted && state.error_code == 0;
                response->message =
                    state.error.empty()
                        ? (state.persisted ? "LiDAR network persisted"
                                           : "LiDAR network was not persisted")
                        : state.error;
              } catch (const std::exception& error) {
                failService(*response, error);
              }
            });
    probe_lidar_network_service_ =
        create_service<ProbeLidarNetwork>(
            topic(topic_prefix_, "lidar/probe_network"),
            [this](const std::shared_ptr<ProbeLidarNetwork::Request>,
                   std::shared_ptr<ProbeLidarNetwork::Response> response) {
              try {
                const auto state = driver_->probeLidarNetwork();
                fillLidarNetwork(response->status, state);
                response->success =
                    state.error_code == 0 && state.target_reachable;
                response->message =
                    state.error.empty()
                        ? (state.target_reachable ? "LiDAR is reachable"
                                                  : "LiDAR is not reachable")
                        : state.error;
              } catch (const std::exception& error) {
                failService(*response, error);
              }
            });
    get_stream_state_service_ =
        create_service<GetStreamState>(
            topic(topic_prefix_, "streams/get_state"),
            [this](const std::shared_ptr<GetStreamState::Request>,
                   std::shared_ptr<GetStreamState::Response> response) {
              try {
                fillStreamState(response->state, driver_->getStreamState());
                response->success = true;
                response->message = "ok";
              } catch (const std::exception& error) {
                failService(*response, error);
              }
            });
    control_streams_service_ =
        create_service<ControlStreams>(
            topic(topic_prefix_, "streams/control"),
            [this](const std::shared_ptr<ControlStreams::Request> request,
                   std::shared_ptr<ControlStreams::Response> response) {
              try {
                const auto command = parseStreamCommand(request->command);
                fillStreamState(
                    response->state,
                    driver_->controlStreams(command, request->camera,
                                            request->board_imu,
                                            request->lidar));
                response->success = true;
                response->message = "stream command completed";
              } catch (const std::exception& error) {
                failService(*response, error);
              }
            });
    get_wifi_hotspot_service_ =
        create_service<GetWifiHotspot>(
            topic(topic_prefix_, "wifi/get_hotspot"),
            [this](const std::shared_ptr<GetWifiHotspot::Request>,
                   std::shared_ptr<GetWifiHotspot::Response> response) {
              try {
                const auto state = driver_->getWifiHotspot();
                fillWifiHotspot(response->status, state);
                response->success = state.error_code == 0;
                response->message = state.error.empty() ? "ok" : state.error;
              } catch (const std::exception& error) {
                failService(*response, error);
              }
            });
    set_wifi_hotspot_service_ =
        create_service<SetWifiHotspot>(
            topic(topic_prefix_, "wifi/set_hotspot"),
            [this](const std::shared_ptr<SetWifiHotspot::Request> request,
                   std::shared_ptr<SetWifiHotspot::Response> response) {
              if (!request->confirm) {
                response->success = false;
                response->message =
                    "set confirm=true to persist the Wi-Fi hotspot setting";
                return;
              }
              try {
                const auto state = driver_->setWifiHotspot(request->enabled);
                fillWifiHotspot(response->status, state);
                response->success = state.persisted && state.error_code == 0;
                response->message =
                    state.error.empty()
                        ? (state.persisted ? "Wi-Fi hotspot setting persisted"
                                           : "Wi-Fi setting was not persisted")
                        : state.error;
              } catch (const std::exception& error) {
                failService(*response, error);
              }
            });
  }

  void createNavigation() {
    gnss_publisher_ = create_publisher<prism_ros_msgs::msg::GnssTimingStatus>(topic(topic_prefix_, "gnss/timing"), rclcpp::QoS(32).reliable());
    reception_publisher_ = create_publisher<prism_ros_msgs::msg::GnssReceptionStatus>(topic(topic_prefix_, "gnss/reception"), rclcpp::QoS(32).reliable());
    rtk_module_publisher_ = create_publisher<prism_ros_msgs::msg::TimeSyncRtkStatus>(topic(topic_prefix_, "rtk/status"), rclcpp::QoS(32).reliable());
    observations_publisher_ = create_publisher<prism_ros_msgs::msg::GnssObservations>(topic(topic_prefix_, "gnss/observations"), rclcpp::QoS(32).reliable());
    gnss_raw_publisher_ = create_publisher<prism_ros_msgs::msg::GnssRawData>(topic(topic_prefix_, "gnss/raw"), rclcpp::QoS(1024).reliable());
    cors_raw_publisher_ = create_publisher<prism_ros_msgs::msg::GnssRawData>(topic(topic_prefix_, "rtk/cors_rtcm"), rclcpp::QoS(1024).reliable());
    gnss_receiver_publisher_ = create_publisher<prism_ros_msgs::msg::ReceiverPosition>(topic(topic_prefix_, "gnss/receiver"), rclcpp::QoS(32).reliable());
    rtk_receiver_publisher_ = create_publisher<prism_ros_msgs::msg::ReceiverPosition>(topic(topic_prefix_, "rtk/receiver"), rclcpp::QoS(32).reliable());
    rover_rtcm_publisher_ = create_publisher<prism_ros_msgs::msg::RtcmData>(topic(topic_prefix_, "gnss/rover_rtcm"), rclcpp::QoS(1024).reliable());
    gnss_fix_publisher_ = create_publisher<sensor_msgs::msg::NavSatFix>(topic(topic_prefix_, "gnss/fix"), rclcpp::QoS(10).reliable());
    rtk_fix_publisher_ = create_publisher<sensor_msgs::msg::NavSatFix>(topic(topic_prefix_, "rtk/fix"), rclcpp::QoS(10).reliable());
  }

  void createNavigationServices() {
    navigation_services_.push_back(create_service<prism_ros_msgs::srv::GetLidarSpeed>(
        topic(topic_prefix_, "lidar/get_speed"),
        [this](const std::shared_ptr<prism_ros_msgs::srv::GetLidarSpeed::Request> request,
               std::shared_ptr<prism_ros_msgs::srv::GetLidarSpeed::Response> response) {
          try {
            const auto s = driver_->getLidarSpeed(request->timeout_ms);
            response->model=s.model; response->mode=s.mode; response->device_type=s.device_type;
            response->success=true; response->message="ok";
          } catch (const std::exception& error) { failService(*response, error); }
        }));
    navigation_services_.push_back(create_service<prism_ros_msgs::srv::SetLidarSpeed>(
        topic(topic_prefix_, "lidar/set_speed"),
        [this](const std::shared_ptr<prism_ros_msgs::srv::SetLidarSpeed::Request> request,
               std::shared_ptr<prism_ros_msgs::srv::SetLidarSpeed::Response> response) {
          try {
            if (!request->confirm) throw std::invalid_argument("confirm must be true");
            const auto s = driver_->setLidarSpeed(request->mode, request->timeout_ms);
            response->model=s.model; response->mode=s.mode; response->device_type=s.device_type;
            response->success=true; response->message="ok";
          } catch (const std::exception& error) { failService(*response, error); }
        }));
    navigation_services_.push_back(create_service<prism_ros_msgs::srv::GetLidarPower>(
        topic(topic_prefix_, "lidar/get_power"),
        [this](const std::shared_ptr<prism_ros_msgs::srv::GetLidarPower::Request> request,
               std::shared_ptr<prism_ros_msgs::srv::GetLidarPower::Response> response) {
          try {
            const auto s = driver_->getLidarPower(request->timeout_ms);
            response->model=s.model; response->state=s.state; response->vendor_state=s.vendor_state;
            response->success=true; response->message="ok";
          } catch (const std::exception& error) { failService(*response, error); }
        }));
    navigation_services_.push_back(create_service<prism_ros_msgs::srv::SetLidarStandby>(
        topic(topic_prefix_, "lidar/set_standby"),
        [this](const std::shared_ptr<prism_ros_msgs::srv::SetLidarStandby::Request> request,
               std::shared_ptr<prism_ros_msgs::srv::SetLidarStandby::Response> response) {
          try {
            if (!request->confirm) throw std::invalid_argument("confirm must be true");
            const auto s = driver_->setLidarStandby(request->standby, request->timeout_ms);
            response->model=s.model; response->state=s.state; response->vendor_state=s.vendor_state;
            response->success=true; response->message="ok";
          } catch (const std::exception& error) { failService(*response, error); }
        }));
    navigation_services_.push_back(create_service<prism_ros_msgs::srv::GetGnssTiming>(
        topic(topic_prefix_, "gnss/get_timing"),
        [this](const std::shared_ptr<prism_ros_msgs::srv::GetGnssTiming::Request> request,
               std::shared_ptr<prism_ros_msgs::srv::GetGnssTiming::Response> response) {
          (void)request;
          try {
            prism_ros_adapter::copyGnssTimingStatus(response->status, driver_->getGnssTiming());
            response->success = true;
            response->message = "ok";
          } catch (const std::exception& error) { failService(*response, error); }
        }));
    navigation_services_.push_back(create_service<prism_ros_msgs::srv::GetTimeSyncPort>(
        topic(topic_prefix_, "system/get_timesync_port"),
        [this](const std::shared_ptr<prism_ros_msgs::srv::GetTimeSyncPort::Request> request,
               std::shared_ptr<prism_ros_msgs::srv::GetTimeSyncPort::Response> response) {
          (void)request;
          try {
            prism_ros_adapter::copyTimeSyncPortStatus(response->status, driver_->getTimeSyncPort());
            response->success = true;
            response->message = "ok";
          } catch (const std::exception& error) { failService(*response, error); }
        }));
    navigation_services_.push_back(create_service<prism_ros_msgs::srv::SetRoverRtcm>(
        topic(topic_prefix_, "gnss/set_rover_rtcm"),
        [this](const std::shared_ptr<prism_ros_msgs::srv::SetRoverRtcm::Request> request,
               std::shared_ptr<prism_ros_msgs::srv::SetRoverRtcm::Response> response) {
          (void)request;
          try {
            prism_ros_adapter::copyRoverRtcmStatus(response->status, driver_->setRoverRtcm(request->enable));
            response->success = true;
            response->message = "ok";
          } catch (const std::exception& error) { failService(*response, error); }
        }));
    navigation_services_.push_back(create_service<prism_ros_msgs::srv::GetGnssReception>(
        topic(topic_prefix_, "gnss/get_reception"),
        [this](const std::shared_ptr<prism_ros_msgs::srv::GetGnssReception::Request> request,
               std::shared_ptr<prism_ros_msgs::srv::GetGnssReception::Response> response) {
          (void)request;
          try {
            prism_ros_adapter::copyGnssReceptionStatus(response->status, driver_->getGnssReception());
            response->success = true;
            response->message = "ok";
          } catch (const std::exception& error) { failService(*response, error); }
        }));
    navigation_services_.push_back(create_service<prism_ros_msgs::srv::GetRtkModuleStatus>(
        topic(topic_prefix_, "rtk/get_status"),
        [this](const std::shared_ptr<prism_ros_msgs::srv::GetRtkModuleStatus::Request> request,
               std::shared_ptr<prism_ros_msgs::srv::GetRtkModuleStatus::Response> response) {
          (void)request;
          try {
            prism_ros_adapter::copyTimeSyncRtkStatus(response->status, driver_->getRtkModuleStatus());
            response->success = true;
            response->message = "ok";
          } catch (const std::exception& error) { failService(*response, error); }
        }));
    navigation_services_.push_back(create_service<prism_ros_msgs::srv::GetRtkModuleVersions>(
        topic(topic_prefix_, "rtk/get_versions"),
        [this](const std::shared_ptr<prism_ros_msgs::srv::GetRtkModuleVersions::Request> request,
               std::shared_ptr<prism_ros_msgs::srv::GetRtkModuleVersions::Response> response) {
          (void)request;
          try {
            prism_ros_adapter::copyTimeSyncRtkVersions(response->status, driver_->getRtkModuleVersions());
            response->success = true;
            response->message = "ok";
          } catch (const std::exception& error) { failService(*response, error); }
        }));
    navigation_services_.push_back(create_service<prism_ros_msgs::srv::GetCorsConfiguration>(
        topic(topic_prefix_, "rtk/get_cors"),
        [this](const std::shared_ptr<prism_ros_msgs::srv::GetCorsConfiguration::Request> request,
               std::shared_ptr<prism_ros_msgs::srv::GetCorsConfiguration::Response> response) {
          (void)request;
          try {
            prism_ros_adapter::copyTimeSyncCorsStatus(response->status, driver_->getCorsConfiguration());
            response->success = true;
            response->message = "ok";
          } catch (const std::exception& error) { failService(*response, error); }
        }));
    navigation_services_.push_back(create_service<prism_ros_msgs::srv::SetCorsConfiguration>(
        topic(topic_prefix_, "rtk/set_cors"),
        [this](const std::shared_ptr<prism_ros_msgs::srv::SetCorsConfiguration::Request> request,
               std::shared_ptr<prism_ros_msgs::srv::SetCorsConfiguration::Response> response) {
          (void)request;
          try {
            if (!request->confirm) throw std::invalid_argument("set confirm=true for this operation");
            prism_ros_adapter::copyTimeSyncCorsStatus(response->status, driver_->setCorsConfiguration({static_cast<bool>(request->enabled), request->ip, request->mountpoint, request->username, request->password, request->port}));
            response->success = true;
            response->message = "ok";
          } catch (const std::exception& error) { failService(*response, error); }
        }));
    navigation_services_.push_back(create_service<prism_ros_msgs::srv::ControlRtk>(
        topic(topic_prefix_, "rtk/control"),
        [this](const std::shared_ptr<prism_ros_msgs::srv::ControlRtk::Request> request,
               std::shared_ptr<prism_ros_msgs::srv::ControlRtk::Response> response) {
          (void)request;
          try {
            if (!request->confirm) throw std::invalid_argument("set confirm=true for this operation");
            prism_ros_adapter::copyTimeSyncRtkStatus(response->status, driver_->controlRtk(request->command, request->expected_cors_generation, request->allow_gga, request->timeout_ms));
            response->success = true;
            response->message = "ok";
          } catch (const std::exception& error) { failService(*response, error); }
        }));
    navigation_services_.push_back(create_service<prism_ros_msgs::srv::SetTimeSyncPort>(
        topic(topic_prefix_, "system/set_timesync_port"),
        [this](const std::shared_ptr<prism_ros_msgs::srv::SetTimeSyncPort::Request> request,
               std::shared_ptr<prism_ros_msgs::srv::SetTimeSyncPort::Response> response) {
          (void)request;
          try {
            if (!request->confirm) throw std::invalid_argument("set confirm=true for this operation");
            prism_ros_adapter::copyTimeSyncPortStatus(response->status, driver_->setTimeSyncPort(request->mode));
            response->success = true;
            response->message = "ok";
          } catch (const std::exception& error) { failService(*response, error); }
        }));
    navigation_services_.push_back(create_service<prism_ros_msgs::srv::GetReceiverPosition>(
        topic(topic_prefix_, "rtk/get_receiver_position"),
        [this](const std::shared_ptr<prism_ros_msgs::srv::GetReceiverPosition::Request> request,
               std::shared_ptr<prism_ros_msgs::srv::GetReceiverPosition::Response> response) {
          (void)request;
          try {
            prism_ros_adapter::copyReceiverPosition(response->status, driver_->getReceiverPosition(request->rtk));
            response->success = true;
            response->message = "ok";
          } catch (const std::exception& error) { failService(*response, error); }
        }));
    navigation_services_.push_back(create_service<prism_ros_msgs::srv::SetUnifiedExposure>(
        topic(topic_prefix_, "camera/set_unified_exposure"),
        [this](const std::shared_ptr<prism_ros_msgs::srv::SetUnifiedExposure::Request> request,
               std::shared_ptr<prism_ros_msgs::srv::SetUnifiedExposure::Response> response) {
          (void)request;
          try {
            response->unified_automatic = driver_->setUnifiedExposure(request->enabled).unified_automatic;
            response->success = true;
            response->message = "ok";
          } catch (const std::exception& error) { failService(*response, error); }
        }));
  }

  void publishGnss(const prism_ros_adapter::GnssTimingStatusState& status) {
    prism_ros_msgs::msg::GnssTimingStatus message;
    prism_ros_adapter::copyGnssTimingStatus(message, status);
    gnss_publisher_->publish(message);
  }

  void publishReceiver(const prism_ros_adapter::ReceiverPositionState& status) {
    prism_ros_msgs::msg::ReceiverPosition message;
    prism_ros_adapter::copyReceiverPosition(message, status);
    const bool rtk = status.source == "ADRNAV";
    if (rtk) rtk_receiver_publisher_->publish(message);
    else gnss_receiver_publisher_->publish(message);
    sensor_msgs::msg::NavSatFix fix;
    prism_ros_adapter::fillReceiverFix(fix, status);
    fix.header.frame_id = "prism_gnss";
    fix.header.stamp = rosTime(status.timestamp_valid ? status.epoch_us * 1000ull : 0);
    if (rtk) rtk_fix_publisher_->publish(fix);
    else gnss_fix_publisher_->publish(fix);
  }

  void publishRoverRtcm(const prism_ros_adapter::RtcmData& data) {
    prism_ros_msgs::msg::RtcmData message;
    message.header.stamp = rosTime(data.host_received_ns);
    message.header.frame_id = "prism_gnss";
    message.sequence = data.sequence;
    message.flags = data.flags;
    message.dropped_bytes = data.dropped_bytes;
    message.adapter_dropped_chunks = data.adapter_dropped_chunks;
    message.data = data.data;
    rover_rtcm_publisher_->publish(message);
  }

  template <typename Publisher>
  void acknowledgePublication(Publisher& publisher,
                              prism_ros_adapter::PublicationAckWindow& window,
                              bool reliable) {
   if constexpr (prism_ros_adapter::HasPublicationAckWait<typename Publisher::element_type>::value) {
    using Result = prism_ros_adapter::PublicationAckResult;
    const bool was_unconfirmed = window.unconfirmed();
    Result result;
    try {
      result=window.published(reliable,publisher->get_subscription_count(),
          [&](auto timeout){return publisher->wait_for_all_acked(timeout);});
    } catch(const std::exception& error) {
      // Continue publishing other lanes. No retry, retimestamp or silent drop.
      dds_ack_errors_.fetch_add(1);
      RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),10000,
                           "DDS acknowledgment check failed for %s: %s; retry at most once/s",
                           publisher->get_topic_name(),error.what());
      return;
    }
    if(result == Result::TimedOut) {
      dds_ack_timeouts_.fetch_add(1);
      if (!was_unconfirmed) {
        RCLCPP_WARN(get_logger(),
                    "DDS delivery unconfirmed for %s: 100 ms ACK deadline exceeded; "
                    "subscriber may be leaving or unavailable; retry at most once/s",
                    publisher->get_topic_name());
      } else {
        RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),10000,
                           "DDS delivery still unconfirmed for %s; retry at most once/s",
                           publisher->get_topic_name());
      }
    } else if (was_unconfirmed && result == Result::Confirmed) {
      RCLCPP_INFO(get_logger(), "DDS acknowledgment recovered for %s",
                  publisher->get_topic_name());
    } else if (was_unconfirmed && result == Result::NotRequired) {
      RCLCPP_INFO(get_logger(), "DDS acknowledgment check inactive for %s (no subscriber or best-effort); "
                  "previous delivery remains unconfirmed", publisher->get_topic_name());
    }
   }  // Older ROS2 builds retain bounded queues, not a fabricated ACK result.
  }

  void publishCamera(const prism_ros_adapter::CameraFrameSet& frame) {
    const auto stamp = rosTime(frame.timestamp_ns);
    for (size_t i = 0; i < camera_publishers_.size(); ++i) {
      if (frame.jpeg[i].empty()) continue;
      sensor_msgs::msg::CompressedImage message;
      message.header.stamp = stamp;
      message.header.frame_id = camera_frame_prefix_ + std::to_string(i);
      message.format = "jpeg";
      message.data = frame.jpeg[i];
      camera_publishers_[i]->publish(message);
      acknowledgePublication(camera_publishers_[i],camera_ack_[i],true);
      auto& mono = mono_publishers_[i];
      if (mono && (mono->get_subscription_count() || mono->get_intra_process_subscription_count())) {
        sensor_msgs::msg::Image image;
        if (prism_ros_adapter::makeMonoImage(frame.jpeg[i], frame.width, frame.height,
                                             message.header, image)) {
          mono->publish(image);
          acknowledgePublication(mono, mono_ack_[i], true);
        } else {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                               "Could not decode Mono JPEG on camera %zu", i);
        }
      }
    }

    prism_ros_msgs::msg::CameraFrameMetadata metadata;
    metadata.header.stamp = stamp;
    metadata.header.frame_id = "prism_camera_trigger";
    metadata.host_frame_id = frame.host_frame_id;
    metadata.carrier_frame_id = frame.carrier_frame_id;
    metadata.exposure_us = frame.exposure_us;
    metadata.analog_gain_x1024 = frame.analog_gain_x1024;
    metadata.digital_gain_x1024 = frame.digital_gain_x1024;
    camera_metadata_publisher_->publish(metadata);
  }

  void publishBoardImuBatch(const std::vector<prism_ros_adapter::BoardImuSample>& samples) {
    for (size_t id = 0; id < board_imu_batch_publishers_.size(); ++id) {
      prism_ros_msgs::msg::BatchIMUMessage message;
      for (const auto& sample : samples)
        if (sample.sensor_id == id) prism_ros_adapter::appendImuSample(message, sample);
      if (message.timestamp_ns.empty()) continue;
      message.header.stamp = rosTime(message.timestamp_ns.front());
      message.header.frame_id = board_imu_frame_prefix_ + std::to_string(id);
      board_imu_batch_publishers_[id]->publish(message);
      acknowledgePublication(board_imu_batch_publishers_[id], board_imu_batch_ack_[id], reliable_sensor_qos_);
    }
  }

  void publishLidarImuBatch(const std::vector<prism_ros_adapter::LidarImuSample>& samples) {
    if (samples.empty()) return;
    prism_ros_msgs::msg::BatchIMUMessage message;
    for (const auto& sample : samples) prism_ros_adapter::appendImuSample(message, sample);
    message.header.stamp = rosTime(message.timestamp_ns.front());
    message.header.frame_id = lidar_imu_frame_;
    lidar_imu_batch_publisher_->publish(message);
    acknowledgePublication(lidar_imu_batch_publisher_, lidar_imu_batch_ack_, reliable_sensor_qos_);
  }

  void publishBoardImu(const prism_ros_adapter::BoardImuSample& sample) {
    if (sample.sensor_id >= board_imu_publishers_.size()) return;
    sensor_msgs::msg::Imu message;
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
    board_imu_publishers_[sample.sensor_id]->publish(message);
    acknowledgePublication(board_imu_publishers_[sample.sensor_id],
                           board_imu_ack_[sample.sensor_id],reliable_sensor_qos_);
  }

  void publishLidar(const prism_ros_adapter::LidarPointBatch& batch) {
    sensor_msgs::msg::PointCloud2 message;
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
        sensor_msgs::msg::PointField::FLOAT32,
        sensor_msgs::msg::PointField::FLOAT32,
        sensor_msgs::msg::PointField::FLOAT32,
        sensor_msgs::msg::PointField::UINT8,
        sensor_msgs::msg::PointField::UINT8,
        sensor_msgs::msg::PointField::UINT32,
        sensor_msgs::msg::PointField::UINT8,
        sensor_msgs::msg::PointField::UINT8,
        sensor_msgs::msg::PointField::UINT16,
        sensor_msgs::msg::PointField::UINT8,
        sensor_msgs::msg::PointField::UINT8};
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
    lidar_publisher_->publish(message);
  }

  void publishLidarImu(const prism_ros_adapter::LidarImuSample& sample) {
    sensor_msgs::msg::Imu message;
    message.header.stamp = rosTime(sample.timestamp_ns);
    message.header.frame_id = lidar_imu_frame_;
    message.orientation_covariance[0] = -1.0;
    message.linear_acceleration.x = sample.acceleration_m_s2[0];
    message.linear_acceleration.y = sample.acceleration_m_s2[1];
    message.linear_acceleration.z = sample.acceleration_m_s2[2];
    message.angular_velocity.x = sample.angular_velocity_rad_s[0];
    message.angular_velocity.y = sample.angular_velocity_rad_s[1];
    message.angular_velocity.z = sample.angular_velocity_rad_s[2];
    lidar_imu_publisher_->publish(message);
  }

  void publishStatus(const prism_ros_adapter::DriverStatus& status) {
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = now();
    diagnostic_msgs::msg::DiagnosticStatus diagnostic;
    diagnostic.name = "Prism ROS adapter";
    diagnostic.hardware_id = status.product_serial;
    diagnostic.level = status.error.empty()
                           ? diagnostic_msgs::msg::DiagnosticStatus::OK
                           : diagnostic_msgs::msg::DiagnosticStatus::ERROR;
    diagnostic.message = status.error.empty() ? status.state : status.error;
    if (!dds_ack_supported_ && status.error.empty()) {
      diagnostic.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      diagnostic.message = status.state + "; DDS acknowledgment API unavailable";
    }
    const auto ack_timeouts=dds_ack_timeouts_.load();
    size_t ack_unconfirmed_streams = lidar_imu_batch_ack_.unconfirmed() ? 1 : 0;
    for (const auto& window : camera_ack_) ack_unconfirmed_streams += window.unconfirmed();
    for (const auto& window : mono_ack_) ack_unconfirmed_streams += window.unconfirmed();
    for (const auto& window : board_imu_ack_) ack_unconfirmed_streams += window.unconfirmed();
    for (const auto& window : board_imu_batch_ack_) ack_unconfirmed_streams += window.unconfirmed();
    if(ack_unconfirmed_streams && status.error.empty()) {
      diagnostic.level=diagnostic_msgs::msg::DiagnosticStatus::WARN;
      diagnostic.message=status.state+"; DDS delivery unconfirmed";
    }
    diagnostic.values.push_back(keyValue("dds_ack_timeouts",std::to_string(ack_timeouts)));
    diagnostic.values.push_back(keyValue("dds_ack_errors",std::to_string(dds_ack_errors_.load())));
    diagnostic.values.push_back(keyValue("dds_ack_unconfirmed_streams",std::to_string(ack_unconfirmed_streams)));
    diagnostic.values.push_back(keyValue("dds_ack_supported", dds_ack_supported_ ? "true" : "false"));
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
    diagnostics_publisher_->publish(array);
  }

  std::array<rclcpp::Publisher<prism_ros_msgs::msg::BatchIMUMessage>::SharedPtr, 2> board_imu_batch_publishers_;
  rclcpp::Publisher<prism_ros_msgs::msg::BatchIMUMessage>::SharedPtr lidar_imu_batch_publisher_;
  std::array<prism_ros_adapter::PublicationAckWindow, 2> board_imu_batch_ack_;
  prism_ros_adapter::PublicationAckWindow lidar_imu_batch_ack_;
  std::string topic_prefix_;
  static constexpr bool dds_ack_supported_ =
      prism_ros_adapter::HasPublicationAckWait<rclcpp::Publisher<sensor_msgs::msg::Imu>>::value &&
      prism_ros_adapter::HasPublicationAckWait<rclcpp::Publisher<sensor_msgs::msg::CompressedImage>>::value;
  bool reliable_sensor_qos_=true;
  std::atomic<uint64_t> dds_ack_timeouts_{0};
  std::atomic<uint64_t> dds_ack_errors_{0};
  std::array<prism_ros_adapter::PublicationAckWindow,4> camera_ack_;
  std::array<prism_ros_adapter::PublicationAckWindow, 4> mono_ack_;
  std::array<rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr, 4> mono_publishers_;
  std::array<prism_ros_adapter::PublicationAckWindow,2> board_imu_ack_{
      prism_ros_adapter::PublicationAckWindow(64),prism_ros_adapter::PublicationAckWindow(64)};
  std::string camera_frame_prefix_;
  std::string board_imu_frame_prefix_;
  std::string lidar_frame_;
  std::string lidar_imu_frame_;
  std::array<rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr, 4>
      camera_publishers_;
  rclcpp::Publisher<prism_ros_msgs::msg::CameraFrameMetadata>::SharedPtr
      camera_metadata_publisher_;
  std::array<rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr, 2>
      board_imu_publishers_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr lidar_imu_publisher_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
      diagnostics_publisher_;
  rclcpp::Service<prism_ros_msgs::srv::GetExposure>::SharedPtr
      get_exposure_service_;
  rclcpp::Service<prism_ros_msgs::srv::SetTargetBrightness>::SharedPtr
      set_target_brightness_service_;
  rclcpp::Service<prism_ros_msgs::srv::SetCameraExposure>::SharedPtr
      set_camera_exposure_service_;
  rclcpp::Service<prism_ros_msgs::srv::SetExposureLimits>::SharedPtr
      set_exposure_limits_service_;
  rclcpp::Service<prism_ros_msgs::srv::SyncSystemTime>::SharedPtr
      sync_system_time_service_;
  rclcpp::Service<prism_ros_msgs::srv::GetDeviceInfo>::SharedPtr
      get_device_info_service_;
  rclcpp::Service<prism_ros_msgs::srv::GetDeviceConfiguration>::SharedPtr
      get_device_configuration_service_;
  rclcpp::Service<prism_ros_msgs::srv::SetDeviceConfiguration>::SharedPtr
      set_device_configuration_service_;
  rclcpp::Service<prism_ros_msgs::srv::GetLidarStatus>::SharedPtr
      get_lidar_status_service_;
  rclcpp::Service<prism_ros_msgs::srv::GetLidarNetwork>::SharedPtr
      get_lidar_network_service_;
  rclcpp::Service<prism_ros_msgs::srv::SetLidarNetwork>::SharedPtr
      set_lidar_network_service_;
  rclcpp::Service<prism_ros_msgs::srv::ProbeLidarNetwork>::SharedPtr
      probe_lidar_network_service_;
  rclcpp::Service<prism_ros_msgs::srv::GetStreamState>::SharedPtr
      get_stream_state_service_;
  rclcpp::Service<prism_ros_msgs::srv::ControlStreams>::SharedPtr
      control_streams_service_;
  rclcpp::Service<prism_ros_msgs::srv::GetWifiHotspot>::SharedPtr
      get_wifi_hotspot_service_;
  rclcpp::Service<prism_ros_msgs::srv::SetWifiHotspot>::SharedPtr
      set_wifi_hotspot_service_;
  rclcpp::Publisher<prism_ros_msgs::msg::GnssTimingStatus>::SharedPtr gnss_publisher_;
  rclcpp::Publisher<prism_ros_msgs::msg::GnssReceptionStatus>::SharedPtr reception_publisher_;
  rclcpp::Publisher<prism_ros_msgs::msg::TimeSyncRtkStatus>::SharedPtr rtk_module_publisher_;
  rclcpp::Publisher<prism_ros_msgs::msg::GnssObservations>::SharedPtr observations_publisher_;
  rclcpp::Publisher<prism_ros_msgs::msg::GnssRawData>::SharedPtr gnss_raw_publisher_, cors_raw_publisher_;
  rclcpp::Publisher<prism_ros_msgs::msg::ReceiverPosition>::SharedPtr gnss_receiver_publisher_;
  rclcpp::Publisher<prism_ros_msgs::msg::ReceiverPosition>::SharedPtr rtk_receiver_publisher_;
  rclcpp::Publisher<prism_ros_msgs::msg::RtcmData>::SharedPtr rover_rtcm_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr gnss_fix_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr rtk_fix_publisher_;
  std::vector<rclcpp::ServiceBase::SharedPtr> navigation_services_;
  std::unique_ptr<prism_ros_adapter::Driver> driver_;
};

}  // namespace

// Resolve the installed profile before DDS participant creation, including
// direct `ros2 run` and RK-local launches. Explicit user profiles take priority.
// Fast DDS 2.6 waits for its periodic heartbeat to request ACKs when history
// is not full; the default 3s period exceeds our bounded 100ms ACK window.
int main(int argc, char** argv) {
  try {
    const char* rmw = std::getenv("RMW_IMPLEMENTATION");
    if ((!rmw || std::string(rmw).find("fastrtps") != std::string::npos) &&
        !std::getenv("FASTRTPS_DEFAULT_PROFILES_FILE") &&
        !std::getenv("FASTDDS_DEFAULT_PROFILES_FILE") &&
        !std::filesystem::exists("DEFAULT_FASTRTPS_PROFILES.xml") &&
        !std::filesystem::exists("DEFAULT_FASTDDS_PROFILES.xml")) {
#if __has_include(<ament_index_cpp/get_package_share_path.hpp>)
      const auto share = ament_index_cpp::get_package_share_path("prism_ros_driver");
#else
      const std::filesystem::path share =
          ament_index_cpp::get_package_share_directory("prism_ros_driver");
#endif
#if defined(PRISM_FASTDDS_V3)
      const auto profile = (share / "config" / "fastdds3.xml").string();
      const char* profile_env = "FASTDDS_DEFAULT_PROFILES_FILE";
#else
      const auto profile = (share / "config" / "fastdds.xml").string();
      const char* profile_env = "FASTRTPS_DEFAULT_PROFILES_FILE";
#endif
      if (!std::filesystem::is_regular_file(profile) ||
          setenv(profile_env, profile.c_str(), 0) != 0)
        throw std::runtime_error("cannot configure installed DDS heartbeat profile");
    }
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PrismRos2Node>();
    // Construct the executor while the context is valid. An immediate open
    // failure (e.g. missing network password) must not race its construction
    // against shutdown in a newly started thread and call std::terminate.
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::exception_ptr spin_error;
    std::thread spinner([&]() {
      try { executor.spin(); }
      catch (...) {
        spin_error = std::current_exception();
        node->requestStop();
      }
    });
    try {
      node->run();
    } catch (...) {
      executor.cancel();
      rclcpp::shutdown();
      if (spinner.joinable()) spinner.join();
      throw;
    }
    executor.cancel();
    rclcpp::shutdown();
    if (spinner.joinable()) spinner.join();
    if (spin_error) std::rethrow_exception(spin_error);
    return 0;
  } catch (const std::exception& error) {
    RCLCPP_FATAL(rclcpp::get_logger("prism_ros_driver"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
}
