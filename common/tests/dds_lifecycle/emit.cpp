// Synthetic IMU only. Run with run.py on an isolated localhost ROS domain.
#include <rclcpp/rclcpp.hpp>
#include <prism_ros_msgs/msg/batch_imu_message.hpp>
#include "prism_ros_adapter/publication_ack.hpp"
#include <chrono>
#include <filesystem>
#include <iostream>
#include <thread>
using namespace std::chrono_literals;
int main(int argc, char** argv) {
  if (argc != 2) return 2;
  const std::filesystem::path root(argv[1]);
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("prism_ack_lifecycle_emitter");
  auto pub = node->create_publisher<prism_ros_msgs::msg::BatchIMUMessage>(
      "/prism_ack_probe/imu0/batch", rclcpp::QoS(512).reliable().durability_volatile());
  prism_ros_adapter::PublicationAckWindow ack;
  using Result = prism_ros_adapter::PublicationAckResult;
  uint64_t seq=0, failures=0, deferred=0, confirmed=0, inactive=0, loops=0;
  const auto end=std::chrono::steady_clock::now()+90s;
  auto report=[&] {
    std::cout << "{\"sent\":" << seq << ",\"subscribers\":" << pub->get_subscription_count()
        << ",\"timeouts\":" << failures << ",\"deferred\":" << deferred
        << ",\"confirmed\":" << confirmed << ",\"inactive\":" << inactive
        << ",\"unconfirmed\":" << ack.unconfirmed() << "}" << std::endl;
  };
  while (rclcpp::ok() && !std::filesystem::exists(root/"stop") && std::chrono::steady_clock::now()<end) {
    const auto next=std::chrono::steady_clock::now()+20ms;
    if (std::filesystem::exists(root/"start")) {
      prism_ros_msgs::msg::BatchIMUMessage msg;
      for (size_t i=0;i<16;++i) {
        msg.timestamp_ns.push_back(1000000000ULL+seq*20000000ULL+i*1250000ULL);
        msg.acceleration_x.push_back(static_cast<double>(seq));
        msg.acceleration_y.push_back(0); msg.acceleration_z.push_back(9.8);
        msg.angular_velocity_x.push_back(0); msg.angular_velocity_y.push_back(0); msg.angular_velocity_z.push_back(0);
      }
      msg.header.stamp=rclcpp::Time(msg.timestamp_ns.front());
      msg.header.frame_id="prism_imu_0";
      pub->publish(msg);
      const auto result=ack.published(true,pub->get_subscription_count(),[&](auto timeout) {
        return pub->wait_for_all_acked(timeout);
      });
      failures+=result==Result::TimedOut;
      deferred+=result==Result::Deferred;
      confirmed+=result==Result::Confirmed;
      inactive+=result==Result::NotRequired;
      ++seq;
    }
    if (++loops%5==0) report();
    std::this_thread::sleep_until(next);
  }
  report();
  const bool expired=std::chrono::steady_clock::now()>=end;
  rclcpp::shutdown();
  return expired ? 3 : 0;
}
