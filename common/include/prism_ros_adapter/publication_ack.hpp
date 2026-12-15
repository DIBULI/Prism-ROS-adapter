#pragma once

#include <atomic>
#include <chrono>
#include <cstddef>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace prism_ros_adapter {

// Foxy predates the public rclcpp acknowledgment API. Detect the actual API
// instead of inferring support from a distribution name or version number.
template <typename Publisher, typename = void>
struct HasPublicationAckWait : std::false_type {};

template <typename Publisher>
struct HasPublicationAckWait<Publisher, std::void_t<decltype(
    std::declval<Publisher&>().wait_for_all_acked(std::chrono::milliseconds(100)))>>
    : std::true_type {};

// Used only by a stream's publication worker, never by the SDK receive thread.
// Healthy streams retain the bounded ACK window. After a failure, limit blocking
// probes to one per second instead of imposing 100 ms on every subsequent batch.
// An ACK is DDS reception, not proof of application/disk delivery.
enum class PublicationAckResult {
  NotRequired, WindowPending, Confirmed, Deferred, TimedOut
};

class PublicationAckWindow {
 public:
  using Clock = std::chrono::steady_clock;
  explicit PublicationAckWindow(std::size_t limit = 1) : limit_(limit) {
    if (!limit) throw std::invalid_argument("ACK window must be positive");
  }

  template <typename Wait>
  PublicationAckResult published(bool reliable, std::size_t subscribers, Wait&& wait,
                                Clock::time_point now = Clock::now()) {
    if (!reliable || !subscribers) {
      pending_ = 0;
      unconfirmed_.store(false);
      return PublicationAckResult::NotRequired;
    }
    if (pending_ < limit_) ++pending_;
    if (pending_ < limit_) return PublicationAckResult::WindowPending;
    if (unconfirmed_.load() && now < retry_after_)
      return PublicationAckResult::Deferred;
    // A timeout/exception remains unconfirmed during the cooldown. Do not count
    // skipped checks as ACKs or as new timeouts. Use steady time, not ROS /clock.
    try {
      if (!wait(std::chrono::milliseconds(100))) {
        failed(now);
        return PublicationAckResult::TimedOut;
      }
    } catch (...) {
      failed(now);
      throw;
    }
    pending_ = 0;
    unconfirmed_.store(false);
    return PublicationAckResult::Confirmed;
  }

  // Diagnostic reads may run on another worker; all other fields are owned by
  // the publication worker. No subscriber is an inactive check, not an ACK.
  bool unconfirmed() const noexcept { return unconfirmed_.load(); }

 private:
  void failed(Clock::time_point now) {
    retry_after_ = now + std::chrono::seconds(1);
    unconfirmed_.store(true);
  }
  const std::size_t limit_;
  std::size_t pending_ = 0;
  Clock::time_point retry_after_{};
  std::atomic<bool> unconfirmed_{false};
};

} // namespace prism_ros_adapter
