#pragma once

#include <chrono>
#include <cstdint>
#include <utility>

#include <rclcpp/clock.hpp>

namespace mission_executor
{

/// Mission time in nanoseconds: the simulator's clock when there is one, else the steady clock.
/// The simulator's clock reads 0 until its first message, and goes back when it is reset.
inline int64_t missionTime(rclcpp::Clock & clock)
{
  if (clock.ros_time_is_active()) {
    return clock.now().nanoseconds();
  }
  return std::chrono::nanoseconds(std::chrono::steady_clock::now().time_since_epoch()).count();
}

/// Adds up mission time, for a timeout or a wait. Only steps forward between two calls of
/// seconds() count: neither the start of the simulator's clock nor a step back does, and the
/// time counted before a step back is kept. Call seconds() regularly.
class MissionTimer
{
public:
  explicit MissionTimer(rclcpp::Clock::SharedPtr clock) : clock_(std::move(clock)) { restart(); }

  void restart()
  {
    last_ = missionTime(*clock_);
    elapsed_ = 0;
  }

  double seconds()
  {
    const int64_t now = missionTime(*clock_);
    if (last_ != 0 && now > last_) {
      elapsed_ += now - last_;
    }
    last_ = now;
    return static_cast<double>(elapsed_) * 1e-9;
  }

private:
  rclcpp::Clock::SharedPtr clock_;
  int64_t last_{0};
  int64_t elapsed_{0};
};

}  // namespace mission_executor
