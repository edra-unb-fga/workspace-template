#pragma once

#include <chrono>
#include <cstdint>
#include <utility>

#include <rclcpp/clock.hpp>

namespace mission_executor
{

/// Measures mission time: the simulator's clock when there is one, else the steady clock.
class MissionTimer
{
public:
  explicit MissionTimer(rclcpp::Clock::SharedPtr clock) : clock_(std::move(clock)) { restart(); }

  void restart() { start_ = now(); }

  double seconds()
  {
    const int64_t time = now();
    // The simulator's clock reads 0 until its first message, and goes back when it is reset.
    if (start_ == 0 || time < start_) {
      start_ = time;
    }
    return static_cast<double>(time - start_) * 1e-9;
  }

private:
  int64_t now() const
  {
    if (clock_->ros_time_is_active()) {
      return clock_->now().nanoseconds();
    }
    return std::chrono::nanoseconds(std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  rclcpp::Clock::SharedPtr clock_;
  int64_t start_{0};
};

}  // namespace mission_executor
