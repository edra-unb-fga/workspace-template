#pragma once

#include <rclcpp/qos.hpp>

namespace mission_executor::topics
{
inline constexpr char kState[] = "flight/state";
inline constexpr char kProgress[] = "flight/mission_progress";
inline constexpr char kMission[] = "/mission/state";
inline constexpr char kTransitions[] = "/mission/transitions";

inline const auto kFlightQoS = rclcpp::QoS(10);
inline const auto kMissionQoS = rclcpp::QoS(1).transient_local();
inline const auto kTransitionQoS = rclcpp::QoS(100);
inline const auto kStatusQoS = rclcpp::QoS(10);
// Tree inputs must accept both reliable and best-effort publishers.
inline const auto kInputQoS = rclcpp::SensorDataQoS();
}  // namespace mission_executor::topics
