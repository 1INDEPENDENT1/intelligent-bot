#pragma once

#include <cstdint>
#include <optional>

#include <rclcpp/rclcpp.hpp>
#include "robot_drive/drive_policy.hpp"
#include "robot_drive/msg/track_command.hpp"
#include "robot_drive/msg/track_drive_state.hpp"

namespace robot_drive
{
class DriveRos
{
public:
  explicit DriveRos(std::int64_t timeout_ns);
  ~DriveRos();
  bool advance(std::int64_t stamp_ns);
  void reset();
  void publish(msg::TrackDriveState sample, std::uint64_t step);
  const PolicyState & state() const;

private:
  void discard_commands();

  DrivePolicy policy_;
  rclcpp::Context::SharedPtr context_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<msg::TrackCommand>::SharedPtr command_;
  rclcpp::Publisher<msg::TrackDriveState>::SharedPtr publisher_;
  std::optional<std::int64_t> last_stamp_;
  std::uint64_t epoch_{0};
  bool clock_fault_{false};
};
}  // namespace robot_drive
