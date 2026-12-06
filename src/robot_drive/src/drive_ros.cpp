#include "robot_drive/drive_ros.hpp"

#include <utility>

namespace robot_drive
{
namespace
{
constexpr int kQueueDepth = 10;
constexpr std::int64_t kNanosecondsPerSecond = 1'000'000'000;

builtin_interfaces::msg::Time ros_time(std::int64_t stamp)
{
  builtin_interfaces::msg::Time time;
  time.sec = static_cast<std::int32_t>(stamp / kNanosecondsPerSecond);
  time.nanosec = static_cast<std::uint32_t>(stamp % kNanosecondsPerSecond);
  return time;
}
}  // namespace

DriveRos::DriveRos(std::int64_t timeout_ns)
: policy_(timeout_ns), context_(std::make_shared<rclcpp::Context>())
{
  context_->init(0, nullptr);
  node_ = std::make_shared<rclcpp::Node>(
    "track_drive", rclcpp::NodeOptions().context(context_));
  command_ = node_->create_subscription<msg::TrackCommand>(
    "/track_drive/command", rclcpp::QoS(kQueueDepth).reliable().durability_volatile(),
    [](msg::TrackCommand::ConstSharedPtr) {});
  publisher_ = node_->create_publisher<msg::TrackDriveState>(
    "/track_drive/state", rclcpp::QoS(kQueueDepth).best_effort().durability_volatile());
}

DriveRos::~DriveRos()
{
  command_.reset();
  publisher_.reset();
  node_.reset();
  context_->shutdown("Track drive simulation removed");
}

void DriveRos::discard_commands()
{
  msg::TrackCommand command;
  rclcpp::MessageInfo info;
  for (int i = 0; i < kQueueDepth && command_->take(command, info); ++i) {
  }
}

void DriveRos::reset()
{
  discard_commands();
  policy_.reset();
  last_stamp_.reset();
  clock_fault_ = false;
  ++epoch_;
}

bool DriveRos::advance(std::int64_t stamp_ns)
{
  if (stamp_ns < 0 || stamp_ns > kMaxStampNs) {
    if (!clock_fault_) {
      RCLCPP_ERROR(node_->get_logger(), "Track drive inhibited: simulation stamp outside ROS Time range");
    }
    clock_fault_ = true;
    discard_commands();
    policy_.reset();
    return false;
  }

  if (clock_fault_ || (last_stamp_ && stamp_ns < *last_stamp_)) {
    reset();
  }
  last_stamp_ = stamp_ns;

  msg::TrackCommand command;
  rclcpp::MessageInfo info;
  for (int i = 0; i < kQueueDepth && command_->take(command, info); ++i) {
    policy_.accept(command.direction, command.drive, stamp_ns);
  }
  policy_.update(stamp_ns);
  return true;
}

void DriveRos::publish(msg::TrackDriveState sample, std::uint64_t step)
{
  if (clock_fault_ || !last_stamp_) {
    return;
  }
  const auto & state = policy_.state();
  sample.header.frame_id = "world";
  sample.header.stamp = ros_time(*last_stamp_);
  sample.step = step;
  sample.epoch = epoch_;
  sample.direction = state.direction;
  sample.state_reason = state.reason;
  sample.last_rejection = state.last_rejection;
  sample.accepted_count = state.accepted_count;
  sample.rejected_count = state.rejected_count;
  sample.deadline_active = state.deadline.has_value();
  sample.accepted_at = ros_time(state.accepted_at.value_or(0));
  sample.expires_at = ros_time(state.deadline.value_or(0));
  sample.requested_drive = state.request;

  for (std::size_t side = 0; side < sample.front_speed_valid.size(); ++side) {
    if (!sample.front_speed_valid[side]) {
      sample.motor_speed_rad_s[2 * side] = 0.0;
      sample.motor_speed_rad_s[2 * side + 1] = 0.0;
    }
    if (!sample.rear_speed_valid[side]) {
      sample.rear_speed_rad_s[side] = 0.0;
    }
  }
  if (!sample.chassis_state_valid) {
    sample.chassis_pose = geometry_msgs::msg::Pose();
    sample.chassis_pose.orientation.w = 1.0;
    sample.chassis_twist = geometry_msgs::msg::Twist();
  }
  publisher_->publish(sample);
}

const PolicyState & DriveRos::state() const
{
  return policy_.state();
}
}  // namespace robot_drive
