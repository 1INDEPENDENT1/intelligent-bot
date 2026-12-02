#include "robot_drive/drive_ros.hpp"

#include <chrono>
#include <limits>
#include <thread>

#include <gtest/gtest.h>

namespace robot_drive
{
namespace
{
using Command = msg::TrackCommand;
using State = msg::TrackDriveState;
using namespace std::chrono_literals;

template<class Predicate>
void await(Predicate predicate)
{
  const auto deadline = std::chrono::steady_clock::now() + 5s;
  while (!predicate()) {
    if (std::chrono::steady_clock::now() >= deadline) {
      throw std::runtime_error("ROS observation did not arrive within test budget");
    }
    std::this_thread::sleep_for(2ms);
  }
}

class Client
{
public:
  Client()
  {
    context->init(0, nullptr);
    node = std::make_shared<rclcpp::Node>("drive_test", rclcpp::NodeOptions().context(context));
    commands = node->create_publisher<Command>("/track_drive/command", rclcpp::QoS(10).reliable());
    states = node->create_subscription<State>(
      "/track_drive/state", rclcpp::QoS(10).best_effort(), [](State::ConstSharedPtr) {});
  }

  void ready()
  {
    await([&] {return commands->get_subscription_count() && states->get_publisher_count();});
  }

  void send(uint8_t direction, double drive)
  {
    Command request;
    request.direction = direction;
    request.drive = drive;
    commands->publish(request);
  }

  State observed(DriveRos & controller, State sample = State())
  {
    const auto step = next_step++;
    State received;
    rclcpp::MessageInfo info;
    await([&] {
      controller.publish(sample, step);
      return states->take(received, info) && received.step == step;
    });
    return received;
  }

  rclcpp::Context::SharedPtr context = std::make_shared<rclcpp::Context>();
  rclcpp::Node::SharedPtr node;
  rclcpp::Publisher<Command>::SharedPtr commands;
  rclcpp::Subscription<State>::SharedPtr states;
  std::uint64_t next_step{17};
};

TEST(DriveRos, TakesTypedCommandsInOrderAndPublishesTheirStep)
{
  DriveRos controller(35);
  Client client;
  client.ready();
  client.send(Command::FORWARD, 1.0);
  client.send(Command::LEFT, 0.5);

  await([&] {return controller.advance(100) && controller.state().accepted_count == 2;});
  const auto sample = client.observed(controller);

  EXPECT_EQ(sample.direction, Command::LEFT);
  EXPECT_EQ(sample.requested_drive, (std::array<double, 2>{-0.5, 0.5}));
  EXPECT_EQ(sample.header.frame_id, "world");
  EXPECT_EQ(sample.header.stamp.nanosec, 100u);
  EXPECT_EQ(sample.accepted_at.nanosec, 100u);
  EXPECT_EQ(sample.expires_at.nanosec, 135u);
  EXPECT_EQ(sample.step, 17u);
}

TEST(DriveRos, RejectsInvalidAndOutOfRangeRequestsWithoutRenewal)
{
  DriveRos controller(10);
  Client client;
  client.ready();
  client.send(Command::RIGHT, 0.5);
  await([&] {return controller.advance(kMaxStampNs - 10) && controller.state().accepted_count == 1;});

  client.send(Command::RIGHT, std::numeric_limits<double>::quiet_NaN());
  client.send(Command::RIGHT, 1.0);
  await([&] {return controller.advance(kMaxStampNs - 9) && controller.state().rejected_count == 2;});
  const auto sample = client.observed(controller);

  EXPECT_EQ(sample.last_rejection, State::DEADLINE_OUT_OF_RANGE);
  EXPECT_EQ(sample.accepted_count, 1u);
  EXPECT_EQ(sample.expires_at.sec, std::numeric_limits<int32_t>::max());
  EXPECT_EQ(sample.expires_at.nanosec, 999999999u);
  ASSERT_TRUE(controller.advance(kMaxStampNs));
  EXPECT_EQ(controller.state().reason, State::EXPIRED);
}

TEST(DriveRos, RejectsInvalidTypedRequestsWhileIdleAndAllowsRecovery)
{
  DriveRos controller(10);
  Client client;
  client.ready();
  const double infinity = std::numeric_limits<double>::infinity();
  const std::array<std::pair<uint8_t, double>, 7> invalid{{
    {99, 0.5}, {Command::FORWARD, std::numeric_limits<double>::quiet_NaN()},
    {Command::FORWARD, infinity}, {Command::REVERSE, -infinity},
    {Command::LEFT, -0.5}, {Command::RIGHT, 1.5}, {Command::STOP, 0.5}}};

  for (const auto & [direction, drive] : invalid) {
    const auto previous = controller.state().rejected_count;
    client.send(direction, drive);
    await([&] {return controller.advance(100) && controller.state().rejected_count > previous;});
    const auto sample = client.observed(controller);
    EXPECT_EQ(sample.last_rejection,
      direction == 99 ? State::INVALID_DIRECTION : State::INVALID_MAGNITUDE);
    EXPECT_EQ(sample.accepted_count, 0u);
    EXPECT_EQ(sample.requested_drive, (std::array<double, 2>{0.0, 0.0}));
    EXPECT_FALSE(sample.deadline_active);
  }

  client.send(Command::FORWARD, 1.0);
  await([&] {return controller.advance(100) && controller.state().accepted_count == 1;});
  EXPECT_EQ(client.observed(controller).state_reason, State::ACTIVE);
}

TEST(DriveRos, PublishesUnavailableMeasurementsWithoutInventingMotion)
{
  DriveRos controller(20);
  Client client;
  client.ready();
  ASSERT_TRUE(controller.advance(10));
  State measurement;
  measurement.front_speed_valid = {true, false};
  measurement.motor_speed_rad_s = {2.0, 2.0, 3.0, 3.0};
  measurement.rear_speed_rad_s = {4.0, 4.0};
  measurement.chassis_pose.position.x = 8.0;

  const auto sample = client.observed(controller, measurement);

  EXPECT_FALSE(sample.front_feedback_ready);
  EXPECT_EQ(sample.motor_speed_rad_s, (std::array<double, 4>{2.0, 2.0, 0.0, 0.0}));
  EXPECT_EQ(sample.rear_speed_rad_s, (std::array<double, 2>{0.0, 0.0}));
  EXPECT_FALSE(sample.chassis_state_valid);
  EXPECT_EQ(sample.chassis_pose.position.x, 0.0);
  EXPECT_EQ(sample.chassis_pose.orientation.w, 1.0);
}

TEST(DriveRos, DisarmsOutsideWireRangeAndStartsFreshEpochOnRecovery)
{
  DriveRos controller(20);
  Client client;
  client.ready();
  client.send(Command::FORWARD, 1.0);
  await([&] {return controller.advance(10) && controller.state().accepted_count == 1;});

  EXPECT_FALSE(controller.advance(kMaxStampNs + 1));
  EXPECT_EQ(controller.state().request, (std::array<double, 2>{0.0, 0.0}));
  EXPECT_TRUE(controller.advance(0));
  const auto sample = client.observed(controller);
  EXPECT_EQ(sample.epoch, 1u);
  EXPECT_EQ(sample.state_reason, State::RESET);
  EXPECT_FALSE(sample.deadline_active);
}
}  // namespace
}  // namespace robot_drive
