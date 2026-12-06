#include <array>
#include <charconv>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <utility>

#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <sdf/Element.hh>

#include "robot_drive/drive_ros.hpp"
#include "robot_drive/motor_model.hpp"

namespace robot_drive
{
namespace
{
constexpr std::array<const char *, 2> kFront{
  "left_front_sprocket_joint", "right_front_sprocket_joint"};
constexpr std::array<const char *, 2> kRear{
  "left_rear_roller_joint", "right_rear_roller_joint"};

std::optional<double> measured_speed(
  const gz::sim::Joint & joint, const gz::sim::EntityComponentManager & ecm)
{
  const auto speeds = joint.Velocity(ecm);
  if (!speeds || speeds->size() != 1 || !std::isfinite(speeds->front())) {
    return std::nullopt;
  }
  return speeds->front();
}

void measure_chassis(
  msg::TrackDriveState & sample, const gz::sim::Link & chassis,
  const gz::sim::EntityComponentManager & ecm)
{
  const auto pose = chassis.WorldPose(ecm);
  const auto linear = chassis.WorldLinearVelocity(ecm);
  const auto angular = chassis.WorldAngularVelocity(ecm);
  if (!pose || !linear || !angular || !pose->IsFinite() ||
    !linear->IsFinite() || !angular->IsFinite())
  {
    return;
  }
  sample.chassis_state_valid = true;
  sample.chassis_pose.position.x = pose->X();
  sample.chassis_pose.position.y = pose->Y();
  sample.chassis_pose.position.z = pose->Z();
  sample.chassis_pose.orientation.x = pose->Rot().X();
  sample.chassis_pose.orientation.y = pose->Rot().Y();
  sample.chassis_pose.orientation.z = pose->Rot().Z();
  sample.chassis_pose.orientation.w = pose->Rot().W();
  sample.chassis_twist.linear.x = linear->X();
  sample.chassis_twist.linear.y = linear->Y();
  sample.chassis_twist.linear.z = linear->Z();
  sample.chassis_twist.angular.x = angular->X();
  sample.chassis_twist.angular.y = angular->Y();
  sample.chassis_twist.angular.z = angular->Z();
}
}  // namespace

class DriveSystem final :
  public gz::sim::System, public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate, public gz::sim::ISystemPostUpdate,
  public gz::sim::ISystemReset
{
public:
  void Configure(
    const gz::sim::Entity & entity, const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager & ecm, gz::sim::EventManager &) override
  {
    const gz::sim::Model model(entity);
    for (std::size_t side = 0; side < kFront.size(); ++side) {
      front_[side] = gz::sim::Joint(model.JointByName(ecm, kFront[side]));
      rear_[side] = gz::sim::Joint(model.JointByName(ecm, kRear[side]));
      if (!front_[side].Valid(ecm) || !rear_[side].Valid(ecm)) {
        gzerr << "Track drive cannot resolve front and rear joints\n";
        return;
      }
    }
    chassis_ = gz::sim::Link(model.CanonicalLink(ecm));
    if (!chassis_.Valid(ecm)) {
      gzerr << "Track drive cannot resolve canonical chassis\n";
      return;
    }
    try {
      if (!sdf->HasElement("motor_voltage_v") || !sdf->HasElement("command_timeout_ns")) {
        throw std::invalid_argument("motor voltage and command timeout are required");
      }
      profile_ = motor_profile(sdf->Get<int>("motor_voltage_v"));
      const auto timeout_text = sdf->Get<std::string>("command_timeout_ns");
      std::int64_t timeout_ns{};
      const auto end = timeout_text.data() + timeout_text.size();
      const auto parsed = std::from_chars(timeout_text.data(), end, timeout_ns);
      if (parsed.ec != std::errc{} || parsed.ptr != end) {
        throw std::invalid_argument("command_timeout_ns must be a whole-nanosecond integer");
      }
      ros_ = std::make_unique<DriveRos>(timeout_ns);
      enable_observations(ecm);
    } catch (const std::exception & error) {
      gzerr << "Track drive disabled: " << error.what() << '\n';
    }
  }

  void PreUpdate(const gz::sim::UpdateInfo & info, gz::sim::EntityComponentManager & ecm) override
  {
    if (!ros_) {
      return;
    }
    const auto stamp = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    clock_ready_ = ros_->advance(stamp);
    if (info.paused) {
      if (!clock_ready_) {
        clear_effort(ecm);
      }
      return;
    }

    const auto left = measured_speed(front_[0], ecm);
    const auto right = measured_speed(front_[1], ecm);
    feedback_ready_ = left.has_value() && right.has_value();
    motor_effort_.fill(0.0);
    if (clock_ready_ && feedback_ready_) {
      const auto & drive = ros_->state().request;
      const double left_effort = motor_torque(profile_, drive[0], *left);
      const double right_effort = motor_torque(profile_, drive[1], *right);
      motor_effort_ = {left_effort, left_effort, right_effort, right_effort};
    }
    for (std::size_t side = 0; side < front_.size(); ++side) {
      front_[side].SetForce(ecm, {motor_effort_[2 * side] + motor_effort_[2 * side + 1]});
    }
  }

  void PostUpdate(
    const gz::sim::UpdateInfo & info, const gz::sim::EntityComponentManager & ecm) override
  {
    if (!ros_ || info.paused || !clock_ready_) {
      return;
    }
    msg::TrackDriveState sample;
    sample.front_feedback_ready = feedback_ready_;
    sample.motor_torque_nm = motor_effort_;
    for (std::size_t side = 0; side < front_.size(); ++side) {
      const auto front = measured_speed(front_[side], ecm);
      const auto rear = measured_speed(rear_[side], ecm);
      sample.front_speed_valid[side] = front.has_value();
      sample.rear_speed_valid[side] = rear.has_value();
      sample.motor_speed_rad_s[2 * side] = front.value_or(0.0);
      sample.motor_speed_rad_s[2 * side + 1] = front.value_or(0.0);
      sample.rear_speed_rad_s[side] = rear.value_or(0.0);
    }
    measure_chassis(sample, chassis_, ecm);
    ros_->publish(std::move(sample), info.iterations);
  }

  void Reset(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager & ecm) override
  {
    if (ros_) {
      ros_->reset();
      clock_ready_ = false;
      feedback_ready_ = false;
      clear_effort(ecm);
      enable_observations(ecm);
    }
  }

private:
  void clear_effort(gz::sim::EntityComponentManager & ecm)
  {
    motor_effort_.fill(0.0);
    for (auto & joint : front_) {
      joint.SetForce(ecm, {0.0});
    }
  }

  void enable_observations(gz::sim::EntityComponentManager & ecm)
  {
    for (std::size_t side = 0; side < front_.size(); ++side) {
      front_[side].EnableVelocityCheck(ecm);
      rear_[side].EnableVelocityCheck(ecm);
    }
    chassis_.EnableVelocityChecks(ecm);
  }

  std::unique_ptr<DriveRos> ros_;
  MotorProfile profile_{};
  std::array<gz::sim::Joint, 2> front_{gz::sim::Joint(), gz::sim::Joint()};
  std::array<gz::sim::Joint, 2> rear_{gz::sim::Joint(), gz::sim::Joint()};
  gz::sim::Link chassis_{};
  std::array<double, 4> motor_effort_{};
  bool clock_ready_{false};
  bool feedback_ready_{false};
};
}  // namespace robot_drive

GZ_ADD_PLUGIN(
  robot_drive::DriveSystem, gz::sim::System, gz::sim::ISystemConfigure,
  gz::sim::ISystemPreUpdate, gz::sim::ISystemPostUpdate, gz::sim::ISystemReset)
