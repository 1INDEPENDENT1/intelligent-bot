#ifndef ROBOT_DRIVE_TEST__DRIVE_PHYSICS_FIXTURE_HPP_
#define ROBOT_DRIVE_TEST__DRIVE_PHYSICS_FIXTURE_HPP_

#include "robot_drive/msg/track_command.hpp"
#include "robot_drive/msg/track_drive_state.hpp"

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/world_control.pb.h>
#include <gz/sim/Joint.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/TestFixture.hh>
#include <gz/sim/World.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/transport/Node.hh>
#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <limits>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace track_test
{
using Nanoseconds = std::chrono::nanoseconds;
using Command = robot_drive::msg::TrackCommand;
using State = robot_drive::msg::TrackDriveState;
using gz::sim::EntityComponentManager;
using gz::sim::UpdateInfo;
using gz::sim::components::JointForceCmd;
using gz::sim::components::JointVelocity;

constexpr std::int64_t kStepNs = 1000000;
constexpr std::int64_t kExpiryNs = 250000000;
constexpr std::int64_t kObservationNs = 2000000000;
constexpr double kRoundoff = 32 * std::numeric_limits<double>::epsilon();

inline std::int64_t stamp_ns(const builtin_interfaces::msg::Time & time)
{
  return std::int64_t{time.sec} * 1000000000 + time.nanosec;
}

inline std::int64_t stamp_ns(const UpdateInfo & info)
{
  return std::chrono::duration_cast<Nanoseconds>(info.simTime).count();
}

struct PhysicsSample
{
  std::int64_t stamp;
  std::array<double, 4> speed;
  std::array<double, 2> effort;
  std::array<bool, 2> rear_commanded;
  gz::math::Pose3d pose;
  gz::math::Vector3d linear;
  gz::math::Vector3d angular;
};

struct Capture
{
  std::vector<PhysicsSample> physics;
  std::vector<State> state;
};

class PreHook final : public gz::sim::System, public gz::sim::ISystemPreUpdate,
  public gz::sim::ISystemConfigurePriority, public gz::sim::ISystemReset
{
public:
  using Callback = std::function<void(const UpdateInfo &, EntityComponentManager &)>;
  PreHook(int priority, Callback callback) : priority_(priority), callback_(std::move(callback)) {}
  PriorityType ConfigurePriority() override {return priority_;}
  void Reset(const UpdateInfo &, EntityComponentManager &) override {}
  void PreUpdate(const UpdateInfo & info, EntityComponentManager & ecm) override
  {
    callback_(info, ecm);
  }

private:
  int priority_;
  Callback callback_;
};

struct WorldCase
{
  int voltage;
  std::int64_t step_ns = kStepNs;
  int loaded_side = -1;
  bool disable_effort = false;
  std::optional<double> initial_sim_time;
  bool on_stand = false;
};

inline std::string read_world(int voltage)
{
  const auto path = voltage == 3 ? ROBOT_DRIVE_TEST_WORLD_3 : ROBOT_DRIVE_TEST_WORLD_6;
  std::ifstream input(path);
  if (!input) {
    throw std::runtime_error(std::string("cannot read test world: ") + path);
  }
  std::ostringstream content;
  content << input.rdbuf();
  return content.str();
}

inline void replace_once(std::string & text, const std::string & from, const std::string & to)
{
  const auto start = text.find(from);
  if (start == std::string::npos) {
    throw std::runtime_error("generated world does not contain " + from);
  }
  text.replace(start, from.size(), to);
}

inline gz::sim::ServerConfig world_config(const WorldCase & world_case)
{
  auto world = read_world(world_case.voltage);
  if (world_case.step_ns != kStepNs) {
    replace_once(world, "<max_step_size>0.001</max_step_size>",
      "<max_step_size>0.0005</max_step_size>");
  }
  if (world_case.on_stand) {
    // Bolt the real generated chassis to a stationary stand with both
    // tracks clear of the floor. All four roller joints remain in the model.
    const auto model = world.find("<model name=\"my_robot\">");
    if (model == std::string::npos) {
      throw std::runtime_error("generated world does not contain the drive model");
    }
    const auto position = world.find('>', model) + 1;
    world.insert(position,
      "<joint name=\"acceptance_stand\" type=\"fixed\">"
      "<parent>world</parent><child>base_footprint</child></joint>");
  }
  if (world_case.loaded_side >= 0) {
    const auto side = world_case.loaded_side == 0 ? "left" : "right";
    const auto start = world.find(std::string("<joint name=\"") + side + "_front_sprocket_joint\"");
    const auto end = world.find("</joint>", start);
    const auto damping = world.find("<damping>", start);
    if (start == std::string::npos || end == std::string::npos || damping >= end) {
      throw std::runtime_error("cannot introduce front-joint resistance in generated world");
    }
    const auto value_start = damping + std::string("<damping>").size();
    const auto value_end = world.find("</damping>", value_start);
    const auto base_damping = std::stod(world.substr(value_start, value_end - value_start));
    // Apply up to 80 percent of the rated pair torque at the 6 V no-load
    // reference, leaving margin below the two rated contributions combined.
    constexpr double rated_pair_nm = 2.0 * 0.09806650;
    constexpr double no_load_rad_s = 105 * 2 * 3.14159265358979323846 / 60;
    const auto added_damping = 0.8 * rated_pair_nm / no_load_rad_s;
    world.replace(
      value_start, value_end - value_start, std::to_string(base_damping + added_damping));
  }
  gz::sim::ServerConfig config;
  config.SetSdfString(world);
  config.SetUpdateRate(100000.0);
  if (world_case.initial_sim_time) {
    config.SetInitialSimTime(*world_case.initial_sim_time);
  }
  return config;
}

enum class FeedbackFault {missing, nonfinite};

class DriveFixture
{
public:
  explicit DriveFixture(WorldCase world_case)
  : config_(world_case), context_(std::make_shared<rclcpp::Context>()),
    node_(create_node(context_)), executor_(executor_options(context_)),
    publisher_(node_->create_publisher<Command>("/track_drive/command", rclcpp::QoS(10).reliable())),
    subscriber_(node_->create_subscription<State>(
      "/track_drive/state", rclcpp::QoS(10).best_effort(),
      [this](const State & state) {trace_.state.push_back(state);})),
    fixture_(world_config(world_case))
  {
    executor_.add_node(node_);
    fixture_.OnConfigure([this](auto world, const auto &, auto & ecm, auto &) {
      configure(world, ecm);
    }).OnPostUpdate([this](const auto & info, const auto & ecm) {
      observe(info, ecm);
    }).Finalize();
    add_hook(-10, [this](const UpdateInfo &, EntityComponentManager & ecm) {
      if (!feedback_fault_ || joints_[0] == gz::sim::kNullEntity) {
        return;
      }
      auto * velocity = ecm.Component<JointVelocity>(joints_[0]);
      if (velocity) {
        saved_velocity_ = velocity->Data();
        if (*feedback_fault_ == FeedbackFault::missing) {
          velocity->Data().clear();
        } else {
          velocity->Data() = {std::numeric_limits<double>::quiet_NaN()};
        }
      }
    });
    add_hook(10, [this](const UpdateInfo &, EntityComponentManager & ecm) { observe_effort(ecm); });
  }

  void discover()
  {
    // Set up the drive system while physics is held still.
    advance_steps(1, true);
    for (int attempt = 0; attempt < 400; ++attempt) {
      if (publisher_->get_subscription_count() > 0 && subscriber_->get_publisher_count() > 0) {
        return;
      }
      executor_.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    throw std::runtime_error("drive command and state endpoints failed to match");
  }

  void advance_steps(std::int64_t steps, bool paused = false)
  {
    if (steps <= 0) {
      throw std::invalid_argument("Gazebo step count must be positive");
    }
    const auto server = fixture_.Server();
    if (paused) {
      for (std::int64_t iteration = 0; iteration < steps; ++iteration) {
        if (!server->RunOnce(true)) {
          throw std::runtime_error("Gazebo paused step request failed");
        }
      }
    } else if (!server->Run(true, steps, false)) {
      throw std::runtime_error("Gazebo step request failed");
    }
    executor_.spin_some();
    if (failure_) {
      throw std::runtime_error(*failure_);
    }
  }

  void advance_time(std::int64_t duration)
  {
    if (duration % config_.step_ns != 0) {
      throw std::runtime_error("test duration must be exactly divisible by the physics step");
    }
    advance_steps(duration / config_.step_ns);
  }

  State command(std::uint8_t direction, double magnitude)
  {
    const auto seen = trace_.state.empty() ? 0u : trace_.state.back().accepted_count;
    const auto epoch = trace_.state.empty() ? 0u : trace_.state.back().epoch;
    const auto earliest = trace_.physics.back().stamp + config_.step_ns;
    send(direction, magnitude);
    for (int attempt = 0; attempt < 100; ++attempt) {
      advance_steps(1);
      const auto received = std::find_if(
        trace_.state.rbegin(), trace_.state.rend(),
        [seen, epoch, earliest, direction, magnitude](const State & state) {
          const auto expected = magnitude == 0 ? Command::STOP : direction;
          return state.epoch == epoch && state.accepted_count > seen &&
                 state.direction == expected && stamp_ns(state.accepted_at) >= earliest;
        });
      if (received != trace_.state.rend()) {
        return *received;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    throw std::runtime_error("missing ROS sample for accepted drive command");
  }

  void hold(std::uint8_t direction, double magnitude, std::int64_t duration)
  {
    // Renew every half-deadline until the physics duration has elapsed.
    const auto until = trace_.physics.back().stamp + duration;
    while (trace_.physics.back().stamp < until) {
      const auto accepted = command(direction, magnitude);
      const auto renew_at = stamp_ns(accepted.accepted_at) + kExpiryNs / 2;
      const auto remaining = std::min(until, renew_at) - trace_.physics.back().stamp;
      if (remaining > 0) {
        advance_time(remaining);
      }
    }
  }

  void send(std::uint8_t direction, double magnitude)
  {
    Command request;
    request.direction = direction;
    request.drive = magnitude;
    publisher_->publish(request);
  }

  State state_after(
    const std::function<bool(const State &)> & predicate, std::size_t first = 0)
  {
    for (int attempt = 0; attempt < 100; ++attempt) {
      auto begin = trace_.state.begin() + std::min(first, trace_.state.size());
      const auto received = std::find_if(begin, trace_.state.end(), predicate);
      if (received != trace_.state.end()) {
        return *received;
      }
      advance_steps(1);
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    throw std::runtime_error("missing ROS transition in fixture observation budget");
  }

  void reset_simulation_clock()
  {
    gz::transport::Node node;
    gz::msgs::WorldControl request;
    request.mutable_reset()->set_time_only(true);
    gz::msgs::Boolean response;
    bool accepted = false;
    allow_rewind_ = true;
    if (!node.Request("/world/minimal/control", request, 2000, response, accepted) ||
      !accepted || !response.data())
    {
      throw std::runtime_error("Gazebo reset control request failed");
    }
  }

  void feedback_fault(std::optional<FeedbackFault> value) {feedback_fault_ = value;}
  const Capture & data() const {return trace_;}
  const PhysicsSample & last() const {return trace_.physics.back();}

  const PhysicsSample & at(std::int64_t stamp) const
  {
    const auto item = std::lower_bound(
      trace_.physics.begin(), trace_.physics.end(), stamp,
      [](const PhysicsSample & sample, std::int64_t t) {return sample.stamp < t;});
    if (item == trace_.physics.end() || item->stamp != stamp) {
      throw std::runtime_error("required physics timestamp missing");
    }
    return *item;
  }

  void write_trace(const std::string & name) const
  {
    const auto * output = std::getenv("ROBOT_DRIVE_EVIDENCE_DIR");
    const std::filesystem::path folder =
      output ? output : (std::filesystem::current_path() / "track_drive_observations");
    std::filesystem::create_directories(folder);
    std::ofstream physics(folder / (name + "_physics.csv"));
    std::ofstream state(folder / (name + "_state.csv"));
    if (!physics || !state) {
      throw std::runtime_error("cannot retain drive test traces");
    }
    physics << "stamp_ns,x,y,z,qx,qy,qz,qw,yaw,linear,angular,vx,vy,vz,wx,wy,wz,"
            << "fl,fr,rl,rr,effort_l,effort_r,rear_cmd_l,rear_cmd_r\n";
    physics << std::setprecision(17);
    for (const auto & sample : trace_.physics) {
      physics << sample.stamp << ',' << sample.pose.Pos().X() << ',' << sample.pose.Pos().Y()
              << ',' << sample.pose.Pos().Z() << ',' << sample.pose.Rot().X()
              << ',' << sample.pose.Rot().Y() << ',' << sample.pose.Rot().Z()
              << ',' << sample.pose.Rot().W() << ',' << sample.pose.Rot().Yaw()
              << ',' << sample.linear.Length()
              << ',' << sample.angular.Length() << ',' << sample.linear.X()
              << ',' << sample.linear.Y() << ',' << sample.linear.Z() << ',' << sample.angular.X()
              << ',' << sample.angular.Y() << ',' << sample.angular.Z();
      for (double speed : sample.speed) {
        physics << ',' << speed;
      }
      physics << ',' << sample.effort[0] << ',' << sample.effort[1]
              << ',' << sample.rear_commanded[0] << ',' << sample.rear_commanded[1] << '\n';
    }
    state << "stamp_ns,step,epoch,accepted,rejected,direction,reason,rejection,accepted_at_ns,"
          << "deadline_active,deadline_ns,ready,valid_fl,valid_fr,valid_rl,valid_rr,valid_chassis,"
          << "request_l,request_r,motor_rad_l1,motor_rad_l2,motor_rad_r1,motor_rad_r2,"
          << "motor_nm_l1,motor_nm_l2,motor_nm_r1,motor_nm_r2,rear_rad_l,rear_rad_r,"
          << "x,y,z,qx,qy,qz,qw,vx,vy,vz,wx,wy,wz\n";
    state << std::setprecision(17);
    for (const auto & sample : trace_.state) {
      state << stamp_ns(sample.header.stamp) << ',' << sample.step << ',' << sample.epoch
            << ',' << sample.accepted_count << ',' << sample.rejected_count
            << ',' << +sample.direction << ',' << +sample.state_reason << ',' << +sample.last_rejection
            << ',' << stamp_ns(sample.accepted_at) << ',' << sample.deadline_active
            << ',' << stamp_ns(sample.expires_at) << ',' << sample.front_feedback_ready
            << ',' << sample.front_speed_valid[0] << ',' << sample.front_speed_valid[1]
            << ',' << sample.rear_speed_valid[0] << ',' << sample.rear_speed_valid[1]
            << ',' << sample.chassis_state_valid;
      for (const auto value : sample.requested_drive) {
        state << ',' << value;
      }
      for (const auto value : sample.motor_speed_rad_s) {
        state << ',' << value;
      }
      for (const auto value : sample.motor_torque_nm) {
        state << ',' << value;
      }
      for (const auto value : sample.rear_speed_rad_s) {
        state << ',' << value;
      }
      const auto & p = sample.chassis_pose.position;
      const auto & q = sample.chassis_pose.orientation;
      const auto & v = sample.chassis_twist.linear;
      const auto & w = sample.chassis_twist.angular;
      state << ',' << p.x << ',' << p.y << ',' << p.z
            << ',' << q.x << ',' << q.y << ',' << q.z << ',' << q.w
            << ',' << v.x << ',' << v.y << ',' << v.z
            << ',' << w.x << ',' << w.y << ',' << w.z << '\n';
    }
  }

private:
  static rclcpp::Node::SharedPtr create_node(const rclcpp::Context::SharedPtr & context)
  {
    context->init(0, nullptr);
    return std::make_shared<rclcpp::Node>(
      "drive_physics_test", rclcpp::NodeOptions().context(context));
  }

  static rclcpp::ExecutorOptions executor_options(const rclcpp::Context::SharedPtr & context)
  {
    rclcpp::ExecutorOptions options;
    options.context = context;
    return options;
  }

  void add_hook(int priority, PreHook::Callback callback)
  {
    if (!fixture_.Server()->AddSystem(
        std::make_shared<PreHook>(priority, std::move(callback))).value_or(false))
    {
      throw std::runtime_error("cannot install ordered Gazebo observer");
    }
  }

  void configure(gz::sim::Entity world, EntityComponentManager & ecm)
  {
    const auto entity = gz::sim::World(world).ModelByName(ecm, "my_robot");
    const gz::sim::Model model(entity);
    chassis_ = model.CanonicalLink(ecm);
    constexpr std::array<const char *, 4> names{
      "left_front_sprocket_joint", "right_front_sprocket_joint",
      "left_rear_roller_joint", "right_rear_roller_joint"};
    for (std::size_t i = 0; i < names.size(); ++i) {
      joints_[i] = model.JointByName(ecm, names[i]);
      gz::sim::Joint(joints_[i]).EnableVelocityCheck(ecm);
    }
    if (chassis_ == gz::sim::kNullEntity ||
      std::find(joints_.begin(), joints_.end(), gz::sim::kNullEntity) != joints_.end())
    {
      failure_ = "acceptance world does not have the canonical link and four drive joints";
      return;
    }
    gz::sim::Link(chassis_).EnableVelocityChecks(ecm);
  }

  void observe_effort(EntityComponentManager & ecm)
  {
    if (saved_velocity_) {
      auto * velocity = ecm.Component<JointVelocity>(joints_[0]);
      if (velocity) {
        velocity->Data() = std::move(*saved_velocity_);
      }
      saved_velocity_.reset();
    }
    for (std::size_t side = 0; side < 2; ++side) {
      auto * front = ecm.Component<JointForceCmd>(joints_[side]);
      auto * rear = ecm.Component<JointForceCmd>(joints_[2 + side]);
      if (config_.disable_effort && front) {
        front->Data() = {0.0};
      }
      efforts_[side] = front && !front->Data().empty() ? front->Data().front() : 0.0;
      rear_effort_[side] = rear && !rear->Data().empty();
    }
  }

  void observe(const UpdateInfo & info, const EntityComponentManager & ecm)
  {
    if (info.paused || failure_) {
      return;
    }
    const gz::sim::Link chassis(chassis_);
    const auto pose = chassis.WorldPose(ecm);
    const auto linear = chassis.WorldLinearVelocity(ecm);
    const auto angular = chassis.WorldAngularVelocity(ecm);
    std::array<double, 4> speeds;
    for (std::size_t i = 0; i < speeds.size(); ++i) {
      const auto value = gz::sim::Joint(joints_[i]).Velocity(ecm);
      if (!value || value->size() != 1 || !std::isfinite(value->front())) {
        failure_ = "required shaft measurement is missing or invalid after physics";
        return;
      }
      speeds[i] = value->front();
    }
    if (!pose || !pose->IsFinite() || !linear || !linear->IsFinite() || !angular ||
      !angular->IsFinite())
    {
      failure_ = "canonical chassis observation unavailable after physics";
      return;
    }
    const auto stamp = stamp_ns(info);
    if (!trace_.physics.empty() && stamp != trace_.physics.back().stamp + config_.step_ns) {
      if (!allow_rewind_ || stamp >= trace_.physics.back().stamp) {
        failure_ = "missed or noncontiguous Gazebo physics sample";
        return;
      }
      trace_.physics.clear();
      allow_rewind_ = false;
      // Gazebo's reset frame has no normal PreUpdate callbacks. Read the
      // command components after the system's reset callback on this frame.
      for (std::size_t side = 0; side < efforts_.size(); ++side) {
        const auto * force = ecm.Component<JointForceCmd>(joints_[side]);
        efforts_[side] = force && !force->Data().empty() ? force->Data().front() : 0.0;
      }
    }
    trace_.physics.push_back({stamp, speeds, efforts_, rear_effort_, *pose, *linear, *angular});
  }

  WorldCase config_;
  rclcpp::Context::SharedPtr context_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Publisher<Command>::SharedPtr publisher_;
  rclcpp::Subscription<State>::SharedPtr subscriber_;
  Capture trace_;
  std::optional<std::string> failure_;
  std::optional<FeedbackFault> feedback_fault_;
  bool allow_rewind_{false};
  std::optional<std::vector<double>> saved_velocity_;
  gz::sim::Entity chassis_ = gz::sim::kNullEntity;
  std::array<gz::sim::Entity, 4> joints_{};
  std::array<double, 2> efforts_{};
  std::array<bool, 2> rear_effort_{};
  gz::sim::TestFixture fixture_;
};
}  // namespace track_test

#endif  // ROBOT_DRIVE_TEST__DRIVE_PHYSICS_FIXTURE_HPP_
