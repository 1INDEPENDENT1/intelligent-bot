#include "robot_drive/drive_policy.hpp"
#include "robot_drive/motor_model.hpp"
#include "drive_physics_fixture.hpp"

#include <gtest/gtest.h>

#include <gz/sim/Joint.hh>
#include <gz/sim/TestFixture.hh>
#include <gz/sim/World.hh>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <numeric>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace
{
using Nanoseconds = std::chrono::nanoseconds;
using gz::sim::EntityComponentManager;
using gz::sim::UpdateInfo;

constexpr double kBenchStep = 0.001;
constexpr double kShaftInertia = 0.001;
constexpr double kRpmPerRad = 60.0 / (2.0 * 3.14159265358979323846);
constexpr int kWindowSteps = 2000;  // 60/30 s sampled at the 1 ms fixture step.
constexpr double kRpmHalfDigit = 0.5;  // The catalog rounds to whole rpm.

struct BenchReference
{
  int voltage;
  double no_load_rpm;
  double rated_rpm;
  double rated_nm;
  double limit_nm;
};

struct BenchSample
{
  std::int64_t stamp;
  double rpm;
  double effort;
  double load;
};

int settling_steps(const BenchReference & reference, double load)
{
  const auto slope = reference.rated_nm * kRpmPerRad /
    (reference.no_load_rpm - reference.rated_rpm);
  // A bounded-torque start, followed by a first-order decay to half the
  // catalog tolerance. Round up so both measurement windows are post-settle.
  const auto capped_speed = std::max(
    0.0, reference.no_load_rpm / kRpmPerRad - reference.limit_nm / slope);
  const auto capped_seconds = kShaftInertia * capped_speed / (reference.limit_nm - load);
  const auto linear_seconds = kShaftInertia / slope *
    std::log(reference.no_load_rpm / (kRpmHalfDigit / 2.0));
  return static_cast<int>(std::ceil((capped_seconds + linear_seconds) / kBenchStep));
}

std::vector<BenchSample> run_bench(const BenchReference & reference, int sign, double load)
{
  gz::sim::ServerConfig config;
  config.SetSdfFile(ROBOT_DRIVE_BENCH_WORLD);
  config.SetUpdateRate(100000.0);
  gz::sim::TestFixture fixture(config);
  auto joint = gz::sim::Joint(gz::sim::kNullEntity);
  const auto profile = robot_drive::motor_profile(reference.voltage);
  double effort = 0.0;
  bool valid = true;
  std::vector<BenchSample> samples;

  fixture.OnConfigure([&](auto entity, const auto &, auto & ecm, auto &) {
    const auto model = gz::sim::World(entity).ModelByName(ecm, "shaft_fixture");
    joint = gz::sim::Joint(gz::sim::Model(model).JointByName(ecm, "shaft"));
    joint.EnableVelocityCheck(ecm);
    valid = joint.Valid(ecm);
  }).OnPreUpdate([&](const UpdateInfo & info, EntityComponentManager & ecm) {
    if (valid && !info.paused) {
      const auto speed = samples.empty() ? 0.0 : samples.back().rpm / kRpmPerRad;
      effort = robot_drive::motor_torque(profile, sign, speed);
      joint.SetForce(ecm, {effort - sign * load});
    }
  }).OnPostUpdate([&](const UpdateInfo & info, const EntityComponentManager & ecm) {
    if (info.paused || !valid) {
      return;
    }
    const auto velocity = joint.Velocity(ecm);
    if (!velocity || velocity->size() != 1 || !std::isfinite(velocity->front())) {
      valid = false;
      return;
    }
    samples.push_back({
      std::chrono::duration_cast<Nanoseconds>(info.simTime).count(),
      velocity->front() * kRpmPerRad, effort, sign * load
    });
  }).Finalize();

  const auto steps = settling_steps(reference, load) + 2 * kWindowSteps;
  if (!fixture.Server()->Run(true, steps, false) || !valid ||
    samples.size() != static_cast<std::size_t>(steps))
  {
    throw std::runtime_error("motor bench could not observe every active step");
  }
  for (std::size_t i = 1; i < samples.size(); ++i) {
    if (samples[i].stamp - samples[i - 1].stamp != 1000000) {
      throw std::runtime_error("motor bench samples are not contiguous");
    }
  }
  return samples;
}

double mean_rpm(const std::vector<BenchSample> & samples, int windows_from_end)
{
  const auto end = samples.end() - windows_from_end * kWindowSteps;
  return std::accumulate(
    end - kWindowSteps, end, 0.0,
    [](double sum, const BenchSample & sample) {return sum + sample.rpm;}
  ) / kWindowSteps;
}

class MotorBench : public testing::TestWithParam<BenchReference> {};

TEST_P(MotorBench, CatalogSpeedsAndIntermediateLoadInEachDirection)
{
  const auto reference = GetParam();
  for (int sign : {1, -1}) {
    SCOPED_TRACE(sign);
    const auto free = run_bench(reference, sign, 0.0);
    const auto intermediate = run_bench(reference, sign, reference.rated_nm / 2);
    const auto rated = run_bench(reference, sign, reference.rated_nm);
    const auto free_rpm = sign * mean_rpm(free, 0);
    const auto mid_rpm = sign * mean_rpm(intermediate, 0);
    const auto rated_rpm = sign * mean_rpm(rated, 0);

    EXPECT_NEAR(free_rpm, reference.no_load_rpm, kRpmHalfDigit);
    EXPECT_NEAR(rated_rpm, reference.rated_rpm, kRpmHalfDigit);
    EXPECT_GT(free_rpm, mid_rpm);
    EXPECT_GT(mid_rpm, rated_rpm);
    for (const auto * samples : {&free, &intermediate, &rated}) {
      EXPECT_NEAR(mean_rpm(*samples, 0), mean_rpm(*samples, 1), 2 * kRpmHalfDigit);
      for (const auto & sample : *samples) {
        EXPECT_LE(sign * sample.rpm, reference.no_load_rpm + kRpmHalfDigit);
      }
    }
    std::ostringstream result;
    result << "no_load_rpm=" << free_rpm << " intermediate_rpm=" << mid_rpm
           << " rated_rpm=" << rated_rpm << " rated_load_nm=" << rated.back().load
           << " rated_motor_nm=" << rated.back().effort << " step_s=" << kBenchStep;
    RecordProperty(sign > 0 ? "forward" : "reverse", result.str());
  }
}

INSTANTIATE_TEST_SUITE_P(
  RatedProfiles, MotorBench,
  testing::Values(
    BenchReference{3, 52.0, 30.0, 0.04903325, 0.10787315},
    BenchReference{6, 105.0, 60.0, 0.09806650, 0.21574630}),
  [](const testing::TestParamInfo<BenchReference> & info) {
    return "V" + std::to_string(info.param.voltage);
  });
}  // namespace

namespace
{
using namespace track_test;

struct Bounds
{
  double distance = kRoundoff;
  double yaw = kRoundoff;
  double linear = kRoundoff;
  double angular = kRoundoff;
  double shaft = kRoundoff;
};

double projected_travel(const PhysicsSample & origin, const PhysicsSample & result)
{
  const auto heading = origin.pose.Rot().RotateVector(gz::math::Vector3d::UnitX);
  const auto delta = result.pose.Pos() - origin.pose.Pos();
  return delta.X() * heading.X() + delta.Y() * heading.Y();
}

double yaw_difference(double first, double last)
{
  const double delta = last - first;
  return std::atan2(std::sin(delta), std::cos(delta));
}

double signed_yaw(
  const DriveFixture & fixture, const PhysicsSample & start, const PhysicsSample & end)
{
  const auto & trace = fixture.data().physics;
  double prior = start.pose.Rot().Yaw();
  double accumulated = 0.0;
  for (const auto & sample : trace) {
    if (sample.stamp > start.stamp && sample.stamp <= end.stamp) {
      const auto yaw = sample.pose.Rot().Yaw();
      accumulated += yaw_difference(prior, yaw);
      prior = yaw;
    }
  }
  return accumulated;
}

Bounds observed_bounds(const DriveFixture & fixture, std::int64_t start)
{
  Bounds bound;
  const auto & origin = fixture.at(start);
  auto previous = &origin;
  for (const auto & sample : fixture.data().physics) {
    if (sample.stamp < start) {
      continue;
    }
    const auto delta = sample.pose.Pos() - origin.pose.Pos();
    bound.distance = std::max(bound.distance, std::hypot(delta.X(), delta.Y()));
    bound.yaw = std::max(
      bound.yaw, std::abs(yaw_difference(origin.pose.Rot().Yaw(), sample.pose.Rot().Yaw())));
    // Estimate actual planar travel rates from the consecutive poses.
    // Raw contact-solver twist remains available in the evidence trace.
    if (sample.stamp > previous->stamp) {
      const auto step = Nanoseconds(sample.stamp - previous->stamp);
      const auto dt = std::chrono::duration<double>(step).count();
      const auto motion = sample.pose.Pos() - previous->pose.Pos();
      bound.linear = std::max(bound.linear, std::hypot(motion.X(), motion.Y()) / dt);
      bound.angular = std::max(bound.angular, std::abs(yaw_difference(
        previous->pose.Rot().Yaw(), sample.pose.Rot().Yaw())) / dt);
    }
    previous = &sample;
    for (double speed : sample.speed) {
      bound.shaft = std::max(bound.shaft, std::abs(speed));
    }
  }
  return bound;
}

Bounds neutral_reference(int voltage)
{
  static std::array<std::optional<Bounds>, 2> cached;
  auto & saved = cached[voltage == 3 ? 0 : 1];
  if (saved) {
    return *saved;
  }
  Bounds result;
  for (const auto step : {kStepNs, kStepNs / 2}) {
    DriveFixture fixture({voltage, step});
    fixture.discover();
    fixture.advance_time(kObservationNs);
    const auto start = fixture.last().stamp;
    fixture.advance_time(kObservationNs);
    const Bounds bound = observed_bounds(fixture, start);
    result = {
      std::max(result.distance, bound.distance), std::max(result.yaw, bound.yaw),
      std::max(result.linear, bound.linear), std::max(result.angular, bound.angular),
      std::max(result.shaft, bound.shaft)};
    fixture.write_trace("neutral_v" + std::to_string(voltage) + "_" + std::to_string(step));
  }
  saved = result;
  return result;
}

void settle_at_start(DriveFixture & fixture)
{
  fixture.discover();
  fixture.advance_time(kObservationNs);
}

std::array<double, 2> mean_speed(const DriveFixture & fixture)
{
  std::array<double, 2> sum{};
  std::size_t count = 0;
  const auto origin = fixture.last().stamp - kObservationNs;
  for (const auto & sample : fixture.data().physics) {
    if (sample.stamp > origin) {
      ++count;
      sum[0] += sample.speed[0];
      sum[1] += sample.speed[1];
    }
  }
  if (count == 0) {
    throw std::runtime_error("steady observation window is empty");
  }
  return {sum[0] / count, sum[1] / count};
}

struct Maneuver
{
  int voltage;
  std::uint8_t command;
  int left;
  int right;
  std::string name;
};

class Maneuvers : public testing::TestWithParam<Maneuver> {};

TEST_P(Maneuvers, MovesShaftsAndChassisInRequestedDirection)
{
  const auto request = GetParam();
  const auto neutral = neutral_reference(request.voltage);
  DriveFixture fixture({request.voltage});
  settle_at_start(fixture);
  const auto origin = fixture.last();

  fixture.hold(request.command, 0.5, kObservationNs);
  const auto end = fixture.last();
  fixture.write_trace(request.name);

  EXPECT_GT(request.left * end.speed[0], neutral.shaft);
  EXPECT_GT(request.right * end.speed[1], neutral.shaft);
  if (request.left == request.right) {
    EXPECT_GT(request.left * projected_travel(origin, end), neutral.distance);
  } else {
    EXPECT_GT(request.right * signed_yaw(fixture, origin, end), neutral.yaw);
  }
}

INSTANTIATE_TEST_SUITE_P(
  BothVoltages, Maneuvers,
  testing::Values(
    Maneuver{3, Command::FORWARD, 1, 1, "V3Forward"},
    Maneuver{3, Command::REVERSE, -1, -1, "V3Reverse"},
    Maneuver{3, Command::LEFT, -1, 1, "V3Left"},
    Maneuver{3, Command::RIGHT, 1, -1, "V3Right"},
    Maneuver{6, Command::FORWARD, 1, 1, "V6Forward"},
    Maneuver{6, Command::REVERSE, -1, -1, "V6Reverse"},
    Maneuver{6, Command::LEFT, -1, 1, "V6Left"},
    Maneuver{6, Command::RIGHT, 1, -1, "V6Right"}),
  [](const testing::TestParamInfo<Maneuver> & info) {return info.param.name;});

TEST(DrivePhysics, ReversesActualTrackTravelInBothOrders)
{
  const auto neutral = neutral_reference(6);
  for (const int first_sign : {1, -1}) {
    SCOPED_TRACE(first_sign);
    DriveFixture fixture({6});
    settle_at_start(fixture);
    const auto first = first_sign > 0 ? Command::FORWARD : Command::REVERSE;
    const auto second = first_sign > 0 ? Command::REVERSE : Command::FORWARD;
    fixture.hold(first, 0.5, kObservationNs);
    ASSERT_GT(first_sign * fixture.last().speed[0], neutral.shaft);
    ASSERT_GT(first_sign * fixture.last().speed[1], neutral.shaft);

    fixture.hold(second, 0.5, kObservationNs);
    const auto reversed = fixture.last();
    ASSERT_LT(first_sign * reversed.speed[0], -neutral.shaft);
    ASSERT_LT(first_sign * reversed.speed[1], -neutral.shaft);
    fixture.hold(second, 0.5, kObservationNs);

    EXPECT_GT(-first_sign * projected_travel(reversed, fixture.last()), neutral.distance);
    fixture.write_trace(first_sign > 0 ? "reverse_after_forward" : "forward_after_reverse");
  }
}

struct MeanRun
{
  std::array<double, 2> speed;
};

void expect_stand_requests_and_rated_effort(const DriveFixture & fixture, double drive)
{
  // The documented 6 V rated torque is 1.0 kgf cm per motor.
  constexpr double rated_nm = 0.0980665;
  const auto lower = fixture.last().stamp - kObservationNs;
  std::size_t associations = 0;
  for (const auto & state : fixture.data().state) {
    const auto stamp = stamp_ns(state.header.stamp);
    if (stamp <= lower || !state.front_feedback_ready) {
      continue;
    }
    const auto & physics = fixture.at(stamp);
    ++associations;
    EXPECT_EQ(state.requested_drive, (std::array<double, 2>{drive, drive}));
    for (double effort : state.motor_torque_nm) {
      EXPECT_GT(effort, 0.0);
      EXPECT_LE(effort, rated_nm);
    }
    EXPECT_DOUBLE_EQ(state.motor_torque_nm[0] + state.motor_torque_nm[1], physics.effort[0]);
    EXPECT_DOUBLE_EQ(state.motor_torque_nm[2] + state.motor_torque_nm[3], physics.effort[1]);
  }
  EXPECT_GT(associations, 0u);
}

MeanRun steady_run(WorldCase config, double drive, const std::string & name)
{
  DriveFixture fixture(config);
  settle_at_start(fixture);
  fixture.hold(Command::FORWARD, drive, 2 * kObservationNs);
  fixture.write_trace(name);
  if (config.on_stand) {
    expect_stand_requests_and_rated_effort(fixture, drive);
  }
  return {mean_speed(fixture)};
}

TEST(DrivePhysics, HigherDriveProducesHigherShaftSpeed)
{
  const auto low = steady_run({6}, 0.25, "matched_low_drive");
  const auto high = steady_run({6}, 0.75, "matched_high_drive");
  const auto half_low = steady_run({6, kStepNs / 2}, 0.25, "matched_low_drive_half_step");
  const auto half_high = steady_run({6, kStepNs / 2}, 0.75, "matched_high_drive_half_step");

  for (std::size_t side = 0; side < 2; ++side) {
    const auto uncertainty = kRoundoff + std::abs(high.speed[side] - half_high.speed[side]) +
      std::abs(low.speed[side] - half_low.speed[side]);
    EXPECT_GT(high.speed[side] - low.speed[side], uncertainty);
  }
}

TEST(DrivePhysics, DisablingAppliedEffortMakesMotionPredicateFail)
{
  const auto neutral = neutral_reference(6);
  DriveFixture fixture({6, kStepNs, -1, true});
  settle_at_start(fixture);
  const auto origin = fixture.last();

  fixture.hold(Command::FORWARD, 0.5, kObservationNs);
  fixture.write_trace("disabled_front_effort");

  ASSERT_FALSE(fixture.data().state.empty());
  EXPECT_EQ(fixture.data().state.back().state_reason, State::ACTIVE);
  EXPECT_EQ(fixture.last().effort, (std::array<double, 2>{0.0, 0.0}));
  EXPECT_LE(std::abs(projected_travel(origin, fixture.last())), neutral.distance);
  EXPECT_LE(std::abs(fixture.last().speed[0]), neutral.shaft);
  EXPECT_LE(std::abs(fixture.last().speed[1]), neutral.shaft);
}
}  // namespace

namespace
{
constexpr std::array<double, 2> kNoEffort{0.0, 0.0};

void advance_to(DriveFixture & fixture, std::int64_t target)
{
  const auto remaining = target - fixture.last().stamp;
  if (remaining > 0) {
    fixture.advance_time(remaining);
  }
}

bool at_rest(const DriveFixture & fixture, const Bounds & stationary)
{
  const auto observed = observed_bounds(fixture, fixture.last().stamp - kObservationNs);
  return observed.distance <= stationary.distance && observed.yaw <= stationary.yaw &&
         observed.linear <= stationary.linear && observed.angular <= stationary.angular &&
         observed.shaft <= stationary.shaft;
}

void expect_settled(DriveFixture & fixture, const Bounds & stationary)
{
  // Exercise passive coast over at most six complete observation windows.
  // The maximum rigid-body inertia reflected through a 25 mm radius, divided
  // by four 0.002 N m s/rad bearings, is well under one window's duration.
  for (int window = 0; window < 6; ++window) {
    fixture.advance_time(kObservationNs);
    if (at_rest(fixture, stationary)) {
      return;
    }
  }
  const auto measured = observed_bounds(fixture, fixture.last().stamp - kObservationNs);
  ADD_FAILURE() << "coast exceeded stationary window: position " << measured.distance << " / " <<
    stationary.distance << ", yaw " << measured.yaw << " / " << stationary.yaw <<
    ", linear " << measured.linear << " / " << stationary.linear <<
    ", angular " << measured.angular << " / " << stationary.angular <<
    ", shaft " << measured.shaft << " / " << stationary.shaft;
}

TEST(DrivePhysics, StartsUnpoweredAndBothStopCommandsCutEffortThenSettle)
{
  const auto stationary = neutral_reference(6);
  for (const auto direction : {Command::STOP, Command::FORWARD}) {
    SCOPED_TRACE(direction);
    DriveFixture fixture({6});
    settle_at_start(fixture);
    EXPECT_EQ(fixture.last().effort, kNoEffort);
    fixture.hold(Command::FORWARD, 0.5, kObservationNs);
    ASSERT_GT(fixture.last().speed[0], stationary.shaft);

    const auto stopped = fixture.command(direction, 0.0);
    const auto cutoff = stamp_ns(stopped.accepted_at);
    EXPECT_GT(fixture.at(cutoff - kStepNs).effort[0], 0.0);
    EXPECT_EQ(fixture.at(cutoff).effort, kNoEffort);
    EXPECT_EQ(stopped.state_reason, direction == Command::STOP ?
      State::EXPLICIT_STOP : State::ZERO_DRIVE);
    expect_settled(fixture, stationary);

    const auto recovered = fixture.command(Command::FORWARD, 0.5);
    EXPECT_GT(fixture.at(stamp_ns(recovered.accepted_at)).effort[0], 0.0);
    fixture.write_trace(direction == Command::STOP ? "explicit_stop_coast" : "zero_drive_coast");
  }
}

TEST(DrivePhysics, RenewalSurvivesOldDeadlineAndInvalidCommandDoesNotExtendIt)
{
  const auto stationary = neutral_reference(6);
  DriveFixture fixture({6});
  settle_at_start(fixture);
  const auto initial = fixture.command(Command::FORWARD, 0.5);
  fixture.advance_time(kExpiryNs / 2);
  const auto renewed = fixture.command(Command::FORWARD, 0.5);
  const auto old_deadline = stamp_ns(initial.expires_at);
  const auto deadline = stamp_ns(renewed.expires_at);

  advance_to(fixture, old_deadline);
  EXPECT_GT(fixture.at(old_deadline).effort[0], 0.0);
  fixture.send(99, 0.5);
  const auto rejected = fixture.state_after([&](const State & state) {
    return state.rejected_count > renewed.rejected_count;
  });
  EXPECT_EQ(rejected.last_rejection, State::INVALID_DIRECTION);
  EXPECT_EQ(rejected.accepted_count, renewed.accepted_count);
  EXPECT_EQ(stamp_ns(rejected.expires_at), deadline);

  advance_to(fixture, deadline);
  EXPECT_GT(fixture.at(deadline - kStepNs).effort[0], 0.0);
  EXPECT_EQ(fixture.at(deadline).effort, kNoEffort);
  const auto expired = fixture.state_after([deadline](const State & state) {
    return stamp_ns(state.header.stamp) >= deadline && state.state_reason == State::EXPIRED;
  });
  EXPECT_FALSE(expired.deadline_active);
  expect_settled(fixture, stationary);
  const auto recovered = fixture.command(Command::FORWARD, 0.5);
  EXPECT_GT(fixture.at(stamp_ns(recovered.accepted_at)).effort[1], 0.0);
  fixture.write_trace("renew_invalid_expiry_recover");
}

TEST(DrivePhysics, PausedTicksDoNotAgeAnActiveCommand)
{
  DriveFixture fixture({6});
  settle_at_start(fixture);
  const auto accepted = fixture.command(Command::FORWARD, 0.5);
  const auto before = fixture.last().stamp;
  fixture.advance_steps(kExpiryNs / kStepNs + 1, true);

  EXPECT_EQ(fixture.last().stamp, before);
  fixture.advance_steps(1);
  EXPECT_EQ(fixture.last().stamp, before + kStepNs);
  EXPECT_GT(fixture.last().effort[0], 0.0);
  EXPECT_LT(fixture.last().stamp, stamp_ns(accepted.expires_at));
  fixture.write_trace("paused_clock");
}

void expect_resumed_effort(DriveFixture & fixture, const State & accepted)
{
  const auto receipt = stamp_ns(accepted.accepted_at);
  fixture.advance_time(kExpiryNs / 2);
  const auto & physics = fixture.data().physics;
  EXPECT_TRUE(std::any_of(physics.begin(), physics.end(), [receipt](const auto & sample) {
    return sample.stamp >= receipt && sample.effort[0] > 0.0 && sample.effort[1] > 0.0;
  }));
}

TEST(DrivePhysics, ResetWhileMovingClearsQueuedCommandAndStartsNewEpoch)
{
  DriveFixture fixture({6});
  settle_at_start(fixture);
  const auto active = fixture.command(Command::FORWARD, 0.5);
  fixture.advance_time(kExpiryNs / 2);
  ASSERT_GT(fixture.last().effort[0], 0.0);
  fixture.write_trace("before_clock_reset");

  fixture.send(Command::FORWARD, 1.0);
  fixture.reset_simulation_clock();
  const auto reset = fixture.state_after([&](const State & state) {
    return state.epoch > active.epoch && state.state_reason == State::RESET;
  });
  fixture.write_trace("clock_reset_transition");
  EXPECT_EQ(reset.accepted_count, 0u);
  EXPECT_EQ(fixture.at(stamp_ns(reset.header.stamp)).effort, kNoEffort);
  fixture.advance_time(kExpiryNs / 2);
  EXPECT_EQ(fixture.last().effort, kNoEffort);
  const auto recovered = fixture.command(Command::FORWARD, 0.5);
  expect_resumed_effort(fixture, recovered);
  fixture.write_trace("after_clock_reset");
}

TEST(DrivePhysics, UnsupportedGazeboClockIsUnpoweredUntilReset)
{
  // Gazebo resets simulation time to the configured start. Start half a
  // second inside the wire range so a reset can actually restore the clock.
  DriveFixture fixture({6, kStepNs, -1, false, 2147483647.5});
  fixture.discover();
  fixture.advance_time(kStepNs);
  const auto active = fixture.command(Command::FORWARD, 1.0);
  fixture.advance_time(3 * kExpiryNs);
  ASSERT_GT(fixture.last().stamp, robot_drive::kMaxStampNs);
  EXPECT_EQ(fixture.last().effort, kNoEffort);
  const auto last_valid_step = active.step +
    (robot_drive::kMaxStampNs - stamp_ns(active.header.stamp)) / kStepNs;
  fixture.send(Command::FORWARD, 0.75);
  fixture.advance_time(kExpiryNs / 2);
  EXPECT_EQ(fixture.last().effort, kNoEffort);
  ASSERT_FALSE(fixture.data().state.empty());
  EXPECT_LE(stamp_ns(fixture.data().state.back().header.stamp), robot_drive::kMaxStampNs);
  EXPECT_LE(fixture.data().state.back().step, last_valid_step);
  fixture.write_trace("clock_outside_wire_range");

  fixture.reset_simulation_clock();
  const auto reset = fixture.state_after([&](const State & state) {
    return state.epoch > active.epoch && state.state_reason == State::RESET;
  });
  EXPECT_FALSE(reset.deadline_active);
  EXPECT_EQ(reset.accepted_count, 0u);
  EXPECT_EQ(fixture.at(stamp_ns(reset.header.stamp)).effort, kNoEffort);
  const auto fresh = fixture.command(Command::FORWARD, 0.5);
  expect_resumed_effort(fixture, fresh);
  fixture.write_trace("clock_returns_to_wire_range");
}

TEST(DrivePhysics, FeedbackInterruptionInhibitsBothTracksAndRespectsExpiry)
{
  for (const bool cross_expiry : {false, true}) {
    SCOPED_TRACE(cross_expiry);
    DriveFixture fixture({6});
    settle_at_start(fixture);
    const auto active = fixture.command(Command::FORWARD, 0.5);
    const auto deadline = stamp_ns(active.expires_at);
    const auto first_loss = fixture.last().stamp + kStepNs;

    fixture.feedback_fault(cross_expiry ? FeedbackFault::nonfinite : FeedbackFault::missing);
    fixture.advance_steps(1);
    EXPECT_EQ(fixture.at(first_loss).effort, kNoEffort);
    const auto inhibited = fixture.state_after([&](const State & state) {
      return stamp_ns(state.header.stamp) >= first_loss && !state.front_feedback_ready;
    });
    EXPECT_EQ(inhibited.accepted_count, active.accepted_count);
    EXPECT_EQ(stamp_ns(inhibited.expires_at), deadline);
    // The test restores the physical input before integration. Readiness
    // describes the input to drive, while the actual post-step sample is valid.
    EXPECT_TRUE(inhibited.front_speed_valid[0]);
    if (cross_expiry) {
      advance_to(fixture, deadline);
      EXPECT_EQ(fixture.at(deadline).effort, kNoEffort);
    }

    fixture.feedback_fault(std::nullopt);
    fixture.advance_steps(1);
    const auto restore_stamp = fixture.last().stamp;
    const auto resumed = fixture.state_after([restore_stamp](const State & state) {
      return stamp_ns(state.header.stamp) >= restore_stamp && state.front_feedback_ready;
    });
    if (cross_expiry) {
      EXPECT_EQ(resumed.state_reason, State::EXPIRED);
      EXPECT_EQ(fixture.last().effort, kNoEffort);
      const auto fresh = fixture.command(Command::FORWARD, 0.5);
      EXPECT_GT(fixture.at(stamp_ns(fresh.accepted_at)).effort[0], 0.0);
    } else {
      EXPECT_EQ(resumed.state_reason, State::ACTIVE);
      EXPECT_GT(fixture.last().effort[0], 0.0);
      EXPECT_GT(fixture.last().effort[1], 0.0);
    }
    fixture.write_trace(cross_expiry ? "feedback_loss_across_expiry" : "feedback_loss_then_resume");
  }
}
}  // namespace

namespace
{
void expect_paired_physics(DriveFixture & fixture, double no_load_rpm)
{
  const auto & trace = fixture.data();
  std::size_t associations = 0;
  bool rear_rolling = false;
  bool both_fronts_powered = false;
  const auto lower = fixture.last().stamp - kObservationNs;
  const auto shaft_ceiling = (no_load_rpm + kRpmHalfDigit) / kRpmPerRad;
  for (const auto & physical : trace.physics) {
    for (std::size_t side = 0; side < 2; ++side) {
      if (physical.effort[side] > 0) {
        EXPECT_LE(std::abs(physical.speed[side]), shaft_ceiling) << physical.stamp;
      }
    }
  }
  for (const auto & state : trace.state) {
    const auto stamp = stamp_ns(state.header.stamp);
    if (stamp <= lower || !state.front_feedback_ready || !state.chassis_state_valid ||
      !state.front_speed_valid[0] || !state.front_speed_valid[1])
    {
      continue;
    }
    const auto & physics = fixture.at(stamp);
    ++associations;
    EXPECT_DOUBLE_EQ(state.chassis_pose.position.x, physics.pose.Pos().X());
    EXPECT_DOUBLE_EQ(state.chassis_pose.position.y, physics.pose.Pos().Y());
    EXPECT_DOUBLE_EQ(state.chassis_pose.orientation.w, physics.pose.Rot().W());
    for (std::size_t side = 0; side < 2; ++side) {
      const auto a = 2 * side;
      EXPECT_DOUBLE_EQ(state.motor_speed_rad_s[a], physics.speed[side]);
      EXPECT_DOUBLE_EQ(state.motor_speed_rad_s[a + 1], physics.speed[side]);
      EXPECT_DOUBLE_EQ(state.motor_torque_nm[a], state.motor_torque_nm[a + 1]);
      EXPECT_DOUBLE_EQ(
        state.motor_torque_nm[a] + state.motor_torque_nm[a + 1], physics.effort[side]);
      EXPECT_FALSE(physics.rear_commanded[side]);
    }
    rear_rolling |= physics.speed[2] > 0 && physics.speed[3] > 0;
    both_fronts_powered |= physics.effort[0] > 0 && physics.effort[1] > 0;
  }
  EXPECT_GT(associations, 0u);
  EXPECT_TRUE(rear_rolling);
  EXPECT_TRUE(both_fronts_powered);
}

TEST(DrivePhysics, EachPairUsesOneMeasuredShaftAndRearRollersRemainPassive)
{
  for (const int voltage : {3, 6}) {
    SCOPED_TRACE(voltage);
    DriveFixture fixture({voltage});
    settle_at_start(fixture);
    const auto origin = fixture.last();
    fixture.hold(Command::FORWARD, 1.0, kObservationNs);

    expect_paired_physics(fixture, voltage == 3 ? 52.0 : 105.0);
    EXPECT_GT(projected_travel(origin, fixture.last()), 0.0);
    fixture.write_trace("paired_dynamics_v" + std::to_string(voltage));
  }
}

WorldCase stand(std::int64_t step = kStepNs, int side = -1)
{
  WorldCase scenario{6};
  scenario.step_ns = step;
  scenario.loaded_side = side;
  scenario.on_stand = true;
  return scenario;
}

TEST(DrivePhysics, AddedPassiveResistanceSlowsEitherDrivenTrack)
{
  const auto matched = steady_run(stand(), 0.75, "stand_matched_resistance");
  const auto half_matched = steady_run(stand(kStepNs / 2), 0.75, "stand_matched_resistance_half_step");
  for (const int side : {0, 1}) {
    SCOPED_TRACE(side);
    const auto other = 1 - side;
    const auto loaded = steady_run(stand(kStepNs, side), 0.75,
      "stand_loaded_side_" + std::to_string(side));
    const auto half_loaded = steady_run(stand(kStepNs / 2, side), 0.75,
      "stand_loaded_side_half_step_" + std::to_string(side));
    const auto difference = loaded.speed[other] - loaded.speed[side];
    const auto half_difference = half_loaded.speed[other] - half_loaded.speed[side];
    const auto matched_bias = std::abs(matched.speed[side] - matched.speed[other]) +
      std::abs(half_matched.speed[side] - half_matched.speed[other]);
    const auto uncertainty = kRoundoff + std::abs(difference - half_difference) + matched_bias;
    EXPECT_GT(difference, uncertainty);
    EXPECT_GT(half_difference, uncertainty);
    EXPECT_GT(loaded.speed[side], 0.0);
  }
}
}  // namespace
