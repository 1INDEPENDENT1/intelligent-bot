#include "robot_drive/drive_policy.hpp"
#include "robot_drive/motor_model.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>

namespace
{
using robot_drive::DrivePolicy;
using robot_drive::kMaxStampNs;
using robot_drive::motor_profile;
using robot_drive::motor_torque;

constexpr std::int64_t kTimeout = 100;
constexpr std::array<double, 2> kZero{0.0, 0.0};

double radians_per_second(double rpm)
{
  return rpm * std::acos(-1.0) / 30.0;
}

TEST(DrivePolicyTest, StartupHasNoDriveOrDeadline)
{
  const DrivePolicy policy(kTimeout);
  EXPECT_EQ(policy.state().reason, 0);
  EXPECT_EQ(policy.state().direction, 0);
  EXPECT_EQ(policy.state().request, kZero);
  EXPECT_FALSE(policy.state().deadline.has_value());
}

TEST(DrivePolicyTest, MapsFourCommandsToSignedTrackRequests)
{
  const std::array<std::array<double, 2>, 4> expected{{
    {0.5, 0.5}, {-0.5, -0.5}, {-0.5, 0.5}, {0.5, -0.5}
  }};
  DrivePolicy policy(kTimeout);
  for (std::size_t index = 0; index < expected.size(); ++index) {
    const auto direction = static_cast<std::uint8_t>(index + 1);
    SCOPED_TRACE(direction);
    ASSERT_TRUE(policy.accept(direction, 0.5, 20));
    EXPECT_EQ(policy.state().request, expected[index]);
    EXPECT_EQ(policy.state().direction, direction);
  }
  EXPECT_EQ(policy.state().accepted_count, 4u);
}

TEST(DrivePolicyTest, StopsExplicitlyOrWhenMovementUsesZeroDrive)
{
  DrivePolicy policy(kTimeout);
  ASSERT_TRUE(policy.accept(1, 1.0, 5));
  ASSERT_TRUE(policy.accept(0, 0.0, 6));
  EXPECT_EQ(policy.state().reason, 2);
  EXPECT_EQ(policy.state().request, kZero);
  EXPECT_FALSE(policy.state().deadline.has_value());

  ASSERT_TRUE(policy.accept(1, 1.0, 7));
  ASSERT_TRUE(policy.accept(4, 0.0, 8));
  EXPECT_EQ(policy.state().reason, 3);
  EXPECT_EQ(policy.state().direction, 0);
  EXPECT_EQ(policy.state().request, kZero);
  EXPECT_FALSE(policy.state().deadline.has_value());
  EXPECT_EQ(policy.state().accepted_at, 8);
}

TEST(DrivePolicyTest, RenewalReplacesDeadlineAndExpiryRemovesDriveAtBoundary)
{
  DrivePolicy policy(kTimeout);
  ASSERT_TRUE(policy.accept(1, 1.0, 900));
  ASSERT_TRUE(policy.accept(2, 1.0, 980));
  policy.update(1000);
  EXPECT_EQ(policy.state().reason, 1);
  EXPECT_EQ(policy.state().deadline, 1080);
  EXPECT_EQ(policy.state().request, (std::array<double, 2>{-1.0, -1.0}));

  policy.update(1079);
  EXPECT_EQ(policy.state().reason, 1);
  policy.update(1080);
  EXPECT_EQ(policy.state().reason, 4);
  EXPECT_EQ(policy.state().request, kZero);
  EXPECT_FALSE(policy.state().deadline.has_value());
  EXPECT_EQ(policy.state().accepted_at, 980);

  ASSERT_TRUE(policy.accept(3, 0.5, 1081));
  EXPECT_EQ(policy.state().reason, 1);
  EXPECT_EQ(policy.state().deadline, 1181);
}

TEST(DrivePolicyTest, RenewalTakenOnTheDueUpdatePreservesActiveDrive)
{
  DrivePolicy policy(kTimeout);
  ASSERT_TRUE(policy.accept(1, 1.0, 200));
  ASSERT_TRUE(policy.accept(4, 0.5, 300));
  policy.update(300);
  EXPECT_EQ(policy.state().reason, 1);
  EXPECT_EQ(policy.state().deadline, 400);
  EXPECT_EQ(policy.state().request, (std::array<double, 2>{0.5, -0.5}));
}

TEST(DrivePolicyTest, RejectedInputsLeaveTheAcceptedRequestAndDeadlineIntact)
{
  DrivePolicy policy(kTimeout);
  const auto nan = std::numeric_limits<double>::quiet_NaN();
  const auto inf = std::numeric_limits<double>::infinity();
  ASSERT_TRUE(policy.accept(1, 1.0, 5));
  EXPECT_FALSE(policy.accept(255, nan, 6));
  EXPECT_EQ(policy.state().last_rejection, 1);
  for (const auto invalid : {-0.1, 1.1, nan, -inf, inf}) {
    EXPECT_FALSE(policy.accept(1, invalid, 6));
    EXPECT_EQ(policy.state().last_rejection, 2);
  }
  EXPECT_FALSE(policy.accept(0, 0.1, 6));
  EXPECT_EQ(policy.state().last_rejection, 2);
  EXPECT_EQ(policy.state().rejected_count, 7u);
  EXPECT_EQ(policy.state().accepted_count, 1u);
  EXPECT_EQ(policy.state().accepted_at, 5);
  EXPECT_EQ(policy.state().deadline, 105);
  EXPECT_EQ(policy.state().request, (std::array<double, 2>{1.0, 1.0}));

  ASSERT_TRUE(policy.accept(1, 0.5, 6));
  EXPECT_EQ(policy.state().rejected_count, 7u);
  EXPECT_EQ(policy.state().last_rejection, 2);
}

TEST(DrivePolicyTest, InvalidCommandAtExpiryDoesNotKeepDriveActive)
{
  DrivePolicy policy(kTimeout);
  ASSERT_TRUE(policy.accept(1, 1.0, 40));
  EXPECT_FALSE(policy.accept(255, 0.5, 140));
  policy.update(140);
  EXPECT_EQ(policy.state().reason, 4);
  EXPECT_EQ(policy.state().last_rejection, 1);
  EXPECT_EQ(policy.state().request, kZero);
}

TEST(DrivePolicyTest, WireDeadlineAtTheLimitIsAcceptedAndAnOverflowIsRejected)
{
  DrivePolicy policy(kTimeout);
  ASSERT_TRUE(policy.accept(1, 1.0, kMaxStampNs - kTimeout));
  EXPECT_EQ(policy.state().deadline, kMaxStampNs);
  EXPECT_FALSE(policy.accept(2, 1.0, kMaxStampNs - kTimeout + 1));
  EXPECT_EQ(policy.state().last_rejection, 3);
  EXPECT_EQ(policy.state().deadline, kMaxStampNs);
  EXPECT_EQ(policy.state().accepted_count, 1u);
  EXPECT_EQ(policy.state().direction, 1);
  policy.update(kMaxStampNs);
  EXPECT_EQ(policy.state().reason, 4);
  EXPECT_EQ(policy.state().request, kZero);
}

TEST(DrivePolicyTest, StopAtLatestRepresentableStampRequiresNoDeadline)
{
  DrivePolicy policy(kTimeout);
  ASSERT_TRUE(policy.accept(0, 0.0, kMaxStampNs));
  EXPECT_EQ(policy.state().reason, 2);
  EXPECT_EQ(policy.state().accepted_at, kMaxStampNs);
  EXPECT_FALSE(policy.state().deadline.has_value());
}

TEST(DrivePolicyTest, RepeatedTimestampDoesNotAdvanceExpiry)
{
  DrivePolicy policy(kTimeout);
  ASSERT_TRUE(policy.accept(1, 1.0, 1000));
  policy.update(1099);
  policy.update(1099);
  EXPECT_EQ(policy.state().deadline, 1100);
  EXPECT_EQ(policy.state().reason, 1);
}

TEST(DrivePolicyTest, ClockRewindOrExplicitResetClearsPreviousEpoch)
{
  DrivePolicy policy(kTimeout);
  ASSERT_TRUE(policy.accept(2, 1.0, 1000));
  EXPECT_FALSE(policy.accept(255, 0.0, 1001));
  policy.update(10);
  EXPECT_EQ(policy.state().reason, 5);
  EXPECT_EQ(policy.state().request, kZero);
  EXPECT_FALSE(policy.state().accepted_at.has_value());
  EXPECT_FALSE(policy.state().deadline.has_value());
  EXPECT_EQ(policy.state().accepted_count, 0u);
  EXPECT_EQ(policy.state().rejected_count, 0u);
  EXPECT_EQ(policy.state().last_rejection, 0);

  ASSERT_TRUE(policy.accept(1, 1.0, 11));
  policy.reset();
  EXPECT_EQ(policy.state().reason, 5);
  EXPECT_EQ(policy.state().request, kZero);
}

TEST(DrivePolicyTest, UnrepresentableClockDisarmsAndSuspendsAcceptance)
{
  DrivePolicy policy(kTimeout);
  ASSERT_TRUE(policy.accept(1, 1.0, 15));
  policy.update(kMaxStampNs + 1);
  EXPECT_EQ(policy.state().request, kZero);
  EXPECT_FALSE(policy.state().deadline.has_value());
  EXPECT_FALSE(policy.accept(1, 1.0, kMaxStampNs + 1));
  EXPECT_FALSE(policy.accept(0, 0.0, -1));
  EXPECT_EQ(policy.state().accepted_count, 0u);
  EXPECT_EQ(policy.state().rejected_count, 0u);
  policy.update(0);
  EXPECT_EQ(policy.state().reason, 5);
  EXPECT_EQ(policy.state().request, kZero);
  EXPECT_TRUE(policy.accept(1, 1.0, 1));
}

TEST(DrivePolicyTest, RejectsInvalidTimeoutConfiguration)
{
  EXPECT_THROW(DrivePolicy{0}, std::invalid_argument);
  EXPECT_THROW(DrivePolicy{-1}, std::invalid_argument);
  EXPECT_THROW(DrivePolicy{kMaxStampNs + 1}, std::invalid_argument);
  EXPECT_NO_THROW(DrivePolicy{kMaxStampNs});
}

struct Reference
{
  int voltage;
  double no_load_rpm;
  double rated_rpm;
  double rated_torque_nm;
  double brief_torque_nm;
};

constexpr Reference kReferences[] = {
  {3, 52.0, 30.0, 0.04903325, 0.10787315},
  {6, 105.0, 60.0, 0.0980665, 0.2157463},
};

TEST(MotorModelTest, MatchesTheNoLoadRatedAndIntermediateOperatingPoints)
{
  for (const auto & reference : kReferences) {
    SCOPED_TRACE(reference.voltage);
    const auto profile = motor_profile(reference.voltage);
    const auto no_load = radians_per_second(reference.no_load_rpm);
    const auto rated = radians_per_second(reference.rated_rpm);
    EXPECT_NEAR(profile.no_load_rad_s, no_load, 1e-14);
    EXPECT_NEAR(profile.rated_rad_s, rated, 1e-14);
    EXPECT_DOUBLE_EQ(profile.rated_torque_nm, reference.rated_torque_nm);
    EXPECT_DOUBLE_EQ(profile.brief_torque_nm, reference.brief_torque_nm);

    for (const double sign : {-1.0, 1.0}) {
      EXPECT_NEAR(motor_torque(profile, sign, sign * no_load), 0.0, 1e-14);
      EXPECT_NEAR(
        motor_torque(profile, sign, sign * rated), sign * reference.rated_torque_nm, 1e-14);
      EXPECT_NEAR(
        motor_torque(profile, sign, sign * (no_load + rated) / 2.0),
        sign * reference.rated_torque_nm / 2.0, 1e-14);
    }
  }
}

TEST(MotorModelTest, PropulsiveTorqueDropsToZeroAtTheSelectedSpeed)
{
  const auto profile = motor_profile(6);
  EXPECT_GT(motor_torque(profile, 0.5, radians_per_second(40)), 0.0);
  EXPECT_EQ(motor_torque(profile, 0.5, radians_per_second(53)), 0.0);
  EXPECT_GT(motor_torque(profile, 1.0, radians_per_second(53)), 0.0);
  EXPECT_EQ(motor_torque(profile, 0.0, radians_per_second(-25)), 0.0);
}

TEST(MotorModelTest, OppositeMotionProducesBoundedTorqueInTheRequestedDirection)
{
  for (const auto & reference : kReferences) {
    SCOPED_TRACE(reference.voltage);
    const auto profile = motor_profile(reference.voltage);
    EXPECT_DOUBLE_EQ(motor_torque(profile, 1.0, -100.0), reference.brief_torque_nm);
    EXPECT_DOUBLE_EQ(motor_torque(profile, -1.0, 100.0), -reference.brief_torque_nm);
  }
}

TEST(MotorModelTest, RejectsUnsupportedVoltageProfile)
{
  EXPECT_THROW(motor_profile(5), std::invalid_argument);
}
}  // namespace
