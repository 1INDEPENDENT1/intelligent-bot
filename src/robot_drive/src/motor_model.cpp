#include "robot_drive/motor_model.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace robot_drive
{
namespace
{
constexpr double kRpmToRadPerSec = 3.14159265358979323846 / 30.0;
constexpr double kKgfCmToNewtonMetre = 0.0980665;
constexpr MotorProfile kProfile3V{
  52.0 * kRpmToRadPerSec, 30.0 * kRpmToRadPerSec,
  0.5 * kKgfCmToNewtonMetre, 1.1 * kKgfCmToNewtonMetre
};
constexpr MotorProfile kProfile6V{
  105.0 * kRpmToRadPerSec, 60.0 * kRpmToRadPerSec,
  1.0 * kKgfCmToNewtonMetre, 2.2 * kKgfCmToNewtonMetre
};

constexpr bool valid(const MotorProfile & profile)
{
  return profile.rated_rad_s > 0.0 && profile.no_load_rad_s > profile.rated_rad_s &&
         profile.rated_torque_nm > 0.0 && profile.brief_torque_nm > profile.rated_torque_nm;
}
static_assert(valid(kProfile3V) && valid(kProfile6V), "invalid tracked-drive motor profiles");
}  // namespace

MotorProfile motor_profile(int voltage)
{
  switch (voltage) {
    case 3: return kProfile3V;
    case 6: return kProfile6V;
    default: throw std::invalid_argument("drive motor voltage must be 3 or 6 V");
  }
}

double motor_torque(const MotorProfile & profile, double signed_drive, double shaft_rad_s)
{
  if (signed_drive == 0.0) {
    return 0.0;
  }
  const double direction = std::copysign(1.0, signed_drive);
  const double slope = profile.rated_torque_nm / (profile.no_load_rad_s - profile.rated_rad_s);
  const double speed_error =
    std::abs(signed_drive) * profile.no_load_rad_s - direction * shaft_rad_s;
  return direction * std::clamp(slope * speed_error, 0.0, profile.brief_torque_nm);
}
}  // namespace robot_drive
