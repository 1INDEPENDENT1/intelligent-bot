#ifndef ROBOT_DRIVE__MOTOR_MODEL_HPP_
#define ROBOT_DRIVE__MOTOR_MODEL_HPP_

namespace robot_drive
{
struct MotorProfile
{
  double no_load_rad_s;
  double rated_rad_s;
  double rated_torque_nm;
  double brief_torque_nm;
};

MotorProfile motor_profile(int voltage);
double motor_torque(const MotorProfile & profile, double signed_drive, double shaft_rad_s);
}  // namespace robot_drive

#endif  // ROBOT_DRIVE__MOTOR_MODEL_HPP_
