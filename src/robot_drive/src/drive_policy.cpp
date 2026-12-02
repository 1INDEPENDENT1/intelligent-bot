#include "robot_drive/drive_policy.hpp"

#include <cmath>
#include <stdexcept>

namespace robot_drive
{
namespace
{
constexpr std::array<std::array<double, 2>, 5> kTrackSigns{{
  {0.0, 0.0},
  {1.0, 1.0},
  {-1.0, -1.0},
  {-1.0, 1.0},
  {1.0, -1.0},
}};
}  // namespace

DrivePolicy::DrivePolicy(std::int64_t timeout_ns) : timeout_ns_(timeout_ns)
{
  if (timeout_ns_ < 1 || timeout_ns_ > kMaxStampNs) {
    throw std::invalid_argument("drive timeout is outside the ROS time range");
  }
}

bool DrivePolicy::accept(std::uint8_t direction, double drive, std::int64_t stamp_ns)
{
  if (!observe_stamp(stamp_ns)) {
    return false;
  }
  if (direction >= kTrackSigns.size()) {
    return reject(Rejection::invalid_direction);
  }

  const bool explicit_stop = direction == static_cast<std::uint8_t>(Direction::stop);
  if (!std::isfinite(drive) || drive < 0.0 || drive > 1.0 || (explicit_stop && drive != 0.0)) {
    return reject(Rejection::invalid_magnitude);
  }
  if (drive > 0.0 && timeout_ns_ > kMaxStampNs - stamp_ns) {
    return reject(Rejection::deadline_out_of_range);
  }

  ++state_.accepted_count;
  state_.accepted_at = stamp_ns;
  if (drive == 0.0) {
    stop(explicit_stop ? StateReason::explicit_stop : StateReason::zero_drive);
    return true;
  }

  const auto & signs = kTrackSigns[direction];
  state_.direction = direction;
  state_.reason = static_cast<std::uint8_t>(StateReason::active);
  state_.request = {signs[0] * drive, signs[1] * drive};
  state_.deadline = stamp_ns + timeout_ns_;
  return true;
}

void DrivePolicy::update(std::int64_t stamp_ns)
{
  if (observe_stamp(stamp_ns) && state_.deadline && stamp_ns >= *state_.deadline) {
    stop(StateReason::expired);
  }
}

void DrivePolicy::reset()
{
  state_ = {};
  state_.reason = static_cast<std::uint8_t>(StateReason::reset);
  stamp_.reset();
  clock_out_of_range_ = false;
}

const PolicyState & DrivePolicy::state() const
{
  return state_;
}

bool DrivePolicy::observe_stamp(std::int64_t stamp_ns)
{
  if (stamp_ns < 0 || stamp_ns > kMaxStampNs) {
    if (!clock_out_of_range_) {
      reset();
      clock_out_of_range_ = true;
    }
    return false;
  }
  if (clock_out_of_range_ || (stamp_ && stamp_ns < *stamp_)) {
    reset();
  }
  stamp_ = stamp_ns;
  return true;
}

void DrivePolicy::stop(StateReason reason)
{
  state_.direction = static_cast<std::uint8_t>(Direction::stop);
  state_.reason = static_cast<std::uint8_t>(reason);
  state_.request = {};
  state_.deadline.reset();
}

bool DrivePolicy::reject(Rejection rejection)
{
  state_.last_rejection = static_cast<std::uint8_t>(rejection);
  ++state_.rejected_count;
  return false;
}
}  // namespace robot_drive
