#ifndef ROBOT_DRIVE__DRIVE_POLICY_HPP_
#define ROBOT_DRIVE__DRIVE_POLICY_HPP_

#include <array>
#include <cstdint>
#include <optional>

namespace robot_drive
{
inline constexpr std::int64_t kMaxStampNs = 2'147'483'647'999'999'999;

enum class Direction : std::uint8_t {stop, forward, reverse, left, right};
enum class StateReason : std::uint8_t {startup, active, explicit_stop, zero_drive, expired, reset};
enum class Rejection : std::uint8_t {none, invalid_direction, invalid_magnitude, deadline_out_of_range};

struct PolicyState
{
  std::uint8_t direction{};
  std::uint8_t reason{};
  std::uint8_t last_rejection{};
  std::uint64_t accepted_count{};
  std::uint64_t rejected_count{};
  std::optional<std::int64_t> accepted_at;
  std::optional<std::int64_t> deadline;
  std::array<double, 2> request{};
};

class DrivePolicy
{
public:
  explicit DrivePolicy(std::int64_t timeout_ns);

  bool accept(std::uint8_t direction, double drive, std::int64_t stamp_ns);
  void update(std::int64_t stamp_ns);
  void reset();
  const PolicyState & state() const;

private:
  bool observe_stamp(std::int64_t stamp_ns);
  void stop(StateReason reason);
  bool reject(Rejection rejection);

  std::int64_t timeout_ns_;
  PolicyState state_;
  std::optional<std::int64_t> stamp_;
  bool clock_out_of_range_{false};
};
}  // namespace robot_drive

#endif  // ROBOT_DRIVE__DRIVE_POLICY_HPP_
