#pragma once

#include <cstdint>
#include <string>

namespace luco_arm
{
// A single automatic attempt per loaded arm system, not per control cycle.
// No automatic restart for simultaneous shutdowns or a second incident.
struct OverloadRecovery
{
  enum class State {Ready, Pending, Restored, Locked};
  State state = State::Ready;
  uint8_t id = 0;

  template<typename Confirm>
  bool detect(Confirm confirm)
  {
    if (state == State::Pending || state == State::Locked) return true;
    for (uint8_t motor = 1; motor <= 5; ++motor) {
      if (!confirm(motor)) continue;
      if (state != State::Ready) {
        state = State::Locked;
        return true;
      }
      state = State::Pending;
      id = motor;
    }
    return state == State::Pending;
  }

  template<typename Restore>
  bool attempt(Restore restore)
  {
    if (state != State::Pending) return false;
    state = State::Locked;
    if (!restore(id)) return false;
    state = State::Restored;
    return true;
  }
};

template<typename Read>
std::string motor_faults(Read read, bool with_pan = false)
{
  std::string faults;
  for (uint8_t id = with_pan ? 0 : 1; id <= 5; ++id) {
    uint32_t error = 0, torque = 0;
    const bool error_ok = read(id, "Hardware Error Status", error);
    const bool torque_ok = read(id, "Torque Enable", torque);
    if (error_ok && torque_ok && error == 0 && torque == 1) continue;
    if (!faults.empty()) faults += "; ";
    faults += "ID " + std::to_string(id) + " Hardware Error Status=" +
      (error_ok ? std::to_string(error) : "read failed") + " Torque Enable=" +
      (torque_ok ? std::to_string(torque) : "read failed");
    if (error_ok && (error & 32u)) faults += " (overload)";
  }
  return faults;
}

template<typename Check, typename Sync>
std::string powered_sync(Check check, Sync sync)
{
  const auto before = check();
  if (!before.empty()) return before;
  if (!sync()) return "Position read/write or goal verification failed";
  return check();
}
}  // namespace luco_arm
