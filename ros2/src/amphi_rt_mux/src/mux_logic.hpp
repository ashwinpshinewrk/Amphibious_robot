#ifndef AMPHIBOT_RT_MUX__MUX_LOGIC_HPP_
#define AMPHIBOT_RT_MUX__MUX_LOGIC_HPP_

#include <amphi_interfaces/msg/esp_command.hpp>
#include <amphi_interfaces/msg/system_state.hpp>
#include <chrono>
#include <cstdint>
#include <optional>

namespace amphibot_rt_mux {

using SteadyTime = std::chrono::steady_clock::time_point;
using Duration = std::chrono::steady_clock::duration;

struct Twist2D {
  float linear{0.0f};
  float angular{0.0f};
};

struct MuxTimeouts {
  Duration state_timeout{std::chrono::seconds(1)};
  Duration stop_timeout{std::chrono::seconds(1)};
  Duration manual_timeout{std::chrono::milliseconds(300)};
  Duration nav_timeout{std::chrono::milliseconds(500)};
  Duration water_timeout{std::chrono::milliseconds(500)};
};

struct MuxInputs {
  SteadyTime now{};

  // SystemState snapshot
  std::optional<SteadyTime> state_stamp{};
  uint8_t control_mode{amphi_interfaces::msg::SystemState::MODE_STOPPED};
  uint8_t medium{amphi_interfaces::msg::SystemState::MEDIUM_LAND};
  bool estop_latched{true};

  // Direct stop stream (false = alive, true = stop, stale/missing = lost link)
  std::optional<SteadyTime> stop_stamp{};
  bool stop_active{true};

  // Command sources
  std::optional<SteadyTime> manual_stamp{};
  Twist2D manual_cmd{};

  std::optional<SteadyTime> nav_stamp{};
  Twist2D nav_cmd{};

  std::optional<SteadyTime> water_stamp{};
  Twist2D water_cmd{};
};

inline bool is_fresh(const std::optional<SteadyTime> &stamp, SteadyTime now,
                     Duration timeout) {
  if (!stamp.has_value()) {
    return false;
  }
  const auto age = now - *stamp;
  return (age >= Duration::zero()) && (age <= timeout);
}

inline amphi_interfaces::msg::EspCommand
compute_mux_command(const MuxInputs &in, const MuxTimeouts &timeouts,
                    uint32_t seq) {
  using SystemState = amphi_interfaces::msg::SystemState;

  amphi_interfaces::msg::EspCommand out;
  out.seq = seq;
  out.medium = in.medium;
  out.armed = false;
  out.linear_speed = 0.0f;
  out.angular_speed = 0.0f;

  // 1. Direct stop stream check (must be fresh AND false)
  const bool stop_link_ok =
      is_fresh(in.stop_stamp, in.now, timeouts.stop_timeout);
  if (!stop_link_ok || in.stop_active) {
    return out;
  }

  // 2. SystemState freshness & E-Stop check
  const bool state_ok =
      is_fresh(in.state_stamp, in.now, timeouts.state_timeout);
  if (!state_ok || in.estop_latched) {
    return out;
  }

  // 3. Arbitrate strictly inside known active modes
  switch (in.control_mode) {
  case SystemState::MODE_MANUAL:
    out.armed = true;
    if (is_fresh(in.manual_stamp, in.now, timeouts.manual_timeout)) {
      out.linear_speed = in.manual_cmd.linear;
      out.angular_speed = in.manual_cmd.angular;
    }
    break;

  case SystemState::MODE_AUTO:
    out.armed = true;
    if (in.medium == SystemState::MEDIUM_LAND) {
      if (is_fresh(in.nav_stamp, in.now, timeouts.nav_timeout)) {
        out.linear_speed = in.nav_cmd.linear;
        out.angular_speed = in.nav_cmd.angular;
      }
    } else if (in.medium == SystemState::MEDIUM_WATER) {
      if (is_fresh(in.water_stamp, in.now, timeouts.water_timeout)) {
        out.linear_speed = in.water_cmd.linear;
        out.angular_speed = in.water_cmd.angular;
      }
    }
    break;

  case SystemState::MODE_STOPPED:
  default:
    // Unknown modes and STOPPED remain disarmed with zero output
    out.armed = false;
    break;
  }

  return out;
}

} // namespace amphibot_rt_mux

#endif // AMPHIBOT_RT_MUX__MUX_LOGIC_HPP_
