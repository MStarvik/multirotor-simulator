#pragma once

#include <array>
#include <chrono>
#include <filesystem>
#include <optional>
#include <set>
#include <string>
#include <string_view>

#include "ipc/unix_socket.hpp"
#include "runtime/flight_controller.hpp"

namespace sim::pilot {

// The throttle the stick is at or below when idle, as when all the way down.
inline constexpr double idle_throttle = -0.95;

// Sticks from a joystick, such as an RC transmitter in USB joystick mode, read through
// its Linux evdev device. The transmitter sends its channels as the device's
// absolute axes in order (X, Y, Z, RX, ...), and the channel order says which stick
// each of the first four is.
class Joystick {
 public:
  using ChannelOrder = std::array<char, 4>;

  // Throws if the device can't be opened or has fewer than four axes.
  Joystick(const std::filesystem::path& device, ChannelOrder order);

  [[nodiscard]] int fd() const { return fd_.get(); }
  [[nodiscard]] const std::string& name() const { return name_; }
  [[nodiscard]] const std::filesystem::path& device() const { return device_; }

  // Reads the events waiting. Returns false once the device has gone, as when it is
  // unplugged; the sticks are centered then.
  bool read_events();

  [[nodiscard]] runtime::PilotInput input() const;

 private:
  struct Axis {
    unsigned code = 0;  // ABS_*.
    int minimum = 0;
    int maximum = 0;
    int value = 0;
  };

  [[nodiscard]] double position(char stick) const;

  std::filesystem::path device_;
  ipc::UniqueFd fd_;
  std::string name_;
  std::array<Axis, 4> axes_;  // In channel order.
  ChannelOrder order_;
};

// A permutation of "AETR", for aileron (roll), elevator (pitch), throttle and rudder
// (yaw), in either case. Throws std::invalid_argument if it isn't one.
[[nodiscard]] Joystick::ChannelOrder parse_channel_order(std::string_view text);

// Flies with a joystick whenever one is connected: looks for one, at the start and
// then once a second, and lets its sticks fly once its throttle has been idle, so
// that a vehicle doesn't take off the moment a transmitter is plugged in. Once
// unplugged, it looks again, and the throttle must be idle again. Says what it does
// on stdout.
class JoystickWatcher {
 public:
  // With an empty device, the first joystick under /dev/input/by-id.
  JoystickWatcher(std::filesystem::path device, std::string_view channel_order);

  // The joystick's file descriptor to poll, or -1.
  [[nodiscard]] int fd() const { return joystick_ ? joystick_->fd() : -1; }

  // Call after each poll, with whether fd() was readable.
  void update(bool readable);

  // The sticks, once the joystick flies.
  [[nodiscard]] std::optional<runtime::PilotInput> input() const;

 private:
  void look_for_joystick();

  std::filesystem::path device_;
  Joystick::ChannelOrder order_;
  std::optional<Joystick> joystick_;
  bool flying_ = false;
  std::chrono::steady_clock::time_point next_look_{};
  std::set<std::filesystem::path> failed_;  // Those that couldn't be opened, said once.
};

}  // namespace sim::pilot
