#include "pilot/joystick.hpp"

#include <algorithm>
#include <cerrno>
#include <climits>
#include <cmath>
#include <format>
#include <print>
#include <stdexcept>
#include <system_error>
#include <utility>
#include <vector>

#include <fcntl.h>
#include <linux/input.h>
#include <sys/ioctl.h>
#include <unistd.h>

namespace sim::pilot {
namespace {

// Around the center, where a stick at rest jitters; the travel beyond is rescaled
// to start from 0.
constexpr double dead_band = 0.03;

// The throttle the stick must be at or below, as when all the way down, before the
// joystick flies.
constexpr double idle_throttle = -0.95;

constexpr auto look_interval = std::chrono::seconds{1};

// The first joystick under /dev/input/by-id.
std::optional<std::filesystem::path> find_joystick() {
  std::optional<std::filesystem::path> found;
  std::error_code error;
  for (const auto& entry : std::filesystem::directory_iterator{"/dev/input/by-id", error}) {
    if (entry.path().filename().native().ends_with("-event-joystick") && (!found || entry.path() < *found)) {
      found = entry.path();
    }
  }
  return found;
}

// Whether bit `n` is set in the bit array the kernel fills in for EVIOCGBIT.
bool has_bit(const std::vector<unsigned long>& bits, unsigned n) {
  constexpr unsigned per_word = sizeof(unsigned long) * CHAR_BIT;
  return ((bits[n / per_word] >> (n % per_word)) & 1UL) != 0;
}

}  // namespace

Joystick::ChannelOrder parse_channel_order(std::string_view text) {
  Joystick::ChannelOrder order{};
  const auto valid = [&] {
    if (text.size() != order.size()) {
      return false;
    }
    for (std::size_t i = 0; i < order.size(); ++i) {
      const char c = text[i];
      order[i] = c >= 'a' && c <= 'z' ? static_cast<char>(c - 'a' + 'A') : c;
    }
    for (const char stick : {'A', 'E', 'T', 'R'}) {
      if (std::ranges::count(order, stick) != 1) {
        return false;
      }
    }
    return true;
  };
  if (!valid()) {
    throw std::invalid_argument{std::format(
        "the channel order must have each of A, E, T and R once, as in AETR or TAER, not '{}'", text)};
  }
  return order;
}

Joystick::Joystick(const std::filesystem::path& device, ChannelOrder order) : device_{device}, order_{order} {
  fd_ = ipc::UniqueFd{::open(device.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC)};
  if (!fd_) {
    throw std::system_error{errno, std::generic_category(), std::format("can't open {}", device.native())};
  }

  std::array<char, 256> name{};
  if (::ioctl(fd_.get(), EVIOCGNAME(static_cast<unsigned>(name.size() - 1)), name.data()) < 0) {
    throw std::runtime_error{std::format("{} isn't an input device", device.native())};
  }
  name_ = name.data();

  std::vector<unsigned long> bits(ABS_CNT / (sizeof(unsigned long) * CHAR_BIT) + 1);
  if (::ioctl(fd_.get(), EVIOCGBIT(EV_ABS, static_cast<unsigned>(bits.size() * sizeof(unsigned long))), bits.data()) <
      0) {
    throw std::runtime_error{std::format("can't read the axes of {}", device.native())};
  }
  std::size_t count = 0;
  for (unsigned code = 0; code < ABS_CNT && count < axes_.size(); ++code) {
    if (!has_bit(bits, code)) {
      continue;
    }
    input_absinfo info{};
    if (::ioctl(fd_.get(), EVIOCGABS(code), &info) < 0 || info.maximum <= info.minimum) {
      continue;
    }
    axes_[count++] = {.code = code, .minimum = info.minimum, .maximum = info.maximum, .value = info.value};
  }
  if (count < axes_.size()) {
    throw std::runtime_error{
        std::format("{} ({}) has {} axes; the sticks need 4", name_, device.native(), count)};
  }
}

bool Joystick::read_events() {
  if (!fd_) {
    return false;
  }
  std::array<input_event, 64> events{};
  bool dropped = false;
  while (true) {
    const ssize_t length = ::read(fd_.get(), events.data(), sizeof events);
    if (length < 0 && errno == EINTR) {
      continue;
    }
    if (length < 0 && errno == EAGAIN) {
      break;
    }
    if (length <= 0) {
      fd_.reset();  // Unplugged (ENODEV).
      return false;
    }
    for (std::size_t i = 0; i < static_cast<std::size_t>(length) / sizeof(input_event); ++i) {
      const input_event& event = events[i];
      if (event.type == EV_SYN && event.code == SYN_DROPPED) {
        dropped = true;
      } else if (event.type == EV_ABS) {
        for (Axis& axis : axes_) {
          if (axis.code == event.code) {
            axis.value = event.value;
          }
        }
      }
    }
  }
  // The kernel's queue overflowed, so some changes are lost: ask for the positions.
  if (dropped) {
    for (Axis& axis : axes_) {
      input_absinfo info{};
      if (::ioctl(fd_.get(), EVIOCGABS(axis.code), &info) == 0) {
        axis.value = info.value;
      }
    }
  }
  return true;
}

double Joystick::position(char stick) const {
  if (!fd_) {
    return 0.0;
  }
  const Axis& axis = axes_[static_cast<std::size_t>(std::ranges::find(order_, stick) - order_.begin())];
  const double center = 0.5 * (axis.minimum + axis.maximum);
  const double half_range = 0.5 * (axis.maximum - axis.minimum);
  const double x = std::clamp((axis.value - center) / half_range, -1.0, 1.0);
  return std::abs(x) <= dead_band ? 0.0 : std::copysign((std::abs(x) - dead_band) / (1.0 - dead_band), x);
}

runtime::PilotInput Joystick::input() const {
  return {.roll = position('A'), .pitch = position('E'), .yaw = position('R'), .throttle = position('T')};
}

JoystickWatcher::JoystickWatcher(std::filesystem::path device, std::string_view channel_order)
    : device_{std::move(device)}, order_{parse_channel_order(channel_order)} {
  look_for_joystick();
}

void JoystickWatcher::update(bool readable) {
  if (joystick_ && readable && !joystick_->read_events()) {
    std::println("Joystick: {} unplugged; flying with the viewer's keys", joystick_->name());
    joystick_.reset();
    flying_ = false;
  }
  if (!joystick_ && std::chrono::steady_clock::now() >= next_look_) {
    look_for_joystick();
  }
  if (joystick_ && !flying_ && joystick_->input().throttle <= idle_throttle) {
    flying_ = true;
    std::println("Joystick: throttle idle; flying with the joystick");
  }
}

std::optional<runtime::PilotInput> JoystickWatcher::input() const {
  if (joystick_ && flying_) {
    return joystick_->input();
  }
  return std::nullopt;
}

void JoystickWatcher::look_for_joystick() {
  next_look_ = std::chrono::steady_clock::now() + look_interval;
  std::optional<std::filesystem::path> device;
  if (device_.empty()) {
    device = find_joystick();
  } else if (std::error_code error; std::filesystem::exists(device_, error)) {
    device = device_;
  }
  if (!device) {
    failed_.clear();  // Unplugged, so say again if it fails once plugged back in.
    return;
  }
  try {
    joystick_.emplace(*device, order_);
  } catch (const std::exception& error) {
    if (failed_.insert(*device).second) {
      std::println(stderr, "warning: {}", error.what());
    }
    return;
  }
  failed_.erase(*device);
  std::println("Joystick: {} ({}), channel order {}; lower the throttle to fly with it", joystick_->name(),
               device->native(), std::string_view{order_.data(), order_.size()});
}

}  // namespace sim::pilot
