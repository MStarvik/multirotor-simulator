#include "ipc/sitl_controller.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <print>
#include <span>
#include <string_view>
#include <utility>

#include <poll.h>
#include <sys/socket.h>

namespace sim::ipc {
namespace {

// How long one update() waits for a connection or an answer before returning, so
// the simulation thread stays responsive to pausing and stopping.
constexpr int wait_timeout_ms = 50;

void copy(const Vec3& from, double (&to)[3]) {
  to[0] = from.x;
  to[1] = from.y;
  to[2] = from.z;
}

bool send_message(int fd, std::span<const std::byte> message) {
  // MSG_NOSIGNAL: a vanished peer is an error to handle, not a SIGPIPE.
  return ::send(fd, message.data(), message.size(), MSG_NOSIGNAL) == static_cast<ssize_t>(message.size());
}

template <typename T>
void append(std::vector<std::byte>& out, const T& value) {
  const auto bytes = std::as_bytes(std::span{&value, 1});
  out.insert(out.end(), bytes.begin(), bytes.end());
}

// Truncates, and pads with NUL bytes.
void write_name(std::string_view name, char (&to)[SIM_SITL_NAME_SIZE]) {
  std::memset(to, 0, sizeof to);
  std::memcpy(to, name.data(), std::min<std::size_t>(name.size(), sizeof to));
}

}  // namespace

SitlController::SitlController(std::string vehicle_name, const MultirotorModel& model, double step_size,
                               std::filesystem::path socket_path)
    : vehicle_name_{std::move(vehicle_name)},
      rotor_count_{model.rotors.size()},
      step_ns_{static_cast<std::uint64_t>(std::llround(step_size * 1e9))},
      listener_{std::move(socket_path)} {
  sim_sitl_hello hello{};
  hello.header = {.type = SIM_SITL_HELLO, .version = SIM_SITL_PROTOCOL_VERSION};
  hello.rotor_count = static_cast<std::uint32_t>(rotor_count_);
  hello.sensor_count = static_cast<std::uint32_t>(std::min<std::size_t>(model.sensors.size(), SIM_SITL_MAX_SENSORS));
  hello.step_ns = step_ns_;
  hello.mass = model.body.mass;
  copy(model.body.inertia, hello.inertia);
  hello.thrust_coefficient = model.propulsion.thrust_coefficient;
  hello.torque_coefficient = model.propulsion.torque_coefficient;
  hello.max_rotor_speed = model.propulsion.max_rotor_speed;
  for (std::size_t i = 0; i < rotor_count_; ++i) {
    copy(model.rotors[i].position, hello.rotors[i].position);
    hello.rotors[i].spin = model.rotors[i].spin;
  }
  append(hello_, hello);
  for (std::size_t i = 0; i < hello.sensor_count; ++i) {
    const SensorSpec& spec = model.sensors[i];
    sim_sitl_sensor sensor{};
    write_name(spec.name, sensor.name);
    write_name(sensor_type(spec), sensor.type);
    write_name(sensor_format(spec), sensor.format);
    sensor.rate = spec.rate;
    sensor.latency = spec.latency;
    copy(spec.position, sensor.position);
    sensor.attitude[0] = spec.attitude.w;
    sensor.attitude[1] = spec.attitude.x;
    sensor.attitude[2] = spec.attitude.y;
    sensor.attitude[3] = spec.attitude.z;
    append(hello_, sensor);
  }

  std::println("Vehicle {}: waiting for a flight controller on {}", vehicle_name_, listener_.path().native());
}

std::optional<MotorCommands> SitlController::update(const runtime::ControllerInput& input) {
  if (!client_ && !accept_client(wait_timeout_ms)) {
    return std::nullopt;
  }
  if (!awaiting_answer_) {
    if (!send_sensors(input)) {
      return std::nullopt;
    }
    awaiting_answer_ = true;
  }

  auto commands = receive_actuators();
  if (commands) {
    awaiting_answer_ = false;
    ++sequence_;
  }
  return commands;
}

void SitlController::idle() {
  if (!client_) {
    [[maybe_unused]] const bool accepted = accept_client(0);
  }
}

bool SitlController::accept_client(int timeout_ms) {
  if (wait_readable(listener_.fd(), timeout_ms) == 0) {
    return false;
  }
  client_ = listener_.accept();
  if (!client_) {
    return false;
  }
  if (!send_message(client_.get(), hello_)) {
    disconnect("could not send hello");
    return false;
  }
  awaiting_answer_ = false;  // A new flight controller gets the current step again.
  std::println("Vehicle {}: flight controller connected", vehicle_name_);
  return true;
}

bool SitlController::send_sensors(const runtime::ControllerInput& input) {
  const VehicleState& truth = input.truth;

  sim_sitl_sensors message{};
  message.header = {.type = SIM_SITL_SENSORS, .version = SIM_SITL_PROTOCOL_VERSION};
  message.flags = (reset_pending_ ? SIM_SITL_RESET : 0u) | (truth.on_ground ? SIM_SITL_ON_GROUND : 0u);
  message.measurement_count = static_cast<std::uint32_t>(input.measurements.size());
  message.sequence = sequence_;
  message.time_ns = input.step * step_ns_;
  message.pilot[0] = pilot_.roll;
  message.pilot[1] = pilot_.pitch;
  message.pilot[2] = pilot_.yaw;
  message.pilot[3] = pilot_.throttle;
  copy(truth.position, message.truth.position);
  copy(truth.velocity, message.truth.velocity);
  message.truth.attitude[0] = truth.attitude.w;
  message.truth.attitude[1] = truth.attitude.x;
  message.truth.attitude[2] = truth.attitude.y;
  message.truth.attitude[3] = truth.attitude.z;
  copy(truth.angular_velocity, message.truth.angular_velocity);

  message_.clear();
  append(message_, message);
  for (const Measurement& measurement : input.measurements) {
    append(message_, sim_sitl_measurement{
                         .sensor = static_cast<std::uint32_t>(measurement.sensor),
                         .size = static_cast<std::uint32_t>(measurement.data.size()),
                         .sample_time_ns = measurement.sample_step * step_ns_,
                     });
    message_.insert(message_.end(), measurement.data.begin(), measurement.data.end());
    message_.resize((message_.size() + 7) / 8 * 8, std::byte{0});
  }

  if (!send_message(client_.get(), message_)) {
    disconnect("could not send sensor data");
    return false;
  }
  reset_pending_ = false;
  return true;
}

std::optional<MotorCommands> SitlController::receive_actuators() {
  if (wait_readable(client_.get(), wait_timeout_ms) == 0) {
    return std::nullopt;
  }

  sim_sitl_actuators message{};
  // MSG_TRUNC makes recv return the real length of an oversized message.
  const ssize_t length = ::recv(client_.get(), &message, sizeof message, MSG_TRUNC);
  if (length == 0) {
    disconnect("disconnected");
    return std::nullopt;
  }
  if (length < 0) {
    if (errno != EAGAIN && errno != EINTR) {
      disconnect("receive failed");
    }
    return std::nullopt;
  }
  if (length != static_cast<ssize_t>(sizeof message) || message.header.type != SIM_SITL_ACTUATORS) {
    disconnect("sent an unexpected message");
    return std::nullopt;
  }
  if (message.header.version != SIM_SITL_PROTOCOL_VERSION) {
    disconnect("uses a different protocol version");
    return std::nullopt;
  }
  if (message.sequence != sequence_) {
    disconnect("answered the wrong sequence number");
    return std::nullopt;
  }

  MotorCommands commands{};
  for (std::size_t i = 0; i < rotor_count_; ++i) {
    commands[i] = message.motors[i];
  }
  return commands;
}

void SitlController::disconnect(std::string_view reason) {
  std::println(stderr, "Vehicle {}: flight controller {}; waiting for it to reconnect", vehicle_name_, reason);
  client_.reset();
  awaiting_answer_ = false;
}

}  // namespace sim::ipc
