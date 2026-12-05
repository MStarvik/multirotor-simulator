#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>
#include <string_view>

#include <multirotor_sim/sitl.h>

#include "ipc/unix_socket.hpp"
#include "runtime/flight_controller.hpp"
#include "sim/multirotor.hpp"

namespace sim::ipc {

// An external flight controller connected over a vehicle's SITL socket (see
// multirotor_sim/sitl.h). Each update() sends the step's sensor readings once and
// waits briefly for the answer; until it arrives, the simulation holds.
class SitlController final : public runtime::FlightController {
 public:
  // The vehicle's name is only used in messages.
  SitlController(std::string vehicle_name, const MultirotorModel& model, double step_size,
                 std::filesystem::path socket_path);

  void reset() override { reset_pending_ = true; }
  void set_pilot_input(const runtime::PilotInput& input) override { pilot_ = input; }
  [[nodiscard]] std::optional<MotorCommands> update(const runtime::ControllerInput& input) override;
  void idle() override;
  [[nodiscard]] bool connected() const override { return static_cast<bool>(client_); }

 private:
  // Waits up to timeout_ms for a flight controller to connect.
  [[nodiscard]] bool accept_client(int timeout_ms);
  [[nodiscard]] bool send_sensors(const runtime::ControllerInput& input);
  [[nodiscard]] std::optional<MotorCommands> receive_actuators();
  void disconnect(std::string_view reason);

  std::string vehicle_name_;
  std::vector<std::byte> hello_;  // With the sensors after it.
  std::vector<std::byte> message_;  // Reused for each step's sensors message.
  std::size_t rotor_count_;
  std::uint64_t step_ns_;
  ListeningSocket listener_;
  UniqueFd client_;

  runtime::PilotInput pilot_;
  bool reset_pending_ = false;
  bool awaiting_answer_ = false;  // Sensors for the current step were sent.
  std::uint64_t sequence_ = 0;
};

}  // namespace sim::ipc
