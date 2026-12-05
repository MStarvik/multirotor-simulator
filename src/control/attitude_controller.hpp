#pragma once

#include <numbers>

#include "control/mixer.hpp"
#include "runtime/flight_controller.hpp"
#include "runtime/options.hpp"

namespace sim::control {

struct AttitudeControllerGains {
  double max_tilt = 0.5;        // rad, at full roll or pitch stick. Angle mode.
  double max_yaw_rate = 2.0;    // rad/s, at full yaw stick. Angle mode.
  double max_climb_rate = 2.0;  // m/s, at full throttle stick. Angle mode.
  double attitude = 6.0;        // Attitude error to rate setpoint, 1/s. Angle mode.
  double climb = 4.0;           // Climb rate error to vertical acceleration, 1/s. Angle mode.
  double max_roll_pitch_rate = 2.0 * std::numbers::pi;  // rad/s, at full roll or pitch stick. Rate mode.
  double max_acro_yaw_rate = 3.5;      // rad/s, at full yaw stick. Rate mode.
  // Rate mode: how much of the stick-to-rate curve is cubic rather than linear, from
  // 0 to 1. Softens the sticks around center without changing the full-stick rates.
  double expo = 0.4;
  double rate = 25.0;  // Rate error to angular acceleration, 1/s.
};

// A minimal flight controller, flown by multirotor-sim-pilot over the SITL socket.
// It reads the true vehicle state; a real flight controller would only see sensors.
//
// In angle mode, the sticks set the roll and pitch angles, yaw rate and climb rate,
// so that centered sticks hover, and the motors stay off on the ground until the
// throttle is above center.
//
// In rate (acro) mode, they set the roll, pitch and yaw rates, and the throttle the
// collective thrust: centered, the thrust that hovers when level; all the way down,
// none; all the way up, all of it. Nothing levels the vehicle or holds its
// altitude. It starts disarmed, with the motors off, and arms once the throttle is
// all the way down, as a real flight controller would with a stick at rest, so that
// the motors don't start at the hover thrust of a throttle resting at center. It
// doesn't know whether the vehicle is on the ground: armed, the motors run wherever
// it is, even with the throttle all the way down, so that the rates still steer.
// A reset disarms it.
class AttitudeController final : public runtime::FlightController {
 public:
  explicit AttitudeController(const MultirotorModel& model, runtime::FlightMode mode = runtime::FlightMode::angle,
                              AttitudeControllerGains gains = {});

  void reset() override;
  void set_pilot_input(const runtime::PilotInput& input) override { pilot_ = input; }
  [[nodiscard]] std::optional<MotorCommands> update(const runtime::ControllerInput& input) override;

  // Whether the motors may run: always in angle mode.
  [[nodiscard]] bool armed() const { return armed_; }

 private:
  // The collective thrust, N, and body rates, rad/s, the sticks ask for.
  [[nodiscard]] double angle_mode_thrust(const VehicleState& state) const;
  [[nodiscard]] Vec3 angle_mode_rates(const VehicleState& state, double dt);
  [[nodiscard]] double rate_mode_thrust() const;
  [[nodiscard]] Vec3 rate_mode_rates() const;

  BodyParams body_;
  Mixer mixer_;
  double max_thrust_;  // N, all rotors at full speed.
  runtime::FlightMode mode_;
  AttitudeControllerGains gains_;
  runtime::PilotInput pilot_;
  double yaw_setpoint_ = 0.0;
  bool armed_;
};

}  // namespace sim::control
