#include "control/attitude_controller.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace sim::control {
namespace {

// The throttle at or below which rate mode arms, as when all the way down.
constexpr double arming_throttle = -0.95;

// Stick position in [-1, 1] to a fraction of the full-stick rate, with `expo` of it
// cubic.
double apply_expo(double stick, double expo) { return (1.0 - expo) * stick + expo * stick * stick * stick; }

}  // namespace

AttitudeController::AttitudeController(const MultirotorModel& model, runtime::FlightMode mode,
                                       AttitudeControllerGains gains)
    : body_{model.body},
      mixer_{model},
      max_thrust_{static_cast<double>(model.rotors.size()) * model.propulsion.thrust_coefficient *
                  model.propulsion.max_rotor_speed * model.propulsion.max_rotor_speed},
      mode_{mode},
      gains_{gains},
      armed_{mode != runtime::FlightMode::rate} {}

void AttitudeController::reset() {
  pilot_ = {};
  yaw_setpoint_ = 0.0;
  armed_ = mode_ != runtime::FlightMode::rate;
}

std::optional<MotorCommands> AttitudeController::update(const runtime::ControllerInput& input) {
  const VehicleState& state = input.truth;

  double thrust = 0.0;
  Vec3 rate_setpoint;
  switch (mode_) {
    case runtime::FlightMode::angle:
      // Idle on the ground until the pilot asks to climb.
      if (state.on_ground && pilot_.throttle <= 0.0) {
        yaw_setpoint_ = to_euler(state.attitude).yaw;
        return MotorCommands{};
      }
      thrust = angle_mode_thrust(state);
      rate_setpoint = angle_mode_rates(state, input.step_size);
      break;
    case runtime::FlightMode::rate:
      armed_ = armed_ || pilot_.throttle <= arming_throttle;
      if (!armed_) {
        return MotorCommands{};
      }
      thrust = rate_mode_thrust();
      rate_setpoint = rate_mode_rates();
      break;
  }

  // Rates: torque for the desired angular acceleration, plus the gyroscopic term.
  const Vec3& omega = state.angular_velocity;
  const Vec3 torque = cwise_mul(body_.inertia, gains_.rate * (rate_setpoint - omega)) +
                      cross(omega, cwise_mul(body_.inertia, omega));

  return mixer_.mix(thrust, torque);
}

// Tracks the commanded climb rate, compensated for tilt. The world frame is NED, so
// climbing is negative z velocity.
double AttitudeController::angle_mode_thrust(const VehicleState& state) const {
  const double climb_rate = pilot_.throttle * gains_.max_climb_rate;
  const double down_acceleration = gains_.climb * (-climb_rate - state.velocity.z);
  const Vec3 body_up = rotate(state.attitude, {0.0, 0.0, -1.0});
  const double tilt_cosine = std::max(-body_up.z, 0.5);
  return body_.mass * (gravity - down_acceleration) / tilt_cosine;
}

// Roll and pitch angles from the sticks, yaw by integrating the stick rate.
Vec3 AttitudeController::angle_mode_rates(const VehicleState& state, double dt) {
  yaw_setpoint_ = std::remainder(yaw_setpoint_ + pilot_.yaw * gains_.max_yaw_rate * dt, 2.0 * std::numbers::pi);
  const Quat target = from_euler({
      .roll = pilot_.roll * gains_.max_tilt,
      .pitch = -pilot_.pitch * gains_.max_tilt,  // Stick forward pitches the nose down.
      .yaw = yaw_setpoint_,
  });
  Quat error = conjugate(state.attitude) * target;  // In the body frame.
  if (error.w < 0.0) {
    error = -error;  // Take the short way around.
  }
  return 2.0 * gains_.attitude * Vec3{error.x, error.y, error.z};
}

// Linear in the stick on either side of center, which hovers when level.
double AttitudeController::rate_mode_thrust() const {
  const double hover = std::min(body_.mass * gravity, max_thrust_);
  const double throttle = std::clamp(pilot_.throttle, -1.0, 1.0);
  return throttle < 0.0 ? hover * (1.0 + throttle) : hover + (max_thrust_ - hover) * throttle;
}

// About the body axes, FRD: stick right rolls right, stick forward pitches the nose
// down, stick right yaws clockwise seen from above.
Vec3 AttitudeController::rate_mode_rates() const {
  return {
      gains_.max_roll_pitch_rate * apply_expo(pilot_.roll, gains_.expo),
      -gains_.max_roll_pitch_rate * apply_expo(pilot_.pitch, gains_.expo),
      gains_.max_acro_yaw_rate * apply_expo(pilot_.yaw, gains_.expo),
  };
}

}  // namespace sim::control
