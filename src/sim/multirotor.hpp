#pragma once

#include <cstddef>
#include <vector>

#include "sim/math.hpp"
#include "sim/sensor_spec.hpp"

// Frames: the world frame is NED (x north, y east, z down) and the body frame is
// FRD (x forward, y right, z down), as in PX4 and MAVLink.

namespace sim {

inline constexpr std::size_t max_rotors = 12;

struct BodyParams {
  double mass = 1.0;                  // kg
  Vec3 inertia{0.011, 0.011, 0.021};  // Principal moments of inertia about body x, y, z, kg m².
  double linear_drag = 0.1;           // N per m/s, opposing the velocity.
  double angular_drag = 0.003;        // N m per rad/s, opposing the angular velocity.
};

// Shared by all rotors.
struct PropulsionParams {
  double thrust_coefficient = 4.9e-6;  // k_T in thrust = k_T ω², N/(rad/s)².
  double torque_coefficient = 7.8e-8;  // k_Q in drag torque = k_Q ω², N m/(rad/s)².
  double max_rotor_speed = 1000.0;     // rad/s
  double motor_time_constant = 0.03;   // s, first-order response to a speed command.
  double propeller_radius = 0.12;      // m
};

// The proportions of a generated frame: a box for the central body, an arm out to
// each rotor, and a propeller disc above each rotor. Viewers draw every vehicle with
// these, until vehicles carry visual meshes.
struct FrameGeometry {
  Vec3 hub_half_extents{0.07, 0.045, 0.025};  // Central body, along body x, y, z, m.
  double arm_half_width = 0.008;              // m
  double propeller_height = 0.017;            // Of the disc above its rotor's position, m.
};

struct Rotor {
  Vec3 position;  // Body frame, m.
  double spin;    // +1 if it turns clockwise seen from above, -1 if counter-clockwise.
};

enum class ShapeKind { box, cylinder };

// A part of the shape the vehicle collides with.
struct CollisionShape {
  ShapeKind kind = ShapeKind::box;
  Vec3 position{};  // Its center, body frame, m.
  Quat rotation{};  // Into the body frame. A cylinder's axis is along z before it.
  Vec3 size{};      // Box: its extents along x, y and z. Cylinder: diameter, unused, height. m.
};

// Everything the simulation needs to know about a vehicle, as a vehicle file
// describes it.
struct MultirotorModel {
  BodyParams body;
  PropulsionParams propulsion;
  std::vector<SensorSpec> sensors;
  FrameGeometry geometry;  // Only for drawing it.
  std::vector<Rotor> rotors;
  std::vector<CollisionShape> collision;
};

inline constexpr std::size_t max_sensors = 32;

// An IMU sampled every step and a barometer at 50 Hz, as generated frames have.
[[nodiscard]] std::vector<SensorSpec> default_sensors();

// Throws std::invalid_argument, saying why, for a model the simulation can't use.
void validate(const MultirotorModel& model);

// A flat frame with identical rotors evenly spaced on a circle.
struct SymmetricFrame {
  int rotor_count = 4;         // Even, so that the spin directions alternate and cancel.
  double arm_length = 0.225;   // Distance from the center to each rotor, m.
  double rotor_height = 0.03;  // Height of the rotors above the center of mass, m.
  BodyParams body;
  PropulsionParams propulsion;
  std::vector<SensorSpec> sensors = default_sensors();
  FrameGeometry geometry;
};

// Rotor 0 sits just right of the nose (the "X" layout for a quadrotor). The rest
// follow clockwise seen from above, alternating spin direction. It collides with the
// shape of its geometry.
MultirotorModel make_multirotor(const SymmetricFrame& frame);

}  // namespace sim
