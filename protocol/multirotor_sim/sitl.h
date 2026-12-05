#pragma once

// Wire format for the lockstep connection between the simulator and a
// software-in-the-loop (SITL) flight controller. C23 and C++ compatible.
//
// Transport: a UNIX domain socket of type SOCK_SEQPACKET per vehicle, at
// <socket dir>/vehicles/<vehicle name>.sock. Each send() is one message, so message
// boundaries are preserved. The simulator accepts one flight controller at a time
// per vehicle, and steps once every vehicle's flight controller has answered.
//
// Both ends run on the same machine, so messages are plain structs in native byte
// order; the static_asserts below catch layout differences. Units are SI. Frames:
// world NED (x north, y east, z down), body FRD (x forward, y right, z down).
//
// Sequence:
//   1. On connect, the simulator sends sim_sitl_hello, followed by the vehicle's
//      sensors.
//   2. The simulator sends sim_sitl_sensors for the current step, followed by the
//      measurements its sensors delivered at it, and waits.
//   3. The flight controller answers with sim_sitl_actuators, echoing the sequence.
//   4. The simulator applies the commands, advances one step, and continues at 2.
// Simulated time only advances when the flight controller answers, so the two run
// in lockstep at whatever speed the slower allows. If the flight controller
// disconnects, the simulation holds until one connects again.

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define SIM_SITL_PROTOCOL_VERSION 1u
#define SIM_SITL_MAX_ROTORS 12u
#define SIM_SITL_MAX_SENSORS 32u
#define SIM_SITL_NAME_SIZE 32u
// No message is larger, so a receive buffer this large holds any of them.
#define SIM_SITL_MAX_MESSAGE_SIZE 65536u

enum sim_sitl_message_type : uint32_t {
  SIM_SITL_HELLO = 1,
  SIM_SITL_SENSORS = 2,
  SIM_SITL_ACTUATORS = 3,
};

struct sim_sitl_header {
  uint32_t type;     // enum sim_sitl_message_type
  uint32_t version;  // SIM_SITL_PROTOCOL_VERSION
};

struct sim_sitl_rotor {
  double position[3];  // Body frame, m.
  double spin;         // +1 if it turns clockwise seen from above, -1 if counter-clockwise.
};

// Simulator -> flight controller, once per connection. Describes the simulated
// vehicle, and is followed by sensor_count sim_sitl_sensor. A flight controller with
// its own vehicle configuration may ignore it, but must order its motor outputs as
// the rotors are listed here.
struct sim_sitl_hello {
  struct sim_sitl_header header;
  uint32_t rotor_count;
  uint32_t sensor_count;      // At most SIM_SITL_MAX_SENSORS.
  uint64_t step_ns;           // Simulation step length.
  double mass;                // kg
  double inertia[3];          // Principal moments about body x, y, z, kg m².
  double thrust_coefficient;  // k_T in thrust = k_T ω², N/(rad/s)².
  double torque_coefficient;  // k_Q in drag torque = k_Q ω², N m/(rad/s)².
  double max_rotor_speed;     // ω at motor command 1, rad/s. Command 0.5 means half of it.
  struct sim_sitl_rotor rotors[SIM_SITL_MAX_ROTORS];
};

// One of the vehicle's sensors, as listed after the hello. Measurements name it by
// its place in the list.
struct sim_sitl_sensor {
  char name[SIM_SITL_NAME_SIZE];  // Unique on the vehicle. Padded with NUL bytes.
  char type[SIM_SITL_NAME_SIZE];  // What it is, such as "imu" or "barometer".
  // How its measurements are laid out, such as "imu/1" for a struct sim_sitl_imu.
  // A flight controller ignores measurements in formats it doesn't know.
  char format[SIM_SITL_NAME_SIZE];
  double rate;         // Samples per second; 0 samples every step.
  double latency;      // s from sampling to delivery.
  double position[3];  // Where it is mounted, body frame, m.
  double attitude[4];  // Quaternion w, x, y, z rotating the sensor's frame into the body frame.
};

// The built-in formats. Measurements are in the sensor's frame.
struct sim_sitl_imu {           // "imu/1"
  double specific_force[3];     // m/s². About (0, 0, -9.81) when level and at rest.
  double angular_velocity[3];   // rad/s.
};
struct sim_sitl_barometer {     // "barometer/1"
  double pressure;              // Pa
  double temperature;           // °C
};

enum sim_sitl_sensor_flags : uint32_t {
  SIM_SITL_RESET = 1u << 1,            // The simulation was reset since the last message.
  SIM_SITL_ON_GROUND = 1u << 2,        // Ground truth: something holds the vehicle up.
};

struct sim_sitl_ground_truth {
  double position[3];          // World frame, m.
  double velocity[3];          // World frame, m/s.
  double attitude[4];          // Quaternion w, x, y, z rotating body vectors into the world frame.
  double angular_velocity[3];  // Body frame, rad/s.
};

// Simulator -> flight controller, once per step. Followed by measurement_count
// measurements: each a struct sim_sitl_measurement, then its size bytes, padded with
// zeros to a multiple of 8. Read them with sim_sitl_read_measurement.
struct sim_sitl_sensors {
  struct sim_sitl_header header;
  uint32_t flags;              // enum sim_sitl_sensor_flags
  uint32_t measurement_count;  // Those delivered at this step, in the order of the sensors.
  uint64_t sequence;           // One higher each step; echo it in the answer.
  uint64_t time_ns;            // Simulation time of this step.
  double pilot[4];             // Roll, pitch, yaw and throttle sticks in [-1, 1].
  // The true state, for logging and evaluating estimators. Not meant for control.
  struct sim_sitl_ground_truth truth;
};

struct sim_sitl_measurement {
  uint32_t sensor;          // Its place among the sensors listed after the hello.
  uint32_t size;            // Bytes of the measurement, in its sensor's format.
  uint64_t sample_time_ns;  // When it was taken: this step's time, less the sensor's latency.
};

// Reads the measurement at *offset in a sim_sitl_sensors message of `size` bytes,
// copying its header to *measurement and pointing *data at its bytes, and moves
// *offset on to the next. Start with *offset = sizeof(struct sim_sitl_sensors).
// Returns false after the last, or if the message is malformed. Copy the bytes out
// (memcpy) into the format's struct to read them.
static inline bool sim_sitl_read_measurement(const unsigned char* message, size_t size, size_t* offset,
                                             struct sim_sitl_measurement* measurement,
                                             const unsigned char** data) {
  if (*offset > size || size - *offset < sizeof *measurement) {
    return false;
  }
  memcpy(measurement, message + *offset, sizeof *measurement);
  const size_t unpadded = measurement->size;
  const size_t padded = (unpadded + 7u) / 8u * 8u;
  if (size - *offset - sizeof *measurement < padded) {
    return false;
  }
  *data = message + *offset + sizeof *measurement;
  *offset += sizeof *measurement + padded;
  return true;
}

// Flight controller -> simulator, once per sim_sitl_sensors.
struct sim_sitl_actuators {
  struct sim_sitl_header header;
  uint32_t reserved[2];
  uint64_t sequence;                   // From the sim_sitl_sensors being answered.
  double motors[SIM_SITL_MAX_ROTORS];  // Normalized speed commands in [0, 1], in rotor order.
};

static_assert(sizeof(struct sim_sitl_hello) == 464, "unexpected padding in sim_sitl_hello");
static_assert(sizeof(struct sim_sitl_sensor) == 168, "unexpected padding in sim_sitl_sensor");
static_assert(sizeof(struct sim_sitl_imu) == 48, "unexpected padding in sim_sitl_imu");
static_assert(sizeof(struct sim_sitl_barometer) == 16, "unexpected padding in sim_sitl_barometer");
static_assert(sizeof(struct sim_sitl_sensors) == 168, "unexpected padding in sim_sitl_sensors");
static_assert(sizeof(struct sim_sitl_measurement) == 16, "unexpected padding in sim_sitl_measurement");
static_assert(sizeof(struct sim_sitl_actuators) == 120, "unexpected padding in sim_sitl_actuators");
static_assert(offsetof(struct sim_sitl_sensors, truth) == 64, "unexpected padding in sim_sitl_sensors");
