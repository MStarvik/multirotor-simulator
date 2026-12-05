# SITL protocol

Defined in [`protocol/multirotor_sim/sitl.h`](../protocol/multirotor_sim/sitl.h),
which C and C++ clients include directly.

Frames and units follow the simulator's [conventions](../README.md#conventions):
SI units, world frame NED, body frame FRD.

**Transport.** A UNIX domain socket of type `SOCK_SEQPACKET` per vehicle, at
`<socket dir>/vehicles/<vehicle name>.sock`, where the socket directory is
`$XDG_RUNTIME_DIR/multirotor-sim/<instance>` by default (see
[Several vehicles and simulators](../README.md#several-vehicles-and-simulators)).
Every `send()` is one complete message, so no framing is needed; no message is
larger than `SIM_SITL_MAX_MESSAGE_SIZE` (64 KiB), so receive into a buffer that
large. The simulator
serves one flight controller at a time per vehicle. Messages are plain structs in
native byte order, since both ends share a machine. The headers `static_assert`
their sizes to catch layout differences.

**Lockstep.** The simulator drives the exchange, one round trip per step:

```
simulator                               flight controller
    │ ── sim_sitl_hello + sensors ────────────▶ │   once, on connect
    │ ── sim_sitl_sensors (sequence n) ───────▶ │
    │ ◀────────────── sim_sitl_actuators (n) ── │
    │    applies the commands, steps 1 ms        │
    │ ── sim_sitl_sensors (sequence n+1) ─────▶ │
    ⋮                                           ⋮
```

Simulated time advances only when the flight controller answers, and with several
vehicles, only when all of their flight controllers have. A slow, paused or
debugged flight controller therefore pauses the simulation rather than falling
behind it. If a flight controller disconnects, the simulation holds where it is
until one connects again, and the newcomer is sent the hello and then the current
step. While the simulation is paused, a flight controller that connects is sent the
hello straight away, and the current step once the simulation resumes. Vehicles can also be added and removed while the simulator runs (see the
[simulator protocol](sim-protocol.md)); when a vehicle is removed, its socket
closes, and `recv()` returns 0 as when the simulator exits.

Every message starts with `struct sim_sitl_header { uint32_t type; uint32_t version; }`,
where `version` is `SIM_SITL_PROTOCOL_VERSION` (1).

**`sim_sitl_hello`** (simulator → flight controller, 464 bytes, followed by
`sensor_count` `sim_sitl_sensor`): describes the simulated vehicle. A flight
controller with its own vehicle configuration may ignore it, but must order its
motor outputs as the rotors are listed here.

| Field | Meaning |
|---|---|
| `rotor_count` | Number of rotors (at most 12) |
| `sensor_count` | Number of sensors listed after the hello (at most 32) |
| `step_ns` | Simulation step, ns |
| `mass`, `inertia[3]` | kg; principal moments about body x, y, z, kg m² |
| `thrust_coefficient`, `torque_coefficient` | k_T, k_Q: thrust = k_T ω², drag torque = k_Q ω² |
| `max_rotor_speed` | ω at motor command 1, rad/s |
| `rotors[i].position[3]`, `rotors[i].spin` | Body-frame position; +1 if clockwise seen from above, −1 if counter-clockwise |

**`sim_sitl_sensor`** (168 bytes each): one of the vehicle's sensors, as its
[vehicle file](files.md#vehicle-files) declares it. Measurements name a sensor by
its place in this list.

| Field | Meaning |
|---|---|
| `name` | Unique on the vehicle, NUL-padded |
| `type` | What it is: `imu` or `barometer` |
| `format` | How its measurements are laid out: `imu/1` (`sim_sitl_imu`) or `barometer/1` (`sim_sitl_barometer`). A flight controller ignores measurements in formats it doesn't know. |
| `rate` | Samples per second; 0 samples every step |
| `latency` | Seconds from sampling to delivery |
| `position[3]`, `attitude[4]` | Where and how it is mounted: body-frame position, and the quaternion rotating its frame into the body frame |

**`sim_sitl_sensors`** (simulator → flight controller, 168 bytes, every step,
followed by `measurement_count` measurements):

| Field | Meaning |
|---|---|
| `flags` | `SIM_SITL_RESET`: the simulation was reset since the previous message. `SIM_SITL_ON_GROUND`: ground truth, like `truth`; the vehicle touches something that holds it up, such as the ground. |
| `measurement_count` | Measurements delivered at this step, which follow |
| `sequence` | Increases by one per step; echo it in the answer |
| `time_ns` | Simulation time of this step |
| `pilot[4]` | Roll, pitch, yaw, throttle sticks from the viewer, in [−1, 1] |
| `truth` | True position, velocity, attitude and angular velocity, for logging and evaluating estimators, not for control |

Each measurement is a `sim_sitl_measurement` (16 bytes: `sensor`, its place in the
hello's list; `size`; `sample_time_ns`, when it was taken), followed by `size`
bytes in the sensor's format, padded with zeros to a multiple of 8.
`sim_sitl_read_measurement()` in the header walks them. A sensor is sampled at the
first step at or after each of its sample times, and its measurement delivered at
the first step at or after that time plus its latency, so a step carries the
measurements of the sensors that are due, in the order of the list, and some steps
carry none. Measurements are in the sensor's own frame:

- **`imu/1`**, `sim_sitl_imu` (48 bytes): `specific_force[3]`, m/s², about
  (0, 0, −9.81) when level and at rest; `angular_velocity[3]`, rad/s. With white
  noise and a random-walk bias. Where the IMU is mounted doesn't yet add the
  acceleration of turning about the center of mass, only how it is turned.
- **`barometer/1`**, `sim_sitl_barometer` (16 bytes): `pressure`, Pa, and
  `temperature`, °C, from the standard atmosphere at the height it is mounted at,
  with noise and a slow drift.

**`sim_sitl_actuators`** (flight controller → simulator, 120 bytes, once per
`sim_sitl_sensors`):

| Field | Meaning |
|---|---|
| `sequence` | The `sequence` of the sensor message being answered |
| `motors[12]` | Normalized rotor speed commands in [0, 1], in hello rotor order; command u requests ω = u · `max_rotor_speed` |

An answer of the wrong size or type, protocol version, or sequence number makes
the simulator drop the connection and wait for a new one.

A minimal flight controller loop, reading the gyroscope of the first IMU:

```c
int fd = socket(AF_UNIX, SOCK_SEQPACKET, 0);
connect(fd, (struct sockaddr*)&address, sizeof address);  // <socket dir>/vehicles/<name>.sock

static unsigned char message[SIM_SITL_MAX_MESSAGE_SIZE];
recv(fd, message, sizeof message, 0);
struct sim_sitl_hello vehicle;
memcpy(&vehicle, message, sizeof vehicle);
uint32_t imu = UINT32_MAX;
for (uint32_t i = 0; i < vehicle.sensor_count; ++i) {
  struct sim_sitl_sensor sensor;
  memcpy(&sensor, message + sizeof vehicle + i * sizeof sensor, sizeof sensor);
  if (imu == UINT32_MAX && strcmp(sensor.format, "imu/1") == 0) {
    imu = i;
  }
}

ssize_t length;
while ((length = recv(fd, message, sizeof message, 0)) >= (ssize_t)sizeof(struct sim_sitl_sensors)) {
  struct sim_sitl_sensors sensors;
  memcpy(&sensors, message, sizeof sensors);
  size_t offset = sizeof sensors;
  struct sim_sitl_measurement measurement;
  const unsigned char* data;
  while (sim_sitl_read_measurement(message, length, &offset, &measurement, &data)) {
    if (measurement.sensor == imu) {
      struct sim_sitl_imu reading;
      memcpy(&reading, data, sizeof reading);
      update_rates(reading.angular_velocity);
    }
  }
  struct sim_sitl_actuators out = {
      .header = {.type = SIM_SITL_ACTUATORS, .version = SIM_SITL_PROTOCOL_VERSION},
      .sequence = sensors.sequence,
  };
  run_flight_controller(&sensors, out.motors);
  send(fd, &out, sizeof out, MSG_NOSIGNAL);
}
// recv() returning 0 means the simulator ended the run.
```

`examples/sitl_client.c` is a complete one.
