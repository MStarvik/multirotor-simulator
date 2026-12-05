# Vehicle and scene files

A **vehicle file** describes one vehicle: its body, rotors, collision shape and
sensors. A **scene file** places vehicles and obstacles in the world, and is what
`multirotor-sim --scene FILE` starts with. Both are XML, in the namespace
`urn:multirotor-sim:1`, which the root element must declare.

Frames and units follow the simulator's [conventions](../README.md#conventions):
SI units, angles in radians, world frame NED (so height is −z), body frame FRD,
colors in linear RGB. Lists of numbers are separated by spaces.

Reading is strict: an element or attribute the simulator doesn't know is an error,
as is an element in another namespace, which [modules](design.md#sensors) will
provide later. Errors name the file, the line and the element.

## Vehicle files

`vehicles/` has a quadrotor, a hexarotor and an octorotor, written by
`multirotor-sim-make-vehicle`, which writes a vehicle file for any symmetric frame:

```sh
./build/release/multirotor-sim-make-vehicle --rotors 6 --arm-length 0.3 --mass 1.5 --output hex.xml
```

A vehicle file has these elements, in any order:

```xml
<vehicle xmlns="urn:multirotor-sim:1">
  <body mass="1" inertia="0.011 0.011 0.021" linear_drag="0.1" angular_drag="0.003"/>
  <propulsion thrust_coefficient="4.9e-06" torque_coefficient="7.8e-08" max_rotor_speed="1000"
              motor_time_constant="0.03" propeller_radius="0.12"/>
  <rotor position="0.159 0.159 -0.03" spin="ccw"/>
  <!-- … one per rotor -->
  <collision>
    <box position="0 0 0" size="0.14 0.09 0.05"/>
    <cylinder position="0.159 0.159 -0.047" diameter="0.24" height="0.004"/>
    <!-- … -->
  </collision>
  <sensor type="imu" name="imu" accel_noise_density="0.00186" accel_bias_random_walk="0.006"
          gyro_noise_density="0.00018665" gyro_bias_random_walk="3.8785e-05"/>
  <sensor type="barometer" name="barometer" rate="50" noise_stddev="1.5" drift_random_walk="0.2"/>
</vehicle>
```

Positions are in the body frame, relative to the center of mass, which is the
vehicle's position in the world.

| Element | Attributes |
|---|---|
| `<body>`, exactly one | `mass` (kg) and `inertia` (principal moments about body x, y and z, kg m²); `linear_drag` (N per m/s) and `angular_drag` (N m per rad/s), default 0 |
| `<propulsion>`, exactly one, shared by all rotors | `thrust_coefficient` (k_T in thrust = k_T ω², N/(rad/s)²), `torque_coefficient` (k_Q in drag torque = k_Q ω², N m/(rad/s)²), `max_rotor_speed` (rad/s), `motor_time_constant` (s, first-order response to a speed command), `propeller_radius` (m) |
| `<rotor>`, 1 to 12, in the order the flight controller numbers its motors | `position`; `spin`: `cw` or `ccw`, seen from above |
| `<collision>`, exactly one | No attributes. Holds the shapes the vehicle collides with, `<box>` and `<cylinder>` elements |
| `<box>` | `size` (extents along its own x, y and z); `position` of its center, default `0 0 0`; `rpy`, its rotation as Z-Y-X Euler angles "roll pitch yaw", default `0 0 0` |
| `<cylinder>` | `diameter` and `height`, its axis along its own z; `position` and `rpy` as for a box |
| `<sensor type="imu">`, exactly one | `name`, optional; noise densities `accel_noise_density` (m/s²/√Hz), `accel_bias_random_walk` (m/s³/√Hz), `gyro_noise_density` (rad/s/√Hz), `gyro_bias_random_walk` (rad/s²/√Hz), default 0. It samples every step. |
| `<sensor type="barometer">`, exactly one | `name`, optional; `rate` (Hz); `noise_stddev` (Pa, white noise per sample), `drift_random_walk` (Pa/√s), `ground_altitude` (m above sea level at z = 0), default 0 |

Viewers don't draw the collision shape: until vehicles carry visual meshes, they
draw every vehicle as a generated frame with its rotors and propellers.

## Scene files

```xml
<scene xmlns="urn:multirotor-sim:1">
  <vehicle name="drone0" file="../vehicles/quadrotor.xml"/>
  <vehicle name="drone1" position="0 2.2 0" yaw="1.57">
    <!-- a vehicle file's elements, instead of a file -->
  </vehicle>
  <obstacle name="wall" shape="box" position="4 -3 0" size="6 0.3 2" color="0.8 0.45 0.2"/>
  <obstacle name="pole" shape="cylinder" position="3 2.5 0" diameter="0.4" height="4"/>
</scene>
```

| Element | Attributes |
|---|---|
| `<vehicle>` | `name`, unique among the vehicles: up to 32 letters, digits, `-`, `_` and `.`, not starting with `.`, since it names the vehicle's SITL socket; `position` where it starts, and where a reset puts it, default `0 0 0`, not below the ground (z ≤ 0); `yaw`, its heading clockwise from north, default 0; and either `file`, a vehicle file relative to the scene file, or a vehicle file's elements inside it |
| `<obstacle>` | `name`, unique among the obstacles and valid like a vehicle's; `shape`: `box` or `cylinder`; for a box, `size` (length along its heading, width and height), and for a cylinder `diameter` and `height`; `position` of the center of its base, default `0 0 0`; `yaw`, its heading clockwise from north, default 0; `color`, default grey |

A vehicle placed lower than its shape reaches is put on the ground, and one placed
inside an obstacle is lifted onto its top. `scenes/` has examples: `demo.xml` with
the vehicle the pilot flies by default, `three-vehicles.xml`, and `obstacles.xml`.
