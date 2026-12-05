# Vehicle and scene files

A **vehicle file** describes one vehicle: its body, rotors, collision shape and
sensors. A **scene file** places vehicles, obstacles and terrain in the world, and
is what `multirotor-sim --scene FILE` starts with. Both are XML, in the namespace
`urn:multirotor-sim:1`, which the root element must declare.

Frames and units follow the simulator's [conventions](../README.md#conventions):
SI units, angles in radians, world frame NED (so height is −z), body frame FRD,
colors in linear RGB. Lists of numbers are separated by spaces.

Reading is strict: an element or attribute the simulator doesn't know is an error,
as is an element in another namespace, which [modules](design.md#sensors) will
provide later. Errors name the file, the line and the element.

## Vehicle files

`vehicles/` has a quadrotor, a hexarotor and an octorotor and their meshes,
written by `multirotor-sim-make-vehicle`, which writes a vehicle file for any
symmetric frame, and with `--output`, its mesh next to it:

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
  <visual asset="quadrotor.glb"/>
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
| `<sensor>`, any number, at most 32 | `type`: `imu` or `barometer`; `name`, unique on the vehicle and valid like a vehicle's, default the type; `rate` (samples per second), default 0, which samples every step; `latency` (s from sampling to delivery), default 0; `position` where it is mounted, default `0 0 0`; `rpy`, how it is turned, as Z-Y-X Euler angles "roll pitch yaw" from the body frame, default `0 0 0`; and its type's own settings, below. Flight controllers get the sensors in this order. |
| `<sensor type="imu">` | Noise densities `accel_noise_density` (m/s²/√Hz), `accel_bias_random_walk` (m/s³/√Hz), `gyro_noise_density` (rad/s/√Hz), `gyro_bias_random_walk` (rad/s²/√Hz), default 0. It measures in its own frame; where it is mounted doesn't yet add the acceleration of turning about the center of mass. |
| `<sensor type="barometer">` | `noise_stddev` (Pa, white noise per sample), `drift_random_walk` (Pa/√s), `ground_altitude` (m above sea level at z = 0), default 0. It measures at the height it is mounted at. |
| `<visual>`, at most one | `asset`: a `.glb` file relative to the vehicle file, or an asset's name (`sha256:` and 64 hexadecimal digits) already added to the simulator; `scale` along the body axes, default `1 1 1`; `tint`, multiplying the mesh's colors, default `1 1 1` |

**How it looks** is up to its `<visual>`, a mesh in binary glTF (`.glb`), which
viewers draw in place of the vehicle; the simulator never reads it, and it doesn't
change what the vehicle collides with. glTF's +Z is the vehicle's forward, +Y its
up and +X its left, so a model made facing forward in a 3D modelling tool faces
forward in the simulator; its origin is the center of mass. Viewers draw the
triangles of its default scene, with vertex colors and materials' base colors, but
not textures. A vehicle without a `<visual>` is drawn as a frame made from its
rotors. `multirotor-sim-make-vehicle --output` writes such a frame's mesh next to
the vehicle file, as a starting point.

A vehicle sent to a running simulator (`multirotor-sim-ctl spawn --file`) names its
visual by the asset it was uploaded as, since the simulator can't read files on the
sender's machine; `multirotor-sim-ctl` uploads the mesh and rewrites the name
itself.

## Scene files

```xml
<scene xmlns="urn:multirotor-sim:1">
  <vehicle name="drone0" file="../vehicles/quadrotor.xml"/>
  <vehicle name="drone1" position="0 2.2 0" yaw="1.57">
    <!-- a vehicle file's elements, instead of a file -->
  </vehicle>
  <obstacle name="wall" shape="box" position="4 -3 0" size="6 0.3 2" color="0.8 0.45 0.2"/>
  <obstacle name="pole" shape="cylinder" position="3 2.5 0" diameter="0.4" height="4"/>
  <obstacle name="crate" shape="box" position="-2 1 0" size="0.5 0.5 0.5" mass="3"/>
  <terrain file="hills.txt" size="24 24" center="4 16"/>
</scene>
```

| Element | Attributes |
|---|---|
| `<vehicle>` | `name`, unique among the vehicles: up to 32 letters, digits, `-`, `_` and `.`, not starting with `.`, since it names the vehicle's SITL socket; `position` where it starts, and where a reset puts it, default `0 0 0`, not below the ground (z ≤ 0); `yaw`, its heading clockwise from north, default 0; and either `file`, a vehicle file relative to the scene file, or a vehicle file's elements inside it |
| `<obstacle>` | `name`, unique among the obstacles and valid like a vehicle's; `shape`: `box` or `cylinder`; for a box, `size` (length along its heading, width and height), and for a cylinder `diameter` and `height`; `position` of the center of its base, default `0 0 0`; `yaw`, its heading clockwise from north, default 0; `color`, default grey; `mass` (kg), default 0 |
| `<terrain>`, at most one | `file`, a height file relative to the scene file; `size`, the distance from its first row to its last (north to south) and from its first column to its last (west to east), m; `center`, north and east of the middle of the grid, default `0 0`; `color`, default a sandy brown |

A vehicle placed lower than its shape reaches is put on the ground, and one placed
inside an obstacle or the terrain is lifted onto it. `scenes/` has examples:
`demo.xml` with the vehicle the pilot flies by default, `three-vehicles.xml`,
`obstacles.xml`, and `terrain.xml` with hills and pushable crates.

### Pushable obstacles

An obstacle with a `mass` of 0, the default, is fixed where it is placed. One with
more is pushable: vehicles and other pushable obstacles push it about, and it falls
and topples under gravity. It is a solid of uniform density, with the inertia that
follows from its shape and mass, and the same friction as everything else. Its
`position` is where it starts, and a reset puts it back there, at rest, so a run
after a reset repeats the one before. Placing a pushable obstacle again, under the
same name, puts it at its new place, at rest.

A pushable obstacle placed partly below the ground is put on the ground, and one
placed inside another obstacle or the terrain is lifted onto it, so obstacles
placed at the same spot stack, the one placed last on top.

### Terrain

Terrain is uneven ground: a grid of heights, with flat triangles between them, each
grid cell split along the diagonal from its south-west corner to its north-east
one. Vehicles and pushable obstacles collide with it as with the ground.

The terrain lies on the ground plane, which stays everywhere as a floor under it:
heights are meters above z = 0, and can't be negative. Beyond the terrain's edges
the ground is flat at z = 0, so a height of 0 still means landed there, and nothing
can fall off the edge of the terrain into a void. Terrain that went below the
ground would need a hole cut in the plane under it, which the physics can't do with
a plane; hills on a flat world cover what vehicles need, and a valley is the ground
between hills. Let a grid's edges fall to 0 to meet the ground without a step.

A **height file** is text: one row of the grid per line, from the north, each a
list of heights in meters separated by spaces, from the west. All rows have the
same number of heights. Blank lines and lines starting with `#` are skipped. A grid
has 2 to 256 rows and columns, and the heights are spaced evenly over the
`<terrain>`'s `size`:

```
# 3 rows, north to south, of 4 heights, west to east.
0 0.5 1.0 0.5
0 1.0 2.0 1.0
0 0.5 1.0 0.5
```

Viewers draw the terrain in its color, but not where it lies flat on the ground,
which they already draw.
