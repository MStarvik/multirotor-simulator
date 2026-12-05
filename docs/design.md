# Design: scenes, assets, snapshots and sensors

This is a plan, not a description of the simulator as it is. It records where the
simulator is heading and why, so that each step can be built without reopening the
decisions behind it. The [build order](#build-order) says what comes first; as each
step lands, its part moves into the README and the protocol docs. The vehicle and
scene files have landed, and are described in [files.md](files.md), as have
pushable obstacles and terrain; so have the snapshots, objects and assets,
described in [sim-protocol.md](sim-protocol.md#objects-and-assets), and the
sensors, described in [sitl-protocol.md](sitl-protocol.md).

## Principles

- **The simulation cares about collision, viewers about looks.** Every object has a
  collision model, which the simulator uses, and a visual mesh, which viewers use.
  Neither needs the other's.
- **The simulator is opaque to what it only passes on.** It stores and hands out
  visual meshes without parsing them, and routes sensor measurements without
  knowing their layout. It only understands what it needs for physics, timing and
  routing.
- **Files describe concrete things.** A vehicle file says where each rotor is, not
  "a hexacopter with 0.2 m arms". Parametric shorthand is a separate tool that
  writes concrete files.
- **One mechanism, no special cases.** Built-in sensors use the same interface as
  sensors from modules; built-in shapes are assets like any other.
- **Nothing that only watches can slow the simulation, unless it asks to.** Viewers
  never hold it back. A consumer that must see every sample it asked for (a
  recorder, a camera's renderer) opts into holding it back, the way flight
  controllers already do.

## Vehicle and scene files

Vehicles and scenes are described in XML, in our own format. It borrows its shape
from SDFormat (separate visual and collision, sensors with types, files included
into a world) but follows the simulator's conventions: SI units, radians, world
frame NED and body frame FRD, linear RGB colors. SDFormat itself is z-up, has no
vocabulary for rotors and motors, and comes with a large library stack.

The core format has the namespace `urn:multirotor-sim:1`. Modules extend it with
elements in namespaces of their own. An element in a namespace that no module
claims is an error, so typos and missing modules are caught when a file is loaded.

A vehicle file:

```xml
<vehicle xmlns="urn:multirotor-sim:1">
  <body mass="1" inertia="0.011 0.011 0.021" linear_drag="0.1" angular_drag="0.003"/>
  <propulsion thrust_coefficient="4.9e-6" torque_coefficient="7.8e-8"
              max_rotor_speed="1000" motor_time_constant="0.03" propeller_radius="0.12"/>
  <rotor position="0.159 0.159 -0.03" spin="ccw"/>
  <rotor position="-0.159 0.159 -0.03" spin="cw"/>
  <!-- … -->
  <collision>
    <box position="0 0 0" size="0.14 0.09 0.05"/>
    <box position="0.08 0.08 -0.015" rpy="0 0 0.785" size="0.225 0.016 0.016"/>
    <cylinder position="0.159 0.159 -0.047" diameter="0.24" height="0.004"/>
    <!-- … -->
  </collision>
  <visual asset="quadrotor.glb"/>  <!-- not yet -->
  <sensor type="imu" name="imu" … />
  <sensor type="barometer" name="barometer" rate="50" … />
</vehicle>
```

Positions in a vehicle file are in the body frame, relative to the center of mass.
A scene places vehicles and obstacles in the world:

```xml
<scene xmlns="urn:multirotor-sim:1">
  <vehicle name="drone0" file="../vehicles/quadrotor.xml" position="0 0 0" yaw="0"/>
  <vehicle name="drone1" position="0 2 0">
    <!-- a vehicle's elements inline, instead of a file -->
  </vehicle>
  <obstacle name="wall" shape="box" position="5 0 0" size="0.3 6 3" color="1 0.5 0"/>
  <obstacle name="crate" shape="box" position="2 0 0" size="0.5 0.5 0.5" mass="3"/>
  <terrain file="field.txt" size="40 40"/>
</scene>
```

The simulator is started with a scene (`--scene FILE`), and vehicles are also
spawned into a running simulator from a vehicle file or its text.
`SIM_CTL_SPAWN_VEHICLE` carries a name, a start pose and the vehicle's XML. There
are no vehicle options on the simulator's command line.

Files are parsed with pugixml. The simulator checks the core elements; each module
checks its own elements, handed to it when a vehicle using them is spawned, and
answers with an error naming the element and attribute. Modules may ship an XSD or
RELAX NG schema for editors, but their own check is the one that counts.

### Generating vehicles

`multirotor-sim-make-vehicle` writes a vehicle file from a rotor count, arm length
and mass, with collision shapes and sensors filled in, and later will write a
matching mesh. `multirotor-sim-ctl spawn --rotors 6` and the MCP server's
`spawn_vehicle` generate vehicles the same way, in the XML they send.

## Assets

Visual meshes are **assets**: binary glTF (`.glb`), named by a hash of their
contents. The format fixes one rotation from glTF's axes (+Y up, +Z forward) to the
body frame FRD, so authors don't need to think about NED. Named nodes can be bound
to animation channels, such as propellers to rotor speeds.

The simulator stores assets without parsing them and hands them to viewers:

- An uploader writes an asset into a memfd, seals it (`F_SEAL_WRITE`,
  `F_SEAL_SHRINK`, `F_SEAL_GROW`) and passes it with `SCM_RIGHTS` in
  `SIM_CTL_SET_ASSET`. The simulator checks the seals, hashes the contents and keeps
  the memfd.
- A viewer asks with `SIM_CTL_GET_ASSET` and gets the same memfd back, which it maps
  read-only. Nothing is copied, nothing can change underneath it, and the size of an
  asset is not limited by the socket's message size.
- Viewers cache assets by hash, so uploading or fetching the same mesh twice costs
  nothing.
- The simulator keeps an asset while any object uses it, and for a short while
  after, so that removing and re-adding an object doesn't upload it again.

The simulator makes assets for its built-in shapes when it starts: a unit box and a
unit cylinder, scaled and tinted per object, and a mesh for each generated vehicle
until the generator writes them. Viewers then draw everything the same way: an
asset with a pose, a scale and a tint.

Collision models are not assets. They are part of the vehicle and scene files, in
a form the simulator understands: primitives, then convex hulls and triangle
meshes, which it turns into Jolt shapes. The simulator never derives a collision
model from a visual mesh.

## Objects

Vehicles and obstacles become **objects** in one scene, which viewers are sent over
the socket whenever it changes, with a version that increases with every change.
Each object has an id, a name, a kind (vehicle, fixed obstacle, pushable, scripted),
its visual (asset, scale, tint), and either a fixed pose or a slot in the
snapshots. A vehicle also carries what viewers show about it today, such as whether
its flight controller is connected. Drawings stay as they are.

## Snapshots

The poses of moving objects are shared through **snapshots** in shared memory,
leased the way video frames are in camera pipelines and in iceoryx.

- The simulator owns a pool of snapshot buffers in a memfd, which consumers map
  read-only (sealed with `F_SEAL_FUTURE_WRITE`). A snapshot holds the simulation
  time, flags, the poses of every slot and their animation channels, and refers to
  an immutable scene buffer, so poses and the scene they belong to always arrive
  together.
- Each consumer has a small control region of its own, which it writes: the
  snapshots it holds and its requests. A buffer is free when it isn't the latest,
  isn't being written, and no control region holds it. When a consumer disconnects,
  its control region is cleared and its buffers are free again. The simulator treats
  control regions as untrusted.
- A consumer **leases** a snapshot by writing its index into its control region and
  checking that it is still the latest. It reads it for as long as it likes, without
  retries, and releases it by clearing the index. A Vulkan viewer can import the
  mapped buffer and read poses from it directly, releasing it when the frame that
  used it has finished.

The simulator steps far more often than any consumer looks, so it doesn't publish
every step. It publishes **on request**:

- A viewer asks for "the next step" when it starts a frame. After each step the
  simulator checks for requests, and publishes one snapshot for everyone who asked.
  It also answers while paused or waiting for a flight controller, so viewers never
  freeze.
- A consumer that must see every sample asks for **simulated times**: "the first
  step at or after t". It keeps a few future times queued in its control region,
  which work as credit: the simulator only waits when it is about to pass the last
  time a reliable consumer has asked for without knowing the next one, or when that
  consumer's unreleased snapshots fill its share of the pool. Sampling by simulated
  time keeps runs deterministic, however fast the consumer is.

Each consumer may hold a limited number of snapshots, and the pool is sized from
those limits, never from the step rate. A viewer can't make the simulator wait; at
worst it holds its own share of the pool.

## Sensors

Sensors are declared in the vehicle file as `<sensor type="…" name="…">`, with a
mount pose, a rate and a latency, which the simulator uses to schedule them, and
the sensor's own settings, which it hands on.

Built-in sensors (IMU, barometer, and later magnetometer, GPS and rangefinder) and
sensors from modules use the same interface. Built-in ones are compiled into the
simulator; module ones run in executables the simulator starts. There is no plugin
library loaded into the simulator: a cheap sensor from a module costs a wakeup per
sample, and one that needs to be cheaper can become built in.

A **module** has a manifest in a search path, naming its sensor types, the XML
namespace of their settings, the format of their measurements, the executable, and
what it needs from the simulator:

- `vehicle_truth`: the true state of the vehicle it is mounted on;
- `visual_scene`: the scene and its assets, for rendering;
- `collision_queries`: ray and shape casts against the simulation's collision world,
  answered against the step being sampled, for rangefinders and lidars.

The simulator starts each module once, serving every sensor of its types, connected
by an inherited `socketpair` and killed with the simulator (`PR_SET_PDEATHSIG`). If
a module fails, the simulation pauses with an error rather than running without its
sensors. Each sensor gets its own seed, derived from the simulation's seed, the
vehicle's name and the sensor's name, and is seeded again on reset.

The simulator samples each sensor at the first step at or after each sample time,
and delivers the measurement at that time plus the sensor's latency, waiting for it
if it isn't ready. The SITL protocol gets one generic sensor message: the sensor,
the time it sampled, its format and version, and the measurement, either inline or
as a lease on a buffer in the module's pool. A flight controller is told which
sensors it has when it connects, and only needs the headers of the formats it uses.
The fixed IMU and barometer fields of `sim_sitl_sensors` become formats like any
other.

### Cameras

A camera is a sensor from a module: a renderer that reuses the recorder's offscreen
renderer. For each step the simulator samples cameras at, it publishes a snapshot
tagged with the cameras to render. The renderer renders them all, adds lens effects
and noise from its seeds, writes the images into its own buffer pool, and tells the
simulator which buffer holds which image. The simulator delivers each image to the
camera's consumer at its sample time plus its latency, so the latency is also the
renderer's time to render. For GPU consumers the pool can be dmabufs exported from
Vulkan, imported without a copy; CPU consumers get memfds. When a consumer holds
on to images, the renderer runs out of buffers and waits, and with it the
simulator.

Cameras that viewers show are not sensors: they stay the viewers' own.

## Build order

1. **Vehicle and scene files** (done). The XML format for vehicles (body,
   propulsion, rotors, collision shapes, the IMU and barometer) and scenes
   (vehicles and obstacles); the generator; `--scene`, replacing the simulator's
   vehicle options; spawning from XML. Viewers keep drawing vehicles from their
   rotors until assets exist.
2. **Snapshots** (done) for the vehicles and obstacles there are, replacing
   `SIM_CTL_GET_STATE` in viewers. Not yet: scene buffers (the vehicles and
   obstacles still come over the socket, matched by version), reliable consumers
   asking for simulated times, and viewers importing buffers into Vulkan.
3. **Objects and assets** (done): one scene of objects (`SIM_VIEW_OBJECTS`, in
   place of separate messages for vehicles, obstacles and terrain), built-in
   assets, uploaded meshes (`SIM_CTL_SET_ASSET`, `SIM_CTL_GET_ASSET`), `<visual>` in
   vehicle files, and viewers and the recorder drawing assets. Not yet: assets are
   kept as long as the simulator rather than dropped once unused, viewers keep them
   in memory rather than on disk, nodes aren't bound to animation channels, and
   obstacles can't have meshes of their own.
4. **Sensors** (done): the sensor interface, the IMU and barometer moved onto it,
   any number of sensors per vehicle with a rate, latency and mounting each,
   seeded by vehicle and sensor name, and the generic sensor message: the hello
   lists the sensors and their formats, and each step carries the measurements
   delivered at it. Not yet: measurements as leases on a module's buffers, and an
   IMU's position adding the acceleration of turning.
5. **Modules**, starting with the camera renderer.
6. **Pushable and scripted obstacles, and terrain.** Pushable obstacles (a `mass`
   on `<obstacle>`, their poses in snapshots) and terrain from height files
   (`<terrain>`, drawn from an asset the simulator makes) are done. Scripted
   obstacles remain.

## Open questions

- Whether the recorder becomes a reliable consumer of a running simulator, or keeps
  running its own.
- How scripted obstacles are scripted: from a file, or by a client moving them each
  step.
- Saving the running simulation as a scene file.
