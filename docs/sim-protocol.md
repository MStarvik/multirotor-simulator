# Simulator protocol

Defined in [`protocol/multirotor_sim/sim.h`](../protocol/multirotor_sim/sim.h). Any
process, including a flight controller, can use the simulator socket to draw in the
viewers (position setpoints, planned trajectories, flown paths and so on) and to
control the simulation (pause, reset, speed, stick inputs, adding and removing
vehicles and obstacles). Viewers use it to follow the simulation. `multirotor-sim-ctl` sends
requests from the command line.

Frames and units follow the simulator's [conventions](../README.md#conventions):
SI units, world frame NED, body frame FRD.

**Transport.** A UNIX domain socket of type `SOCK_SEQPACKET` at
`<socket dir>/sim.sock`, one per simulator. It exists for as long as the simulator
runs, and the simulator creates it before the SITL sockets, so a flight controller
always finds it once its SITL socket has accepted it. Any number of clients may
connect, and any client may send any message.

Every message starts with
`struct sim_header { uint32_t type; uint32_t version; uint32_t id; uint32_t reserved; }`,
where `version` is `SIM_PROTOCOL_VERSION` (1). Malformed messages are dropped with a
message on the simulator's stderr, or, for requests that ask for a reply, refused
with `SIM_INVALID`.

## Drawings

Drawings are never answered. Send them with `MSG_DONTWAIT` and drop messages that
would block, so that drawing can never stall a flight controller, and through it the
simulation. The simulator reads the socket on its own thread, so this only matters
when it falls far behind.

Drawings are identified by `header.id`, chosen by the client. Each connection has
its own ids, so flight controllers of different vehicles can use the same ones
without clashing. Sending a drawing with an id that is in use replaces it, so moving
a setpoint means sending it again. Drawings stay until removed, cleared, or until
the connection that sent them closes, so a client must stay connected for as long
as its drawings should show. Positions are in the world frame (NED, so height is
−z), in meters; colors are linear RGB in [0, 1].

| Type | Message | Effect |
|---|---|---|
| `SIM_VIZ_MARKER` | `sim_viz_marker` (48 bytes): `position[3]`, `color[3]`, `size` (diameter, m) | A point such as a setpoint: a diamond with a line down to the ground |
| `SIM_VIZ_PATH` | `sim_viz_path` (40 bytes): `color[3]`, `width` (m), `point_count`; then `point_count` × 3 floats | A polyline such as a trajectory, at most 4096 points |
| `SIM_VIZ_REMOVE` | header only | Removes this client's drawing with `header.id` |
| `SIM_VIZ_CLEAR` | header only | Removes all of this client's drawings |

Example, drawing a setpoint 2 m above the origin:

```c
struct sim_viz_marker marker = {
    .header = {.type = SIM_VIZ_MARKER, .version = SIM_PROTOCOL_VERSION, .id = 1},
    .position = {0.0f, 0.0f, -2.0f},
    .color = {1.0f, 0.8f, 0.1f},
    .size = 0.15f,
};
send(fd, &marker, sizeof marker, MSG_DONTWAIT | MSG_NOSIGNAL);
```

## Requests

Requests change the simulation. Each is answered with a `sim_ctl_reply` (136 bytes)
whose `header.id` is the request's, unless the request's `header.id` is 0, which
asks for no reply. Match replies to requests by id: a request that is refused
straight away can be answered before an earlier one that is still being applied. A
client that asks for replies must read them, or they are dropped once its receive
buffer is full.

The reply's `status` is `SIM_OK`, or why the request failed: `SIM_INVALID`
(malformed, or invalid values), `SIM_NOT_FOUND` (no such vehicle), `SIM_EXISTS`
(a vehicle with that name exists), `SIM_UNSUPPORTED` (this simulator can't do that)
or `SIM_FAILED`. Its `message` explains a failure.

Vehicles are named by a `char[32]` holding the vehicle's name, padded with NUL
bytes.

| Type | Message | Effect |
|---|---|---|
| `SIM_CTL_PAUSE` | `sim_ctl_pause` (24 bytes): `paused` (1 or 0) | Pauses or resumes the simulation |
| `SIM_CTL_RESET` | header only | Puts every vehicle and pushable obstacle back where it started, and simulation time back to 0 |
| `SIM_CTL_SET_SPEED` | `sim_ctl_set_speed` (24 bytes): `speed` | Speed relative to real time. `SIM_UNSUPPORTED` for a simulator that isn't paced to the clock, such as one started with `--unpaced`. |
| `SIM_CTL_PILOT_INPUT` | `sim_ctl_pilot_input` (80 bytes): `vehicle`, `sticks[4]` | Roll, pitch, yaw and throttle sticks in [−1, 1] for a vehicle's flight controller, which gets them in `sim_sitl_sensors.pilot`, until replaced. `multirotor-sim-pilot` flies with them. |
| `SIM_CTL_SPAWN_VEHICLE` | `sim_ctl_spawn_vehicle` (88 bytes): `name`, `position[3]`, `yaw`, `vehicle_size`; then `vehicle_size` bytes of a vehicle file | Adds a vehicle, which stays until removed (also after the client disconnects). See below. |
| `SIM_CTL_REMOVE_VEHICLE` | `sim_ctl_remove_vehicle` (48 bytes): `name` | Removes a vehicle. If it had an external flight controller, that sees its SITL socket close. |
| `SIM_CTL_SET_OBSTACLE` | `sim_ctl_set_obstacle` (136 bytes): a `sim_obstacle` | Adds an obstacle, or replaces the one with the same name, which is how to move one. See below. |
| `SIM_CTL_REMOVE_OBSTACLE` | `sim_ctl_remove_obstacle` (48 bytes): `name` | Removes an obstacle |

A request's effect can be seen as soon as its reply is sent: a `SIM_CTL_GET_SCENE`
or `SIM_CTL_GET_STATE` sent after the reply arrives sees it.

**Spawning.** A spawned vehicle is described by the [vehicle file](files.md) that
follows the message: its XML, at most 64 KiB (`SIM_MAX_VEHICLE_FILE_SIZE`). An
invalid file is refused with `SIM_INVALID`, and a message saying where it is wrong.
The vehicle starts at `position` (world frame; `z` ≤ 0, since down is positive)
with heading `yaw` (radians clockwise from north), and a reset puts it back there.
Its name must be unique and valid as a file name: up to 32 letters, digits, `-`,
`_` and `.`, not starting with `.`. A vehicle file sent this way names its visual
mesh by an asset's name, `sha256:` and 64 hexadecimal digits, of an asset added
first with `SIM_CTL_SET_ASSET` (see [Objects and assets](#objects-and-assets)). `multirotor-sim-ctl spawn` sends a vehicle file,
or one it generates like `multirotor-sim-make-vehicle`.

Its flight controller connects to `<socket dir>/vehicles/<name>.sock`, which
exists once the reply is sent. Like every vehicle, it holds the whole simulation
until its flight controller connects.

**Obstacles** are boxes and upright cylinders that stay until removed (also after
the client that added them disconnects). Vehicles collide with them; a vehicle
found inside one, when either is placed or on reset, is lifted onto its top. A
`sim_obstacle` (120 bytes) has a `name`, unique among obstacles and valid like a
vehicle's; a `shape` (`SIM_OBSTACLE_BOX` or `SIM_OBSTACLE_CYLINDER`); the
`position[3]` of the center of its base; its `size[3]`, which for a box is its
length along its heading, width and height, and for a cylinder its diameter, an
unused value and its height; a `yaw` (radians clockwise from north); a `mass` (kg);
and a linear RGB `color[3]`. There can be at most 1024.

An obstacle with a `mass` of 0 is fixed in place. One with more is
[pushable](files.md#pushable-obstacles): vehicles push it about and it falls. Its
`position` and `yaw` are where it starts, and where a reset puts it back; setting
it again puts it at its new place, at rest. The `sim_obstacle`s the simulator sends
say where obstacles were placed, not where pushable ones have been pushed to.

Example, pausing and checking the answer:

```c
struct sim_ctl_pause pause = {
    .header = {.type = SIM_CTL_PAUSE, .version = SIM_PROTOCOL_VERSION, .id = 1},
    .paused = 1,
};
send(fd, &pause, sizeof pause, MSG_NOSIGNAL);

struct sim_ctl_reply reply;
recv(fd, &reply, sizeof reply, 0);
if (reply.status != SIM_OK) {
  fprintf(stderr, "could not pause: %s\n", reply.message);
}
```

## Viewing

A viewer sends `SIM_CTL_SUBSCRIBE` (header only) once, and from then on is sent what
it needs to show the simulation:

- **`SIM_VIEW_OBJECTS`**: `sim_view_objects` (40 bytes: `roster_version`,
  `obstacles_version`, `count`), followed by `count` `sim_view_object` (168 bytes
  each). Everything there is to see, right after subscribing and whenever something
  comes, goes or changes: the vehicles, then the obstacles, then the terrain if
  there is any. See [Objects and assets](#objects-and-assets).
- **Drawings**: everyone's, as `SIM_VIZ_MARKER`, `SIM_VIZ_PATH` and `SIM_VIZ_REMOVE`
  messages like the ones clients send, but with `header.id` chosen by the simulator,
  unique among all clients' drawings. Right after subscribing, every drawing there
  is; then whatever changes.
- **`SIM_VIEW_SNAPSHOTS`**: `sim_view_snapshots` (32 bytes: `pool_size`,
  `control_size`), once, right after subscribing, with two file descriptors
  attached (`SCM_RIGHTS`): the snapshot pool and the subscriber's own control
  region. See [Snapshots](#snapshots). A simulator serves up to 64 subscribers this
  way; one beyond that isn't sent it, and asks for the state with
  `SIM_CTL_GET_STATE` instead.

The simulator never waits for a subscriber. It sends the latest objects and
drawings when the subscriber's socket has room, so a slow subscriber skips changes
but catches up as soon as it reads again.

Any client can ask for the state of the vehicles with `SIM_CTL_GET_STATE` (header
only), which is always answered with `SIM_VIEW_STATE`, carrying the request's
`header.id`: `sim_view_state` (48 bytes: `roster_version`, `time`,
`real_time_factor`, `flags`, `count`), followed by `count`
`sim_view_vehicle_state` (64 bytes each: `position[3]`, `attitude[4]`, `flags`).
The vehicles are in the order of the vehicles of the `SIM_VIEW_OBJECTS` with the same
`roster_version`, which a subscriber always gets first. `flags` has
`SIM_VIEW_PAUSED` for the simulation, and for each vehicle `SIM_VIEW_CONNECTED`
while its flight controller is connected and `SIM_VIEW_WAITING` while it hasn't
answered the current step. `multirotor-sim-viewer` uses snapshots instead when it
has them.

Any client can also ask for everything at once with `SIM_CTL_GET_SCENE` (header
only), without subscribing. It is answered with `SIM_VIEW_SCENE`, carrying the
request's `header.id`: `sim_view_scene` (56 bytes: `roster_version`, `time`,
`real_time_factor`, `flags`, `vehicle_count`, `obstacle_count`), followed by
`vehicle_count` `sim_view_scene_vehicle` (144 bytes each: `name`, `rotor_count`,
`flags` as in the state, `arm_length`, `mass`, the `start_position[3]` and
`start_yaw` a reset puts it back to, and its current `position[3]` and
`attitude[4]`), then `obstacle_count` `sim_obstacle`. The whole answer is at most
about 160 KB, so receive it into a buffer that large. `multirotor-sim-ctl status`
prints it. The simulation is waiting rather than running when it isn't paused and a
vehicle has no flight controller connected, or is waiting for its answer.

## Objects and assets

Viewers draw everything the same way: each **object** is an **asset**, a visual
mesh, in the object's own frame, scaled, tinted and placed at its pose. A
`sim_view_object` has the object's `name`; its `kind` (`SIM_OBJECT_VEHICLE`,
`SIM_OBJECT_OBSTACLE` or `SIM_OBJECT_TERRAIN`); its `index`, its place among the
vehicles or obstacles of snapshots and states; its `asset`; the `scale[3]` along
its own axes and the `tint[3]` that multiplies the asset's colors; and the
`position[3]` and `attitude[4]` it is at until a snapshot or state says otherwise,
which for terrain is always.

Assets are binary glTF 2.0 (`.glb`), named by the SHA-256 of their contents. The
simulator stores them without reading them, and makes the ones it needs itself: a
mesh for each vehicle without a visual of its own, made from its rotors; a white
unit box and cylinder standing on the origin, which obstacles scale to their size
and tint to their color; and the terrain's mesh. glTF's axes are +Y up, +Z forward
and +X left, which viewers turn into the object's frame: x forward (north, for
the world), y right (east), z down. A viewer reads the triangles of the default
scene with their node transforms, colored by their vertex colors times their
material's base color factor; it ignores textures.

- **`SIM_CTL_GET_ASSET`**: `sim_ctl_get_asset` (48 bytes: `asset`) asks for an
  asset. It is answered with `SIM_VIEW_ASSET`, carrying the request's `header.id`:
  `sim_view_asset` (56 bytes: `asset`, `size`), with the asset's memfd attached
  (`SCM_RIGHTS`), sealed, to map read-only; or with a `sim_ctl_reply` saying
  `SIM_NOT_FOUND`. Nothing is copied, and an asset's size isn't limited by the
  socket. Assets don't change, so a viewer can keep them as long as it likes.
- **`SIM_CTL_SET_ASSET`**: a header with a memfd attached adds an asset, up to 64
  MiB. The memfd must be sealed with at least `F_SEAL_WRITE`, `F_SEAL_SHRINK` and
  `F_SEAL_GROW`, so that it can't change after the simulator has named it. The
  reply's `message` is the asset's name, `sha256:` and 64 lowercase hexadecimal
  digits, which a vehicle file sent with `SIM_CTL_SPAWN_VEHICLE` can name its
  visual by. Assets stay as long as the simulator.

## Snapshots

A subscriber reads the state of the simulation from **snapshots** in shared memory,
which it asks for and leases, rather than asking for it over the socket. The
simulator steps far more often than a viewer draws, so it only writes a snapshot
after a step when a subscriber has asked for one, and one snapshot answers everyone
who asked. A subscriber holds at most one snapshot at a time, and the pool has two
buffers more than there are subscribers, so the simulator never waits for one.

The **pool** is mapped read-only (`PROT_READ`, `MAP_SHARED`, `pool_size` bytes); it
is sealed, so it can't be mapped writable or resized. It starts with a
`sim_snapshot_pool` (16 bytes: `buffer_count`, `buffer_size`, `buffers_offset`,
`latest`), followed at `buffers_offset` by `buffer_count` buffers of
`buffer_size` bytes. Each buffer holds a `sim_snapshot` (56 bytes: `sequence`,
`time`, `real_time_factor`, `roster_version`, `obstacles_version`, `flags`,
`vehicle_count`, `obstacle_count`), followed by `vehicle_count`
`sim_snapshot_vehicle` (112 bytes each: `position[3]`, `attitude[4]`,
`rotor_speeds[12]`, `flags`) in the order of the vehicles of the `SIM_VIEW_OBJECTS` with the same
`roster_version`, then `obstacle_count` `sim_snapshot_obstacle` (56 bytes each: the
`position[3]` of the center of its base and its `attitude[4]`, where it is now,
which for a pushable obstacle may not be where it was placed) in the order of the
`SIM_VIEW_OBJECTS` with the same `obstacles_version`. `flags` are as in `SIM_VIEW_STATE`.

The **control region** is the subscriber's own, mapped read-write (`control_size`
bytes): a `sim_snapshot_control` (8 bytes: `lease`, `request`). `latest`, `lease`
and `request` are accessed atomically, sequentially consistent, from both
processes (C11 atomics, `__atomic` builtins or `std::atomic_ref`). To read the
state, typically once per frame:

1. **Ask**: store 1 in `request`. After its next step the simulator writes a
   snapshot, makes it the latest and stores 0 again. It answers while paused or
   waiting for a flight controller too, within a few milliseconds.
2. **Lease** the latest: load `latest`, store it in `lease`, and load `latest`
   again; if it changed, try again. `SIM_SNAPSHOT_NONE` means there is no snapshot
   yet.
3. **Read** the buffer, for as long as needed: the simulator doesn't write a buffer
   that is leased or is the latest.
4. **Release** it by storing `SIM_SNAPSHOT_NONE` in `lease`, or lease a newer one.

Asking at the start of a frame and leasing the latest gives a snapshot at most a
frame old, without waiting. When the subscriber disconnects, its lease is released.
