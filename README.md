# Multirotor simulator

A small multirotor simulator for Linux, built for testing a flight control
stack in software-in-the-loop (SITL). It simulates the rigid-body dynamics of a
multirotor and its rotors, and its sensors (IMUs and barometers, each at its own
rate, latency and mounting), for one vehicle or several. A
flight controller per vehicle connects over a UNIX domain socket and runs in
lockstep with the simulation. Viewers written directly against Vulkan and Wayland
show the vehicles, and other processes can draw setpoints and trajectories in them
and control the simulation.

The simulation never depends on a viewer. Viewers are separate processes that
attach to a running simulator over its socket, any number at a time, each with its
own camera. The simulator itself needs no window or GPU, and can run unpaced by the
wall clock, as fast as the flight controllers allow.

![The example SITL flight controller flying a circle](docs/media/circle.avif)

*The example SITL flight controller flying a circle, drawing its position setpoint
(yellow), planned path (magenta) and flown trail (cyan) over the simulator
socket. Rendered offscreen with `multirotor-sim-record`.*

## Building

Requires Linux with CMake 4.0+, Ninja, a C23/C++23 compiler (GCC 15+ or
Clang 19+), and the development packages for Vulkan 1.4 (headers, loader, `glslc`),
Wayland (`wayland-client`, `wayland-scanner`, `wayland-protocols`) and
`xkbcommon`. The viewer needs a Wayland compositor and a Vulkan 1.4 GPU. Recording
video needs a Vulkan 1.4 GPU and `ffmpeg` with VP9 (libvpx) or AV1 (SVT-AV1), but no
display. The first configure downloads [Jolt Physics](https://github.com/jrouwe/JoltPhysics),
which moves the vehicles and resolves their contacts,
[pugixml](https://github.com/zeux/pugixml), which reads vehicle and scene files,
and [cgltf](https://github.com/jkuhlmann/cgltf), which reads vehicles' meshes.

```sh
cmake --preset release            # or: debug, debug-clang
cmake --build --preset release
ctest --preset release
```

Builds go to `build/<preset>/`. Debug builds enable the Vulkan validation layers.

## Running

```sh
# Simulator with a viewer, flown from the keyboard by the pilot
./build/release/multirotor-sim --scene scenes/demo.xml --viewer &
./build/release/multirotor-sim-pilot

# Simulator alone, and a viewer attached later, chasing the vehicle
./build/release/multirotor-sim --scene scenes/demo.xml &
./build/release/multirotor-sim-viewer --camera chase

# The demo flight, unpaced, printing the state every simulated second
./build/release/multirotor-sim --scene scenes/demo.xml --unpaced --duration 10 &
./build/release/multirotor-sim-pilot --demo

# Acro: the sticks set rates and thrust; --demo then flies a flip
./build/release/multirotor-sim --scene scenes/demo.xml --viewer &
./build/release/multirotor-sim-pilot --mode rate

# Record a video of the demo flight, rendered offscreen
./build/release/multirotor-sim-record --scene scenes/demo.xml --duration 10 --output flight.webm &
./build/release/multirotor-sim-pilot --demo

# Three vehicles, each waiting for its own flight controller
./build/release/multirotor-sim --scene scenes/three-vehicles.xml

# Control a running simulator: add or remove vehicles and obstacles, pause, change speed
./build/release/multirotor-sim-ctl status
./build/release/multirotor-sim-ctl spawn delta --at 0,6 --rotors 6
./build/release/multirotor-sim-ctl spawn echo --at 0,9 --file vehicles/octorotor.xml
./build/release/multirotor-sim-ctl remove delta
./build/release/multirotor-sim-ctl obstacle wall box --at 5,0 --size 0.3,6,3
./build/release/multirotor-sim-ctl obstacle pole cylinder --at 3,3 --size 0.4,0,4
./build/release/multirotor-sim-ctl obstacle crate box --at -2,1 --size 0.5,0.5,0.5 --mass 3
./build/release/multirotor-sim-ctl pause
```

All programs take the same options; `--help` lists them. The main ones:

| Option | Meaning |
|---|---|
| `--scene FILE` | Simulator and recorder: start with the vehicles, obstacles and terrain in this [scene file](docs/files.md) (default: none) |
| `--vehicle NAME` | Pilot and example client: the vehicle to fly; the pilot takes several (default: `drone0`) |
| `--instance NAME` | Names this simulator, so that several can run at once (default: `default`) |
| `--socket-dir DIR` | Where the sockets are created (default: `$XDG_RUNTIME_DIR/multirotor-sim/<instance>`) |
| `--seed N` | Sensor noise seed; equal seeds and inputs give identical runs |
| `--speed F` | Simulator: speed relative to real time |
| `--unpaced` | Simulator: run as fast as the flight controllers allow |
| `--duration S` | Simulator: exit after S simulated seconds; recorder: the length of the video |
| `--viewer` | Simulator: open a viewer |
| `--mode MODE` | Pilot: what the sticks set, `angle` (angles, self-leveling) or `rate` (rates and thrust, for acro) (default: `angle`) |
| `--demo` | Pilot: fly the demo flight instead of the sticks |
| `--joystick-device PATH` | Pilot: the joystick to fly with, as an evdev device (default: the first in `/dev/input/by-id`) |
| `--channel-order ORDER` | Pilot: which sticks the joystick's first four axes are, such as `AETR` (default: `TAER`) |
| `--msaa N` | Viewer and recorder: anti-aliasing samples, 1 (off), 2, 4 or 8 |
| `--follow NAME` | Viewer and recorder: the vehicle the camera follows |
| `--camera MODE` | Viewer and recorder: `follow` (from the south-west, above), `chase` (from behind), `overhead`, or `fixed` (from `--camera-position N,E,D`) |
| `--camera-distance M` | Viewer and recorder: distance from the camera to the vehicle |
| `--output FILE`, `--size WxH`, `--fps N` | Recorder: the output file, its size and frame rate |

Viewer keys: **W/S** climb and descend, **arrow keys** pitch and roll, **A/D**
yaw, **Tab** follow the next vehicle, **C** change camera mode, **Space** pause,
**R** reset, **Esc** quit. The keys fly the vehicle the camera follows, as stick
inputs forwarded to its flight controller. Vehicles without a flight controller
are greyed out. The window title shows simulation time, altitude, real-time
factor and GPU time per frame.

The simulator has no flight controller of its own: every vehicle waits for one on
its SITL socket, and the simulation steps once all of them have answered.
`multirotor-sim-pilot` is a simple one, flying each vehicle named by `--vehicle`
with an attitude controller, from the sticks or with `--demo` a scripted flight.
It reads the true state rather than estimating it from the sensors.
When a joystick is connected, such as an RC transmitter in USB joystick mode, which
sends its channels as the joystick's axes, it flies with its sticks instead of the
viewer's keys, once the throttle stick has been all the way down. A joystick
plugged in later is found within a second; once unplugged, the keys fly again,
until it is back and its throttle is down again. As with the keys, the throttle stick sets the climb rate, so centered it holds the
altitude. Reverse a stick on the transmitter if it flies the wrong way. Started
before the simulator, it waits for it, and it exits when the simulator does.

With `--mode rate`, for acro, the roll, pitch and yaw sticks, or keys, set how
fast the vehicle turns about its own axes, up to a full turn a second in roll and
pitch, and centered they hold its attitude rather than level it. The throttle
sets the thrust: centered, the thrust that hovers when level; all the way down,
none. Nothing holds the altitude, so the throttle has to. The motors run wherever
the vehicle is once it is armed, as in a real acro flight controller. It starts
disarmed, with the motors off, and a reset disarms it again. What arms it depends
on the input: with the keys, the first key pressed, after which released keys hold
the thrust that hovers; with a joystick, its throttle all the way down, as it
takes over. In angle mode, instead, the motors stay off on the ground until the
throttle is above center.

`multirotor-sim` runs until interrupted, for `--duration` simulated seconds, or
with `--viewer` until the viewer is closed. `multirotor-sim-viewer` attaches to the
simulator named by `--instance`; started before it, or after it exits, the viewer
waits for one.

### Several vehicles and simulators

A simulator starts with the vehicles, obstacles and terrain of its `--scene`, or
with none, and vehicles and obstacles can be added and removed while it runs, with
`multirotor-sim-ctl` or any client of the simulator socket. Vehicles and scenes are
XML files, described in [docs/files.md](docs/files.md); `vehicles/` and `scenes/`
have examples, and `multirotor-sim-make-vehicle` writes a vehicle file for any
symmetric frame. A vehicle looks like the mesh its file names, a binary glTF
(`.glb`) from any 3D modelling tool, which the simulator passes on to viewers.
Vehicles collide with the ground and terrain, with obstacles and
with each other. Obstacles are fixed in place, or, given a mass, pushable: vehicles
push them about and they fall, and a reset puts them back where they were placed.
Each vehicle waits for its own flight
controller, so the simulation doesn't start until every one has connected, and
with `--unpaced`, a simulator without vehicles waits for one.

Each simulator keeps its sockets in a directory of its own, named by `--instance`:

```
$XDG_RUNTIME_DIR/multirotor-sim/
├── default/
│   ├── sim.sock          drawings and control, for the whole simulation
│   └── vehicles/
│       └── drone0.sock   SITL, one per vehicle
└── swarm-test/           a second simulator, started with --instance swarm-test
    ├── sim.sock
    └── vehicles/
        ├── alpha.sock
        └── bravo.sock
```

A simulator claims its directory while it runs and removes it when it exits, so
listing `multirotor-sim/` shows what is running, and a second simulator with the
same instance name fails to start; give each its own `--instance`.

`examples/sitl_client.c` is a complete SITL flight controller in C. It flies a
circle from where its vehicle starts and draws its setpoint, plan and trail. It
takes `--instance`, `--socket-dir` and `--vehicle` like the pilot:

```sh
./build/release/multirotor-sim --scene scenes/demo.xml &
./build/release/sitl-example-client

./build/release/multirotor-sim --instance trio --scene scenes/three-vehicles.xml &
./build/release/sitl-example-client --instance trio --vehicle drone0 &
./build/release/sitl-example-client --instance trio --vehicle drone1 &
./build/release/sitl-example-client --instance trio --vehicle drone2
```

### Recording video

`multirotor-sim-record` runs the simulation unpaced like `multirotor-sim
--unpaced`, renders the same scene as the viewer offscreen, and encodes it with
`ffmpeg`. Frames are taken at fixed steps of simulated time, so the video plays at
real speed however long it took to render. Like the simulator, it waits for a
flight controller per vehicle, and it shows drawings from the simulator socket.

The output's extension picks the format: `.webm` for a VP9 video, or `.avif` for an
animated AV1 image, which browsers play and loop on their own wherever images are
shown, such as in this README. The animation above was made with:

```sh
./build/release/sitl-example-client &
./build/release/multirotor-sim-record --scene scenes/demo.xml --duration 17 --msaa 8 --camera-distance 7 \
    --output docs/media/circle.avif
```

### Controlling simulators from a language model

`multirotor-sim-mcp` is an MCP server (Model Context Protocol, over stdio) that
lets a model control the simulators running on this machine. Register it with an
MCP client, for example Claude Code:

```sh
claude mcp add multirotor-sim -- "$PWD/build/release/multirotor-sim-mcp"
```

Its tools are kept small and flat, so that small local models can use them too:

| Tool | Does |
|---|---|
| `list_instances` | Lists the running simulators |
| `status` | Shows a simulator's time, state, vehicles and obstacles |
| `play`, `pause`, `reset` | As in the viewer |
| `spawn_vehicle`, `remove_vehicle` | Adds or removes a vehicle |
| `set_box`, `set_cylinder`, `remove_obstacle` | Adds, changes or removes an obstacle, fixed or pushable |

Every tool but `list_instances` takes an optional `instance`, which can be left out
while only one simulator runs. Positions are north, east and altitude (up, not
NED's down) in meters, and headings are degrees clockwise from north. A spawned
vehicle holds the simulation until a flight controller connects to it, which the
tools can't start: `spawn_vehicle` answers with the vehicle's SITL socket to
connect one to, and `status` gives it for every vehicle still without one.
`--socket-root DIR` looks for simulators
somewhere other than `$XDG_RUNTIME_DIR/multirotor-sim`.

## Structure

| Directory | Contents |
|---|---|
| `src/sim` | Vehicle model, forces and sensors, moved by Jolt Physics. No clocks, threads or graphics. |
| `src/runtime` | Runs the simulation against a clock (real time, or unpaced) and publishes snapshots |
| `src/control` | The attitude controller that `multirotor-sim-pilot` flies with |
| `src/ipc` | The SITL and simulator sockets, and the directory that holds them |
| `src/files` | Vehicle and scene files |
| `src/assets` | Visual meshes: reading and writing `.glb`, SHA-256 names, and the built-in meshes |
| `src/app` | Sets up the simulation, its scene and its flight controllers from the options, for all programs |
| `src/scene` | What is drawn for a snapshot, shared by the viewer and the recorder |
| `src/platform`, `src/render` | Wayland window; Vulkan rendering to a window or offscreen |
| `src/mcp` | The MCP server's JSON-RPC, tools and connections to the simulators |
| `src/simulator`, `src/viewer`, `src/pilot`, `src/recorder`, `src/ctl`, `src/make_vehicle` | The programs |
| `vehicles`, `scenes` | Example vehicle and scene files |
| `protocol/multirotor_sim` | C headers defining both socket protocols, for clients to include |
| `examples`, `tests` | Example SITL client; tests run by `ctest` |
| `eval` | `mcp_eval.py`, which measures how well a local model served by Ollama uses the MCP server's tools |

## Conventions

SI units throughout. The world frame is NED (x north, y east, z down, origin on
the ground); the body frame is FRD (x forward, y right, z down), as in PX4 and
MAVLink. Quaternions are (w, x, y, z) and rotate body-frame vectors into the world
frame. A vehicle's position is its center of mass, so a landed vehicle sits a few
centimeters above z = 0. The simulation steps at 1 kHz.

## Protocols

All sockets are UNIX domain sockets of type `SOCK_SEQPACKET` in the socket
directory, with their wire formats defined as C headers in `protocol/multirotor_sim`:

- [SITL protocol](docs/sitl-protocol.md) (`vehicles/<name>.sock`): the lockstep
  exchange of sensor data and motor commands with each vehicle's flight controller.
- [Simulator protocol](docs/sim-protocol.md) (`sim.sock`): markers and paths, such
  as setpoints and planned trajectories, drawn in the viewer by any process; and
  requests that control the simulation, such as pausing it.

## Design

[docs/design.md](docs/design.md) describes where the simulator is heading, such as
sensors as modules, and why it is built the way it is: visual meshes passed to
viewers as assets, and poses shared through snapshots in shared memory.
