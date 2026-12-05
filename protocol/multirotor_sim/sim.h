#pragma once

// Wire format for the simulator socket: drawing in the viewers, and controlling the
// simulation. C23 and C++ compatible.
//
// Transport: a UNIX domain socket of type SOCK_SEQPACKET at <socket dir>/sim.sock,
// which exists for as long as the simulator runs. Any number of clients may connect,
// and any client may send any message; each send() is one message.
//
// Drawings (SIM_VIZ_*) are never answered. Send them with MSG_DONTWAIT and drop
// messages that would block, so that drawing can never stall a flight controller
// (and through it, the simulation). Drawings are identified by a client-chosen id.
// Each connection has its own ids, so clients can't clash. Sending a drawing with an
// id that is in use replaces it, so updating a setpoint is just sending it again.
// Drawings stay until removed, cleared, or their connection closes.
//
// Requests (SIM_CTL_*) are answered with a sim_ctl_reply carrying the request's
// header.id, unless that id is 0. Match replies to requests by id: a request that
// is rejected straight away can be answered before an earlier one. A client that
// sends requests with nonzero ids must read the replies, or they are dropped once
// its receive buffer is full.
//
// Viewers subscribe (SIM_CTL_SUBSCRIBE) to be sent what they need to show the
// simulation: everything there is to see (SIM_VIEW_OBJECTS) whenever it changes,
// with the assets it is drawn with fetched by SIM_CTL_GET_ASSET, and everyone's
// drawings (SIM_VIZ_*, with ids chosen by the simulator) as they
// change. The simulator sends the latest of these when the subscriber's socket has
// room, so a slow subscriber skips changes but always catches up. A subscriber is
// also given shared memory (SIM_VIEW_SNAPSHOTS) where it can ask for snapshots of
// the state, and lease the latest. Any client can ask for the
// state of the vehicles (SIM_CTL_GET_STATE), answered with SIM_VIEW_STATE, or for
// everything in the simulation at once (SIM_CTL_GET_SCENE), answered with
// SIM_VIEW_SCENE.
//
// Units are SI. Frames: world NED (x north, y east, z down), body FRD (x forward,
// y right, z down). Colors are linear RGB in [0, 1].

#include <stddef.h>
#include <stdint.h>

#define SIM_PROTOCOL_VERSION 1u
#define SIM_VIZ_MAX_PATH_POINTS 4096u
// Names of vehicles, as in the vehicle's SITL socket name: up to this many letters,
// digits, '-', '_' and '.', not starting with '.'. Padded with NUL bytes, so a name
// of exactly this length has no terminating NUL.
#define SIM_NAME_SIZE 32u
#define SIM_MAX_VEHICLES 256u
#define SIM_MAX_OBSTACLES 1024u
#define SIM_MAX_ROTORS 12u
#define SIM_MAX_VEHICLE_FILE_SIZE 65536u
#define SIM_SNAPSHOT_NONE 0xffffffffu  // No snapshot buffer.
#define SIM_ASSET_ID_SIZE 32u          // An asset's name: the SHA-256 of its contents.
#define SIM_MAX_ASSET_SIZE (64u << 20)  // Bytes.

enum sim_message_type : uint32_t {
  // Drawings, client -> simulator.
  SIM_VIZ_MARKER = 1,  // struct sim_viz_marker
  SIM_VIZ_PATH = 2,    // struct sim_viz_path, followed by its points
  SIM_VIZ_REMOVE = 3,  // struct sim_header; removes this client's drawing with header.id
  SIM_VIZ_CLEAR = 4,   // struct sim_header; removes all of this client's drawings

  // Requests, client -> simulator.
  SIM_CTL_PAUSE = 16,        // struct sim_ctl_pause
  SIM_CTL_RESET = 17,        // struct sim_header; puts every vehicle and pushable obstacle back where it started
  SIM_CTL_SET_SPEED = 18,    // struct sim_ctl_set_speed
  SIM_CTL_PILOT_INPUT = 19,  // struct sim_ctl_pilot_input
  SIM_CTL_SPAWN_VEHICLE = 20,   // struct sim_ctl_spawn_vehicle, followed by the vehicle file
  SIM_CTL_REMOVE_VEHICLE = 21,  // struct sim_ctl_remove_vehicle
  SIM_CTL_SUBSCRIBE = 22,       // struct sim_header
  SIM_CTL_GET_STATE = 23,       // struct sim_header; answered with SIM_VIEW_STATE
  SIM_CTL_SET_OBSTACLE = 24,     // struct sim_ctl_set_obstacle
  SIM_CTL_REMOVE_OBSTACLE = 25,  // struct sim_ctl_remove_obstacle
  SIM_CTL_GET_SCENE = 26,        // struct sim_header; answered with SIM_VIEW_SCENE
  SIM_CTL_SET_ASSET = 27,        // struct sim_header, with a file descriptor
  SIM_CTL_GET_ASSET = 28,        // struct sim_ctl_get_asset; answered with SIM_VIEW_ASSET

  // Simulator -> client.
  SIM_CTL_REPLY = 48,  // struct sim_ctl_reply

  // Simulator -> client, besides SIM_VIZ_* to subscribers.
  SIM_VIEW_STATE = 65,     // struct sim_view_state, followed by its vehicles' states
  SIM_VIEW_SCENE = 67,      // struct sim_view_scene, followed by its vehicles and obstacles
  SIM_VIEW_SNAPSHOTS = 68,  // struct sim_view_snapshots, with two file descriptors
  SIM_VIEW_ASSET = 70,      // struct sim_view_asset, with a file descriptor
  SIM_VIEW_OBJECTS = 71,    // struct sim_view_objects, followed by its objects
};

struct sim_header {
  uint32_t type;     // enum sim_message_type
  uint32_t version;  // SIM_PROTOCOL_VERSION
  // Drawings: the drawing this message is about (ignored by SIM_VIZ_CLEAR).
  // Requests: chosen by the client and echoed in the reply; 0 for no reply.
  uint32_t id;
  uint32_t reserved;
};

// A point of interest, such as a position setpoint. Drawn as a diamond with a thin
// line down to the ground, to make its height readable.
struct sim_viz_marker {
  struct sim_header header;
  float position[3];
  float color[3];
  float size;  // Diameter, m.
  float reserved;
};

// A polyline, such as a planned trajectory. The message continues with point_count
// points of three floats each (x, y, z), so its total size is
// sizeof(struct sim_viz_path) + point_count * 3 * sizeof(float).
struct sim_viz_path {
  struct sim_header header;
  float color[3];
  float width;           // Line width, m.
  uint32_t point_count;  // At most SIM_VIZ_MAX_PATH_POINTS.
  uint32_t reserved;
};

struct sim_ctl_pause {
  struct sim_header header;
  uint32_t paused;  // 1 to pause, 0 to run.
  uint32_t reserved;
};

// Only for a simulator paced to the wall clock; others answer SIM_UNSUPPORTED.
struct sim_ctl_set_speed {
  struct sim_header header;
  double speed;  // Relative to real time, > 0.
};

// Stick inputs for a vehicle's flight controller, which gets them in
// sim_sitl_sensors.pilot. They stay until replaced.
struct sim_ctl_pilot_input {
  struct sim_header header;
  char vehicle[SIM_NAME_SIZE];
  double sticks[4];  // Roll (+ right), pitch (+ forward), yaw (+ clockwise), throttle (+ up), in [-1, 1].
};

// Adds a vehicle, described by a vehicle file (see docs/files.md), which stays until
// removed. The message continues with vehicle_size bytes of the file's XML, so its
// total size is sizeof(struct sim_ctl_spawn_vehicle) + vehicle_size. Like every
// vehicle, it holds the whole simulation until a flight controller connects to its
// SITL socket, <socket dir>/vehicles/<name>.sock, which exists once the reply has
// been sent.
struct sim_ctl_spawn_vehicle {
  struct sim_header header;
  char name[SIM_NAME_SIZE];  // Unique in the simulation.
  double position[3];        // Where it starts, and where a reset puts it. World frame, m; z <= 0.
  double yaw;                // Heading, rad clockwise from north.
  uint32_t vehicle_size;     // Bytes of XML that follow, at most SIM_MAX_VEHICLE_FILE_SIZE.
  uint32_t reserved;
};

// Removes a vehicle. Its flight controller sees its SITL socket close.
struct sim_ctl_remove_vehicle {
  struct sim_header header;
  char name[SIM_NAME_SIZE];
};

enum sim_obstacle_shape : uint32_t {
  SIM_OBSTACLE_BOX = 0,
  SIM_OBSTACLE_CYLINDER = 1,  // Upright.
};

struct sim_obstacle {
  char name[SIM_NAME_SIZE];  // Unique among the obstacles; vehicles have their own names.
  uint32_t shape;            // enum sim_obstacle_shape
  uint32_t reserved;
  // The center of its base, world frame, m. Where it was placed: a pushable one
  // starts there, and a reset puts it back.
  double position[3];
  // Box: length along its heading, width, height. Cylinder: diameter, unused,
  // height. m, > 0.
  double size[3];
  double yaw;   // Heading, rad clockwise from north.
  double mass;  // kg, >= 0. 0 fixes it in place; more makes it pushable.
  float color[3];
  float reserved2;
};

// Adds an obstacle, or replaces the one with the same name, which is how to move
// one; a pushable one is put there at rest. Obstacles stay until removed.
// Vehicles collide with them, and a vehicle inside one is lifted onto it.
struct sim_ctl_set_obstacle {
  struct sim_header header;
  struct sim_obstacle obstacle;
};

struct sim_ctl_remove_obstacle {
  struct sim_header header;
  char name[SIM_NAME_SIZE];
};

// Assets are visual meshes, binary glTF (.glb), which the simulator passes on to
// viewers without reading them. Each is named by the SHA-256 of its contents.
//
// SIM_CTL_SET_ASSET adds one: a struct sim_header, with a memfd holding the asset
// attached (SCM_RIGHTS), sealed with at least F_SEAL_WRITE, F_SEAL_SHRINK and
// F_SEAL_GROW, so that it can't change. On success the reply's message is the
// asset's name, "sha256:" and 64 lowercase hexadecimal digits, which vehicle files
// sent with SIM_CTL_SPAWN_VEHICLE can refer to it by. Adding an asset that is there
// already is no change. Assets stay as long as the simulator.

// Asks for an asset, answered with SIM_VIEW_ASSET, or a sim_ctl_reply with
// SIM_NOT_FOUND.
struct sim_ctl_get_asset {
  struct sim_header header;
  uint8_t asset[SIM_ASSET_ID_SIZE];
};

// Simulator -> client, answering SIM_CTL_GET_ASSET (header.id is the request's),
// with the asset's sealed memfd attached, to map read-only.
struct sim_view_asset {
  struct sim_header header;
  uint8_t asset[SIM_ASSET_ID_SIZE];
  uint64_t size;  // Bytes.
};

enum sim_status : int32_t {
  SIM_OK = 0,
  SIM_INVALID = 1,      // The request was malformed or had invalid values.
  SIM_NOT_FOUND = 2,    // No vehicle (or other object) has that name.
  SIM_EXISTS = 3,       // Something with that name already exists.
  SIM_UNSUPPORTED = 4,  // This simulator can't do that.
  SIM_FAILED = 5,       // Valid, but it failed; see the message.
};

struct sim_ctl_reply {
  struct sim_header header;  // header.id is the request's.
  int32_t status;            // enum sim_status
  uint32_t reserved;
  char message[112];  // Explains a failure, NUL-terminated. Empty on success.
};

enum sim_object_kind : uint32_t {
  SIM_OBJECT_VEHICLE = 0,
  SIM_OBJECT_OBSTACLE = 1,
  SIM_OBJECT_TERRAIN = 2,
};

// Something in the simulation, as viewers show it: an asset (a visual mesh) in the
// object's own frame, scaled along its axes, colored by the asset's colors times a
// tint, and placed at its pose.
struct sim_view_object {
  char name[SIM_NAME_SIZE];  // Unique among the objects of its kind.
  uint32_t kind;             // enum sim_object_kind
  // Vehicles: its place in snapshots' and states' vehicles. Obstacles: in
  // snapshots' obstacles. Terrain: 0.
  uint32_t index;
  uint8_t asset[SIM_ASSET_ID_SIZE];  // Fetch it with SIM_CTL_GET_ASSET.
  double scale[3];
  float tint[3];  // Linear RGB.
  uint32_t reserved;
  // Its pose when nothing newer says otherwise: for terrain always, and for
  // vehicles and obstacles until a snapshot or state does. World frame, m.
  double position[3];
  double attitude[4];  // Quaternion w, x, y, z rotating the object's frame into the world frame.
};

// Simulator -> subscriber: everything there is to see, right after subscribing and
// whenever something comes, goes or changes. Followed by count sim_view_object:
// the vehicles, then the obstacles, then the terrain if there is any.
struct sim_view_objects {
  struct sim_header header;    // header.id is 0.
  uint64_t roster_version;     // Increases whenever vehicles come or go.
  uint64_t obstacles_version;  // Increases whenever obstacles come, go or change.
  uint32_t count;              // At most SIM_MAX_VEHICLES + SIM_MAX_OBSTACLES + 1.
  uint32_t reserved;
};

enum sim_view_vehicle_flags : uint32_t {
  SIM_VIEW_WAITING = 1u << 0,    // Waiting for its flight controller to answer.
  SIM_VIEW_CONNECTED = 1u << 1,  // Its flight controller is connected.
};

struct sim_view_vehicle_state {
  double position[3];  // World frame, m.
  double attitude[4];  // Quaternion w, x, y, z rotating body vectors into the world frame.
  uint32_t flags;      // enum sim_view_vehicle_flags
  uint32_t reserved;
};

enum sim_view_state_flags : uint32_t {
  SIM_VIEW_PAUSED = 1u << 0,
};

// Simulator -> client, answering SIM_CTL_GET_STATE (header.id is the request's).
// Followed by count sim_view_vehicle_state, in the order of the vehicles of the
// SIM_VIEW_OBJECTS with the same roster_version.
struct sim_view_state {
  struct sim_header header;
  uint64_t roster_version;
  double time;              // Simulation time, s.
  double real_time_factor;  // Recent simulated seconds per wall-clock second.
  uint32_t flags;           // enum sim_view_state_flags
  uint32_t count;
};

// Simulator -> client, answering SIM_CTL_GET_SCENE (header.id is the request's):
// everything in the simulation at once. Followed by vehicle_count
// sim_view_scene_vehicle, then obstacle_count sim_obstacle.
struct sim_view_scene {
  struct sim_header header;
  uint64_t roster_version;  // As in sim_view_objects.
  double time;              // Simulation time, s.
  double real_time_factor;  // Recent simulated seconds per wall-clock second.
  uint32_t flags;           // enum sim_view_state_flags
  uint32_t vehicle_count;   // At most SIM_MAX_VEHICLES.
  uint32_t obstacle_count;  // At most SIM_MAX_OBSTACLES.
  uint32_t reserved;
};

struct sim_view_scene_vehicle {
  char name[SIM_NAME_SIZE];
  uint32_t rotor_count;
  uint32_t flags;             // enum sim_view_vehicle_flags
  double arm_length;          // From the center to each rotor, m.
  double mass;                // kg
  double start_position[3];   // Where it started, and where a reset puts it. World frame, m.
  double start_yaw;           // Its heading there, rad clockwise from north.
  double position[3];         // World frame, m.
  double attitude[4];         // Quaternion w, x, y, z rotating body vectors into the world frame.
};

// Snapshots of the state, in shared memory.
//
// Right after subscribing, a subscriber is sent SIM_VIEW_SNAPSHOTS with two file
// descriptors (SCM_RIGHTS): the snapshot pool, which it maps read-only, and its own
// control region, which it maps read-write. A simulator that has as many subscribers
// with snapshots as it can serve sends none, and the subscriber asks for the state
// with SIM_CTL_GET_STATE instead.
//
// The pool starts with a struct sim_snapshot_pool, followed at buffers_offset by
// buffer_count buffers of buffer_size bytes, each a struct sim_snapshot followed by
// its vehicles and obstacles. The simulator writes a snapshot after a step only if a
// subscriber has asked for one, into a buffer no subscriber holds, and then makes
// it the latest. To read it:
//
//   1. Ask: store 1 in the control region's request. The simulator answers after its
//      next step, also while it is paused or waiting for a flight controller, and
//      stores 0 again.
//   2. Lease the latest: load the pool's latest, store it in the control region's
//      lease, and load latest again. If it changed, try again; if it is
//      SIM_SNAPSHOT_NONE, there is no snapshot yet.
//   3. Read the buffer, for as long as needed: the simulator doesn't write a buffer
//      that is leased.
//   4. Release it: store SIM_SNAPSHOT_NONE in lease.
//
// latest, lease and request are accessed atomically (C11 atomics or __atomic
// builtins, sequentially consistent), by both processes. A subscriber holds at most
// one buffer, so the simulator never waits for one.
struct sim_snapshot_pool {
  uint32_t buffer_count;
  uint32_t buffer_size;     // Bytes, including the struct sim_snapshot.
  uint32_t buffers_offset;  // Bytes from the start of the pool to the first buffer.
  uint32_t latest;          // Atomic. The buffer holding the latest snapshot, or SIM_SNAPSHOT_NONE.
};

// A subscriber's own control region.
struct sim_snapshot_control {
  uint32_t lease;    // Atomic. The buffer the subscriber holds, or SIM_SNAPSHOT_NONE.
  uint32_t request;  // Atomic. 1 asks for a snapshot after the next step; the simulator stores 0.
};

struct sim_snapshot {
  uint64_t sequence;          // 1 for the simulator's first snapshot, and increasing.
  double time;                // Simulation time, s.
  double real_time_factor;    // Recent simulated seconds per wall-clock second.
  uint64_t roster_version;    // Of the SIM_VIEW_OBJECTS the vehicles are in the order of.
  uint64_t obstacles_version; // Of the SIM_VIEW_OBJECTS the obstacles are in the order of.
  uint32_t flags;             // enum sim_view_state_flags
  uint32_t vehicle_count;     // struct sim_snapshot_vehicle that follow.
  uint32_t obstacle_count;    // struct sim_snapshot_obstacle that follow the vehicles.
  uint32_t reserved;
};

struct sim_snapshot_vehicle {
  double position[3];                  // World frame, m.
  double attitude[4];                  // Quaternion w, x, y, z rotating body vectors into the world frame.
  float rotor_speeds[SIM_MAX_ROTORS];  // rad/s, in the order of the vehicle's rotors.
  uint32_t flags;                      // enum sim_view_vehicle_flags
  uint32_t reserved;
};

struct sim_snapshot_obstacle {
  double position[3];  // The center of its base, world frame, m.
  double attitude[4];  // Quaternion w, x, y, z rotating the obstacle into the world frame.
};

// Simulator -> subscriber, with the pool's and the control region's file
// descriptors, in that order.
struct sim_view_snapshots {
  struct sim_header header;  // header.id is 0.
  uint64_t pool_size;        // Bytes to map of the pool.
  uint64_t control_size;     // Bytes to map of the control region.
};

static_assert(sizeof(struct sim_header) == 16, "unexpected padding in sim_header");
static_assert(sizeof(struct sim_viz_marker) == 48, "unexpected padding in sim_viz_marker");
static_assert(sizeof(struct sim_viz_path) == 40, "unexpected padding in sim_viz_path");
static_assert(sizeof(struct sim_ctl_pause) == 24, "unexpected padding in sim_ctl_pause");
static_assert(sizeof(struct sim_ctl_set_speed) == 24, "unexpected padding in sim_ctl_set_speed");
static_assert(sizeof(struct sim_ctl_pilot_input) == 80, "unexpected padding in sim_ctl_pilot_input");
static_assert(sizeof(struct sim_ctl_spawn_vehicle) == 88, "unexpected padding in sim_ctl_spawn_vehicle");
static_assert(sizeof(struct sim_ctl_remove_vehicle) == 48, "unexpected padding in sim_ctl_remove_vehicle");
static_assert(sizeof(struct sim_ctl_reply) == 136, "unexpected padding in sim_ctl_reply");
static_assert(sizeof(struct sim_obstacle) == 120, "unexpected padding in sim_obstacle");
static_assert(sizeof(struct sim_ctl_set_obstacle) == 136, "unexpected padding in sim_ctl_set_obstacle");
static_assert(sizeof(struct sim_ctl_remove_obstacle) == 48, "unexpected padding in sim_ctl_remove_obstacle");
static_assert(sizeof(struct sim_view_vehicle_state) == 64, "unexpected padding in sim_view_vehicle_state");
static_assert(sizeof(struct sim_view_state) == 48, "unexpected padding in sim_view_state");
static_assert(sizeof(struct sim_view_scene) == 56, "unexpected padding in sim_view_scene");
static_assert(sizeof(struct sim_view_scene_vehicle) == 144, "unexpected padding in sim_view_scene_vehicle");
static_assert(sizeof(struct sim_snapshot_pool) == 16, "unexpected padding in sim_snapshot_pool");
static_assert(sizeof(struct sim_snapshot_control) == 8, "unexpected padding in sim_snapshot_control");
static_assert(sizeof(struct sim_snapshot) == 56, "unexpected padding in sim_snapshot");
static_assert(sizeof(struct sim_snapshot_vehicle) == 112, "unexpected padding in sim_snapshot_vehicle");
static_assert(sizeof(struct sim_snapshot_obstacle) == 56, "unexpected padding in sim_snapshot_obstacle");
static_assert(sizeof(struct sim_view_snapshots) == 32, "unexpected padding in sim_view_snapshots");
static_assert(sizeof(struct sim_ctl_get_asset) == 48, "unexpected padding in sim_ctl_get_asset");
static_assert(sizeof(struct sim_view_asset) == 56, "unexpected padding in sim_view_asset");
static_assert(sizeof(struct sim_view_object) == 168, "unexpected padding in sim_view_object");
static_assert(sizeof(struct sim_view_objects) == 40, "unexpected padding in sim_view_objects");
