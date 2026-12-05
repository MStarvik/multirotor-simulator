cmake_minimum_required(VERSION 4.0...4.4)

project(MultirotorSim
  VERSION 0.1.0
  DESCRIPTION "A minimal multirotor simulator rendering with Vulkan on Wayland"
  LANGUAGES C CXX)

list(APPEND CMAKE_MODULE_PATH "${PROJECT_SOURCE_DIR}/cmake")

# Standard modes without GNU extensions. The language level itself is requested per
# target through sim_build_options below.
set(CMAKE_C_EXTENSIONS OFF)
set(CMAKE_CXX_EXTENSIONS OFF)
# No C++20 modules here, so skip scanning every source for them.
set(CMAKE_CXX_SCAN_FOR_MODULES OFF)

# -----------------------------------------------------------------------------
# Dependencies
# -----------------------------------------------------------------------------

# Only the headers are linked: Vulkan-Hpp's RAII context loads libvulkan.so.1 at runtime.
# glslc compiles the shaders at build time.
find_package(Vulkan 1.4 REQUIRED COMPONENTS glslc)

find_package(Threads REQUIRED)

find_package(PkgConfig REQUIRED)
pkg_check_modules(wayland-client REQUIRED IMPORTED_TARGET wayland-client>=1.23)
pkg_check_modules(xkbcommon REQUIRED IMPORTED_TARGET xkbcommon)

include(Shaders)
include(WaylandProtocols)

# Jolt Physics integrates the rigid bodies and resolves their contacts. Built from
# source, since its options must match between the library and its users.
include(FetchContent)
set(DOUBLE_PRECISION ON)               # Double-precision positions.
set(CROSS_PLATFORM_DETERMINISTIC ON)   # Equal inputs give equal runs, on any platform.
set(OVERRIDE_CXX_FLAGS OFF)
set(ENABLE_ALL_WARNINGS OFF)
set(ENABLE_INSTALL OFF)
set(ENABLE_OBJECT_STREAM OFF)
set(INTERPROCEDURAL_OPTIMIZATION OFF)  # Follows CMAKE_INTERPROCEDURAL_OPTIMIZATION instead.
set(FLOATING_POINT_EXCEPTIONS_ENABLED OFF)
set(DEBUG_RENDERER_IN_DEBUG_AND_RELEASE OFF)
set(PROFILER_IN_DEBUG_AND_RELEASE OFF)
set(JPH_USE_DX12 OFF)
set(JPH_USE_VK OFF)
set(JPH_USE_MTL OFF)
set(JPH_USE_CPU_COMPUTE OFF)
set(TARGET_UNIT_TESTS OFF)
set(TARGET_HELLO_WORLD OFF)
set(TARGET_PERFORMANCE_TEST OFF)
set(TARGET_SAMPLES OFF)
set(TARGET_VIEWER OFF)
FetchContent_Declare(JoltPhysics
  URL https://github.com/jrouwe/JoltPhysics/archive/refs/tags/v5.7.0.tar.gz
  URL_HASH SHA256=9a0a405f2375dc4bd9f72486c56e1cbc7794c6a62e42fc48fadea45dfc93dacc
  SOURCE_SUBDIR Build
  SYSTEM
  EXCLUDE_FROM_ALL)
FetchContent_MakeAvailable(JoltPhysics)

# pugixml reads and writes the vehicle and scene files.
set(PUGIXML_INSTALL OFF)
set(PUGIXML_NO_XPATH ON)
FetchContent_Declare(pugixml
  URL https://github.com/zeux/pugixml/releases/download/v1.15/pugixml-1.15.tar.gz
  URL_HASH SHA256=655ade57fa703fb421c2eb9a0113b5064bddb145d415dd1f88c79353d90d511a
  SYSTEM
  EXCLUDE_FROM_ALL)
FetchContent_MakeAvailable(pugixml)

# cgltf reads visual meshes (.glb). A single header; nothing to build.
FetchContent_Declare(cgltf
  URL https://github.com/jkuhlmann/cgltf/archive/refs/tags/v1.15.tar.gz
  URL_HASH SHA256=84e352092e5cd6aab7f66de62ddb66beb5e6f18d412ca9d12950d7a55bfef25a
  SOURCE_SUBDIR no-build
  EXCLUDE_FROM_ALL)
FetchContent_MakeAvailable(cgltf)

# -----------------------------------------------------------------------------
# Shared build options
# -----------------------------------------------------------------------------

add_library(sim_build_options INTERFACE)
target_compile_features(sim_build_options INTERFACE c_std_23 cxx_std_23)

set(sim_common_warnings -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wsign-conversion
  -Wnull-dereference -Wimplicit-fallthrough)
set(sim_cxx_warnings -Wnon-virtual-dtor -Wold-style-cast -Woverloaded-virtual)
target_compile_options(sim_build_options INTERFACE
  "$<$<COMPILE_LANG_AND_ID:C,GNU,Clang>:${sim_common_warnings}>"
  "$<$<COMPILE_LANG_AND_ID:CXX,GNU,Clang>:${sim_common_warnings};${sim_cxx_warnings}>")

# Cheap bounds checking in the standard library for debug builds.
target_compile_definitions(sim_build_options INTERFACE
  "$<$<CONFIG:Debug>:_GLIBCXX_ASSERTIONS>")

# -----------------------------------------------------------------------------
# Simulation core: vehicle model and dynamics. No threads, clocks or graphics.
# -----------------------------------------------------------------------------

add_library(sim_core STATIC
  src/sim/multirotor.cpp
  src/sim/sensors.cpp
  src/sim/simulation.cpp)
target_include_directories(sim_core PUBLIC src)
target_link_libraries(sim_core PRIVATE sim_build_options Jolt)

# -----------------------------------------------------------------------------
# Runtime: runs the simulation against a clock and publishes snapshots
# -----------------------------------------------------------------------------

add_library(sim_runtime STATIC
  src/runtime/options.cpp
  src/runtime/sim_runner.cpp)
target_link_libraries(sim_runtime
  PUBLIC sim_assets sim_core Threads::Threads
  PRIVATE sim_build_options)

# -----------------------------------------------------------------------------
# Assets: visual meshes, named by their SHA-256, and the built-in ones
# -----------------------------------------------------------------------------

add_library(sim_assets STATIC
  src/assets/geometry.cpp
  src/assets/glb.cpp
  src/assets/sha256.cpp
  src/assets/shapes.cpp)
target_include_directories(sim_assets SYSTEM PRIVATE ${cgltf_SOURCE_DIR})
target_link_libraries(sim_assets
  PUBLIC sim_core
  PRIVATE sim_build_options)

# -----------------------------------------------------------------------------
# Files: vehicle and scene files, and generating vehicles
# -----------------------------------------------------------------------------

add_library(sim_files STATIC
  src/files/scene_file.cpp
  src/files/vehicle_file.cpp
  src/files/xml.cpp)
target_link_libraries(sim_files
  PUBLIC sim_runtime
  PRIVATE sim_build_options pugixml::pugixml)

add_executable(multirotor-sim-make-vehicle src/make_vehicle/main.cpp)
target_link_libraries(multirotor-sim-make-vehicle PRIVATE sim_build_options sim_files)

# -----------------------------------------------------------------------------
# Control: the attitude controller that multirotor-sim-pilot flies with
# -----------------------------------------------------------------------------

add_library(sim_control STATIC
  src/control/attitude_controller.cpp
  src/control/mixer.cpp)
target_link_libraries(sim_control
  PUBLIC sim_runtime
  PRIVATE sim_build_options)

# -----------------------------------------------------------------------------
# IPC: the SITL and drawing sockets
# -----------------------------------------------------------------------------

# The wire format, as C headers that flight controllers and other clients include.
add_library(sim_protocol INTERFACE)
target_include_directories(sim_protocol INTERFACE protocol)

add_library(sim_ipc STATIC
  src/ipc/asset_store.cpp
  src/ipc/messages.cpp
  src/ipc/scene_objects.cpp
  src/ipc/sim_client.cpp
  src/ipc/sitl_controller.cpp
  src/ipc/snapshot_pool.cpp
  src/ipc/socket_directory.cpp
  src/ipc/unix_socket.cpp
  src/ipc/sim_server.cpp)
target_link_libraries(sim_ipc
  PUBLIC sim_assets sim_runtime sim_protocol
  PRIVATE sim_build_options sim_files)

# -----------------------------------------------------------------------------
# App: the vehicles and flight controllers the programs set up from the options
# -----------------------------------------------------------------------------

add_library(sim_app STATIC src/app/setup.cpp)
target_link_libraries(sim_app
  PUBLIC sim_files sim_ipc sim_runtime
  PRIVATE sim_build_options)

# -----------------------------------------------------------------------------
# Simulator executable: no window or GPU; can open a viewer
# -----------------------------------------------------------------------------

add_executable(multirotor-sim src/simulator/main.cpp)
target_link_libraries(multirotor-sim PRIVATE sim_build_options sim_app sim_ipc)

# -----------------------------------------------------------------------------
# Pilot: flies vehicles over their SITL sockets, with the sticks or a script
# -----------------------------------------------------------------------------

add_executable(multirotor-sim-pilot src/pilot/main.cpp src/pilot/joystick.cpp)
target_link_libraries(multirotor-sim-pilot PRIVATE sim_build_options sim_control sim_ipc)

# -----------------------------------------------------------------------------
# Command-line tool sending requests to a running simulator
# -----------------------------------------------------------------------------

add_executable(multirotor-sim-ctl src/ctl/main.cpp)
target_link_libraries(multirotor-sim-ctl PRIVATE sim_build_options sim_files sim_ipc)

# -----------------------------------------------------------------------------
# MCP server: lets a model control the running simulators
# -----------------------------------------------------------------------------

add_library(sim_mcp STATIC
  src/mcp/json.cpp
  src/mcp/server.cpp
  src/mcp/simulators.cpp
  src/mcp/tools.cpp)
target_link_libraries(sim_mcp
  PUBLIC sim_ipc
  PRIVATE sim_build_options sim_files)

add_executable(multirotor-sim-mcp src/mcp/main.cpp)
target_link_libraries(multirotor-sim-mcp PRIVATE sim_build_options sim_mcp)

# -----------------------------------------------------------------------------
# Example SITL flight controller, in C
# -----------------------------------------------------------------------------

add_executable(sitl-example-client examples/sitl_client.c)
target_link_libraries(sitl-example-client PRIVATE sim_build_options sim_protocol m)

# -----------------------------------------------------------------------------
# Tests
# -----------------------------------------------------------------------------

enable_testing()
# Each simulator claims a socket directory, so each test gets its own.
# Socket paths are limited to 107 bytes, so keep these short.
set(test_sockets ${CMAKE_CURRENT_BINARY_DIR}/sockets)
add_executable(sensor-test tests/sensor_test.cpp)
target_link_libraries(sensor-test PRIVATE sim_build_options sim_core)
add_test(NAME sensors COMMAND sensor-test)
add_executable(physics-test tests/physics_test.cpp)
target_link_libraries(physics-test PRIVATE sim_build_options sim_core)
add_test(NAME physics COMMAND physics-test)
add_executable(assets-test tests/assets_test.cpp)
target_link_libraries(assets-test PRIVATE sim_build_options sim_assets)
add_test(NAME assets COMMAND assets-test)
add_executable(files-test tests/files_test.cpp)
target_link_libraries(files-test PRIVATE sim_build_options sim_files)
add_test(NAME files COMMAND files-test ${CMAKE_CURRENT_BINARY_DIR}/files-test-data)
add_executable(snapshot-test tests/snapshot_test.cpp)
target_link_libraries(snapshot-test PRIVATE sim_build_options sim_ipc)
add_test(NAME snapshots COMMAND snapshot-test)
add_executable(sim-server-test tests/sim_server_test.cpp)
target_link_libraries(sim-server-test PRIVATE sim_build_options sim_files sim_ipc)
add_test(NAME sim-server COMMAND sim-server-test ${test_sockets}/sim-server)
add_executable(mcp-test tests/mcp_test.cpp)
target_link_libraries(mcp-test PRIVATE sim_build_options sim_mcp)
add_test(NAME mcp COMMAND mcp-test ${test_sockets}/mcp)
# The pilot flies the demo flight in an unpaced simulator started with a scene, and
# both fail if the state diverges. The rest of the arguments go to the pilot. A
# simulator whose pilot has failed would wait for it forever, so it is stopped.
function(add_demo_test name sockets scene)
  add_test(NAME ${name}
    COMMAND sh -c [[simulator=$1 pilot=$2 sockets=$3 scene=$4; shift 4
                    "$simulator" --unpaced --duration 10 --socket-dir "$sockets" --scene "$scene" >/dev/null & pid=$!
                    if "$pilot" --demo --socket-dir "$sockets" "$@"; then wait $pid; exit; fi
                    kill $pid; wait $pid; exit 1]]
      sh $<TARGET_FILE:multirotor-sim> $<TARGET_FILE:multirotor-sim-pilot> ${test_sockets}/${sockets}
      ${CMAKE_CURRENT_SOURCE_DIR}/${scene} ${ARGN})
endfunction()
add_demo_test(demo-quadrotor quadrotor scenes/demo.xml)
add_demo_test(demo-hexarotor hexarotor tests/scenes/hexarotor.xml)
add_demo_test(demo-octorotor octorotor tests/scenes/octorotor.xml)
add_demo_test(demo-three-vehicles three scenes/three-vehicles.xml --vehicle drone0 --vehicle drone1 --vehicle drone2)
add_demo_test(demo-rate-mode rate scenes/demo.xml --mode rate)
add_demo_test(demo-obstacles obstacles scenes/obstacles.xml)
add_demo_test(demo-terrain terrain scenes/terrain.xml)
# The example vehicle files, and their meshes, are what the generator writes.
add_test(NAME vehicle-files
  COMMAND sh -c [[generate=$1 vehicles=$2 out=$3; mkdir -p "$out" &&
                  same() { cmp -s "$out/$1.xml" "$vehicles/$1.xml" && cmp -s "$out/$1.glb" "$vehicles/$1.glb"; } &&
                  "$generate" --output "$out/quadrotor.xml" && same quadrotor &&
                  "$generate" --rotors 6 --output "$out/hexarotor.xml" && same hexarotor &&
                  "$generate" --rotors 8 --mass 2.5 --output "$out/octorotor.xml" && same octorotor]]
    sh $<TARGET_FILE:multirotor-sim-make-vehicle> ${CMAKE_CURRENT_SOURCE_DIR}/vehicles
    ${CMAKE_CURRENT_BINARY_DIR}/vehicle-files)
# Lockstep over the SITL socket: the example client flies a circle and fails if it
# tracks it poorly. The simulator runs in the background and ends the run.
add_test(NAME sitl-lockstep
  COMMAND sh -c [["$1" --unpaced --socket-dir "$3" --scene "$4" --duration 20 >/dev/null & simulator=$!
                  "$2" --socket-dir "$3"; client=$?
                  wait $simulator && exit $client]]
    sh $<TARGET_FILE:multirotor-sim> $<TARGET_FILE:sitl-example-client>
    ${test_sockets}/sitl ${CMAKE_CURRENT_SOURCE_DIR}/scenes/demo.xml)
# Vehicles and obstacles added and removed while the simulator runs, through its
# socket. Without flight controllers, the simulation holds, but requests are still
# applied.
add_test(NAME spawn-and-remove
  COMMAND sh -c [[tool=$2 sockets=$3 vehicles=$4
                  "$1" --socket-dir "$sockets" >/dev/null & simulator=$!
                  ctl() { "$tool" --socket-dir "$sockets" "$@"; }
                  sleep 0.5
                  ctl spawn alpha --at 0,5,-2 --rotors 6 &&
                  ctl status | grep -q "alpha: 6 rotors, at 0.00,5.00,-2.00, heading 0°, no flight controller" &&
                  ! ctl spawn alpha 2>/dev/null &&
                  ctl spawn bravo --at 0,-5 && [ -S "$sockets/vehicles/bravo.sock" ] &&
                  ctl remove bravo && [ ! -e "$sockets/vehicles/bravo.sock" ] &&
                  ctl remove alpha && ! ctl remove alpha 2>/dev/null &&
                  ! ctl spawn charlie --rotors 5 2>/dev/null &&
                  ctl spawn delta --file "$vehicles/octorotor.xml" --at 0,9 &&
                  ctl status | grep -q "delta: 8 rotors" && ctl remove delta &&
                  ! ctl spawn echo --file "$vehicles/missing.xml" 2>/dev/null &&
                  ctl obstacle wall box --at 5,0 --size 0.3,6,3 --yaw 10 &&
                  ctl obstacle pole cylinder --at 3,3 --size 0.4,0,4 --color 0.8,0.2,0.2 &&
                  ctl status | grep -q "pole: cylinder at 3.00,3.00,0.00, diameter 0.40, height 4.00" &&
                  ! ctl obstacle bad box --size -1,1,1 2>/dev/null &&
                  ctl obstacle wall box --at 6,0 --size 0.3,6,3 &&
                  ctl obstacle crate box --at -2,1 --size 0.5,0.5,0.5 --mass 2.5 &&
                  ctl status | grep -q "crate: box at -2.00,1.00,0.00, size 0.50,0.50,0.50, heading 0°, pushable, 2.5 kg" &&
                  ! ctl obstacle bad box --mass -1 2>/dev/null &&
                  ctl remove-obstacle pole && ! ctl remove-obstacle pole 2>/dev/null &&
                  ctl speed 2 && ctl pause && ctl resume && ctl reset; result=$?
                  kill $simulator; wait $simulator; exit $result]]
    sh $<TARGET_FILE:multirotor-sim> $<TARGET_FILE:multirotor-sim-ctl> ${test_sockets}/spawn
    ${CMAKE_CURRENT_SOURCE_DIR}/vehicles)
# Two vehicles in lockstep, each with its own flight controller.
add_test(NAME sitl-two-vehicles
  COMMAND sh -c [["$1" --unpaced --scene "$4" --socket-dir "$3" --duration 20 >/dev/null &
                  simulator=$!
                  "$2" --socket-dir "$3" --vehicle alpha >/dev/null & alpha=$!
                  "$2" --socket-dir "$3" --vehicle bravo; bravo=$?
                  wait $alpha; alpha=$?
                  wait $simulator && [ $alpha -eq 0 ] && exit $bravo]]
    sh $<TARGET_FILE:multirotor-sim> $<TARGET_FILE:sitl-example-client>
    ${test_sockets}/pair ${CMAKE_CURRENT_SOURCE_DIR}/tests/scenes/pair.xml)
set_tests_properties(sitl-lockstep PROPERTIES TIMEOUT 60)

# -----------------------------------------------------------------------------
# Wayland protocol bindings (generated C code)
# -----------------------------------------------------------------------------

add_library(sim_wayland_protocols STATIC)
wayland_generate_protocols(sim_wayland_protocols
  stable/xdg-shell/xdg-shell.xml
  stable/viewporter/viewporter.xml
  unstable/xdg-decoration/xdg-decoration-unstable-v1.xml
  staging/fractional-scale/fractional-scale-v1.xml
  unstable/tablet/tablet-unstable-v2.xml # Required by cursor-shape-v1.
  staging/cursor-shape/cursor-shape-v1.xml)
target_link_libraries(sim_wayland_protocols PUBLIC PkgConfig::wayland-client)
set_target_properties(sim_wayland_protocols PROPERTIES C_STANDARD 23 C_STANDARD_REQUIRED ON)

# -----------------------------------------------------------------------------
# Platform layer: Wayland connection, window and input
# -----------------------------------------------------------------------------

add_library(sim_platform STATIC
  src/platform/wayland/display.cpp
  src/platform/wayland/handle.cpp
  src/platform/wayland/seat.cpp
  src/platform/wayland/window.cpp)
target_include_directories(sim_platform PUBLIC src)
target_link_libraries(sim_platform
  PUBLIC PkgConfig::xkbcommon
  PRIVATE sim_build_options sim_wayland_protocols PkgConfig::wayland-client)

# -----------------------------------------------------------------------------
# Shaders, compiled to SPIR-V and embedded in the program
# -----------------------------------------------------------------------------

add_shader_library(sim_shaders
  shaders/mesh.vert
  shaders/mesh.frag)

# -----------------------------------------------------------------------------
# Render layer: Vulkan device, swapchain and frame loop
# -----------------------------------------------------------------------------

add_library(sim_render STATIC
  src/render/memory.cpp
  src/render/offscreen_renderer.cpp
  src/render/renderer.cpp
  src/render/scene_pass.cpp
  src/render/swapchain.cpp
  src/render/vulkan_context.cpp)
target_include_directories(sim_render PUBLIC src)
target_link_libraries(sim_render
  PUBLIC Vulkan::Headers PkgConfig::wayland-client
  PRIVATE sim_build_options sim_shaders)
target_compile_definitions(sim_render PUBLIC
  VK_NO_PROTOTYPES
  VK_USE_PLATFORM_WAYLAND_KHR
  VULKAN_HPP_DISPATCH_LOADER_DYNAMIC=1
  VULKAN_HPP_NO_CONSTRUCTORS # Enables designated initializers for Vulkan-Hpp structs.
  VULKAN_HPP_HANDLE_ERROR_OUT_OF_DATE_AS_SUCCESS) # Swapchain out-of-date is a result, not an exception.
# vulkan_raii.hpp is large; precompiling it keeps incremental builds fast.
target_precompile_headers(sim_render PRIVATE <vulkan/vulkan_raii.hpp>)

# -----------------------------------------------------------------------------
# Scene: what is drawn for a snapshot, shared by the viewer and the recorder
# -----------------------------------------------------------------------------

add_library(sim_scene STATIC
  src/scene/meshes.cpp
  src/scene/scene_view.cpp
  src/scene/transform.cpp)
target_link_libraries(sim_scene
  PUBLIC sim_assets sim_ipc sim_runtime
  PRIVATE sim_build_options)

# -----------------------------------------------------------------------------
# Viewer executable: a window showing a running simulator, over its socket
# -----------------------------------------------------------------------------

add_executable(multirotor-sim-viewer
  src/viewer/main.cpp
  src/viewer/viewer.cpp)
target_link_libraries(multirotor-sim-viewer
  PRIVATE sim_build_options sim_ipc sim_platform sim_render sim_scene)
# Reuse sim_render's precompiled header instead of building a second copy.
target_precompile_headers(multirotor-sim-viewer REUSE_FROM sim_render)

# -----------------------------------------------------------------------------
# Recorder executable: renders a flight offscreen to a video file, via ffmpeg
# -----------------------------------------------------------------------------

add_executable(multirotor-sim-record
  src/recorder/main.cpp
  src/recorder/video_encoder.cpp)
target_link_libraries(multirotor-sim-record
  PRIVATE sim_build_options sim_app sim_control sim_ipc sim_render sim_scene)
target_precompile_headers(multirotor-sim-record REUSE_FROM sim_render)
