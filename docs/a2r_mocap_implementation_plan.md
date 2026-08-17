# a2r_mocap Implementation Plan

## 1. Purpose

Create a small public repository named `a2r_mocap` that receives OptiTrack/Motive rigid-body data through the NatNet SDK and exposes the same canonical C++ implementation through:

1. a direct C++ API,
2. Python bindings implemented with pybind11,
3. a thin ROS 2 wrapper that publishes `PoseStamped` messages and TF.

The repository is initially needed by MR. POP, but the implementation must remain generic. It must not contain MR. POP obstacle dimensions, Euler-angle conversion, JSON generation, planner semantics, or calibration logic.

The primary design rule is simplicity: one NatNet receiver, one transform implementation, one latest-frame buffer, and thin language/framework adapters.

---

## 2. Source Baseline

Use the existing A2R Lab repository as the working NatNet reference:

```text
https://github.com/A2R-Lab/ros2-crazyflie-mocap
```

In particular, use its current OptiTrack node as the starting point for:

- NatNet client construction,
- unicast connection parameters,
- `GetServerDescription()`,
- `GetDataDescriptionList()`,
- rigid-body ID-to-name mapping,
- extraction of position, quaternion, tracking-valid state, and mean error.

Do not copy its Crazyflie-specific structure or preserve the design in which NatNet reception and ROS publication are combined in one class.

Vendor the permitted NatNet SDK 4.4 Linux x86-64 components, including the required headers and `libNatNet.so`. Preserve the original third-party license/notice files. Do not silently replace the vendored SDK with a newer release during implementation; update it later only as an intentional compatibility change.

---

## 3. Locked Scope and Design Decisions

### 3.1 Required in v1

- Linux x86-64 only.
- NatNet rigid-body reception.
- Direct C++ API.
- Python API through pybind11.
- ROS 2 wrapper.
- `PoseStamped` publication.
- TF publication.
- Caller-supplied rigid transforms.
- Frame-level timing metadata.
- Tracking-valid and mean-error metadata in C++ and Python.
- A small non-ROS diagnostic CLI.
- All rigid bodies represented in one synchronized `Frame` snapshot.

### 3.2 Explicitly excluded from v1

- Individual-marker support.
- Filtering or smoothing.
- Frame replay or recording.
- A frame queue or guaranteed delivery of every frame.
- Public callback APIs.
- Automatic server discovery.
- Automatic reconnect.
- Runtime refresh of Motive data descriptions.
- Automatic calibration.
- Hidden axis remapping or Up-Axis conversion.
- A transform graph in the core library.
- Custom ROS tracking-status messages.
- Generic YAML/JSON parsing in the core.
- A plugin/backend framework.
- Windows or macOS support.
- MR. POP JSON generation.
- MR. POP obstacle geometry or planner policy.

Add one explicit README TODO:

> TODO: add individual-marker reception as a separate data type without changing the rigid-body API.

Do not implement placeholder marker classes in v1.

---

## 4. High-Level Architecture

```text
Motive / NatNet server
        |
        v
MocapClient::Impl
  - NatNet connection
  - data-description lookup
  - NatNet callback
  - copy into library-owned Frame
  - latest-frame slot + condition variable
        |
        +----------------------+----------------------+
        |                      |                      |
        v                      v                      v
Direct C++ API          pybind11 module       a2r_mocap_ros
                                               - TF2 lookup
                                               - transform_frame()
                                               - PoseStamped
                                               - TF broadcast
```

There is one canonical C++ source implementation. Python and ROS do not implement NatNet reception or transform math independently.

The core library only understands explicit rigid transforms. TF2 exists only in the ROS wrapper.

---

## 5. Repository Layout

Use a two-package repository layout:

```text
a2r_mocap/
├── README.md
├── LICENSE
├── THIRD_PARTY_NOTICES.md
├── pyproject.toml
├── .gitignore
│
├── core/
│   ├── CMakeLists.txt
│   ├── package.xml
│   │
│   ├── include/
│   │   └── a2r_mocap/
│   │       ├── client.hpp
│   │       ├── transforms.hpp
│   │       └── types.hpp
│   │
│   ├── src/
│   │   ├── client.cpp
│   │   └── transforms.cpp
│   │
│   ├── apps/
│   │   └── a2r_mocap_print.cpp
│   │
│   ├── python/
│   │   ├── bindings.cpp
│   │   └── a2r_mocap/
│   │       └── __init__.py
│   │
│   ├── tests/
│   │   └── test_transforms.cpp
│   │
│   ├── cmake/
│   │   └── a2r_mocapConfig.cmake.in
│   │
│   └── vendor/
│       └── natnet/
│           ├── include/
│           │   └── <required NatNet headers>
│           └── lib/
│               └── libNatNet.so
│
└── ros2/
    └── a2r_mocap_ros/
        ├── CMakeLists.txt
        ├── package.xml
        └── src/
            └── a2r_mocap_node.cpp
```

### Why this layout

- `core/` is an ordinary CMake project and has no ROS dependency.
- `core/package.xml` marks it as a plain CMake package for colcon ordering.
- `ros2/a2r_mocap_ros` is a normal `ament_cmake` package that depends on `a2r_mocap`.
- The repository root is not itself a CMake or ROS package, so `colcon build` can discover both packages recursively in one pass.
- Root `pyproject.toml` points scikit-build-core at `core/`, allowing `pip install .` from the repository root.

Do not add `backends/`, `plugins/`, `providers/`, `interfaces/`, or factory classes. There is one backend: NatNet. Its implementation belongs directly in `MocapClient::Impl` inside `client.cpp`.

---

## 6. Public C++ Data Model

### 6.1 `types.hpp`

Implement the following value types:

```cpp
#pragma once

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace a2r_mocap {

struct Version
{
    int major = 0;
    int minor = 0;
    int patch = 0;
    int build = 0;
};

struct Vector3
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

// Quaternion component order is always x, y, z, w.
struct Quaternion
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double w = 1.0;
};

struct Pose
{
    Vector3 position;
    Quaternion orientation;
};

struct RigidBody
{
    int id = -1;
    std::string name;
    Pose pose;
    bool tracking_valid = false;
    double mean_error = 0.0;
};

struct FrameTiming
{
    std::uint64_t frame_number = 0;

    // Monotonic local time captured at callback entry.
    std::chrono::steady_clock::time_point local_receive_time;

    std::optional<double> system_latency_seconds;
    std::optional<double> software_latency_seconds;
    std::optional<double> transit_latency_seconds;
    std::optional<double> client_latency_seconds;
};

struct Frame
{
    std::string reference_frame;
    FrameTiming timing;
    std::vector<RigidBody> rigid_bodies;
};

struct ServerInfo
{
    std::string application_name;
    Version application_version;
    Version server_natnet_version;
    Version client_sdk_version;
};

}  // namespace a2r_mocap
```

### 6.2 Data conventions

- Position units: meters.
- Quaternion order: `(x, y, z, w)`.
- Raw NatNet frames use `reference_frame == "motive_world"`.
- `Frame` contains every rigid body in one received NatNet frame.
- Invalid rigid bodies remain in the frame with `tracking_valid == false`.
- Never replace an invalid measurement with the previous valid pose.
- Never silently swap axes or apply a hidden Motive-to-project correction.
- Raw NatNet timestamp ticks are not exposed publicly. The core exposes only meaningful derived latency values.

Do not add inheritance, virtual methods, serialization functions, or ROS types to these structs.

---

## 7. Public Transform API

### 7.1 `transforms.hpp`

```cpp
#pragma once

#include <string>

#include "a2r_mocap/types.hpp"

namespace a2r_mocap {

struct RigidTransform
{
    Vector3 translation;
    Quaternion rotation;
};

RigidTransform inverse(const RigidTransform& transform);

RigidTransform compose(
    const RigidTransform& a_from_b,
    const RigidTransform& b_from_c);

Pose transform_pose(
    const Pose& pose,
    const RigidTransform& target_from_source);

Frame transform_frame(
    const Frame& frame,
    const std::string& target_frame,
    const RigidTransform& target_from_source);

}  // namespace a2r_mocap
```

### 7.2 Exact transform semantics

`target_from_source` means:

\[
{}^{target}T_{source}
\]

Position transformation:

\[
p_{target} = R_{target,source} p_{source} + t_{target,source}
\]

Orientation transformation:

\[
q_{target,body} = q_{target,source} q_{source,body}
\]

Composition:

```text
compose(a_from_b, b_from_c) -> a_from_c
```

or:

\[
{}^A T_C = {}^A T_B {}^B T_C
\]

### 7.3 Implementation rules

- Use Eigen3 only inside `transforms.cpp`.
- Do not expose Eigen types in public headers.
- Normalize input and output quaternions when applying transform operations.
- Throw `std::invalid_argument` for an empty target-frame name or a zero-norm/non-finite quaternion.
- `transform_frame()` copies frame timing and rigid-body metadata unchanged, transforms each pose, and replaces `reference_frame` with `target_frame`.
- Invalid rigid-body poses may still be transformed, but `tracking_valid` remains false and consumers must not use them.

Do not implement a frame tree, transform cache, calibration file, or named-transform registry.

---

## 8. Public C++ Client API

### 8.1 `client.hpp`

```cpp
#pragma once

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include "a2r_mocap/types.hpp"

namespace a2r_mocap {

enum class ConnectionType
{
    Unicast,
    Multicast
};

struct ClientConfig
{
    std::string server_address;
    std::string local_address;

    ConnectionType connection_type = ConnectionType::Unicast;

    std::uint16_t command_port = 1510;
    std::uint16_t data_port = 1511;

    std::string multicast_address = "239.255.42.99";
};

class MocapClient
{
public:
    explicit MocapClient(ClientConfig config);
    ~MocapClient();

    MocapClient(const MocapClient&) = delete;
    MocapClient& operator=(const MocapClient&) = delete;

    void connect();
    void disconnect() noexcept;

    bool is_connected() const noexcept;
    ServerInfo server_info() const;

    std::optional<Frame> latest_frame() const;

    std::optional<Frame> wait_for_next_frame(
        std::chrono::milliseconds timeout);

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace a2r_mocap
```

### 8.2 Method behavior

#### Constructor

- Store the typed configuration.
- Do not connect automatically.
- Do not parse YAML, JSON, environment variables, or ROS parameters.

#### `connect()`

- Require non-empty `server_address` and `local_address`.
- For multicast, require non-empty `multicast_address`.
- Create the NatNet client.
- Register the internal frame callback.
- Connect using the requested unicast or multicast settings.
- Read server metadata with `GetServerDescription()`.
- Read rigid-body descriptions with `GetDataDescriptionList()`.
- Copy the rigid-body ID-to-name mapping into library-owned memory.
- Free the NatNet description allocation after copying.
- Clear any old cached frame.
- Begin accepting callbacks only after the name map is ready.
- Throw `std::invalid_argument` for invalid local configuration.
- Throw `std::runtime_error` for NatNet connection or server-description failures.
- If already connected, return without reconnecting.

Do not add automatic retry or discovery.

#### `disconnect()`

- Be safe to call more than once.
- Set the atomic `accept_frames` flag to false.
- Disconnect and destroy the NatNet client so its network callback thread is stopped.
- Only then clear the latest frame and rigid-body name map.
- Do not throw.

#### `server_info()`

- Return by value.
- Throw `std::runtime_error` if not connected.

#### `latest_frame()`

- Return a copy of the latest library-owned frame.
- Return `std::nullopt` if no frame has been received since connection.

#### `wait_for_next_frame(timeout)`

- Snapshot the internal reception sequence.
- Wait until a newer frame replaces the latest-frame slot or the timeout expires.
- Return the newest frame by value.
- Return `std::nullopt` only for a normal timeout.
- Throw `std::runtime_error` if called while disconnected.
- Reject a negative timeout with `std::invalid_argument`.

This method does not promise delivery of every NatNet frame.

### 8.3 Thread-safety boundary

- The NatNet callback, `latest_frame()`, and `wait_for_next_frame()` synchronize through one mutex.
- Multiple readers may call frame-access methods.
- Connecting or disconnecting concurrently with other client operations is not a supported use case in v1.
- Do not add lock-free queues or shared ownership of frames.

### 8.4 Error policy

Use standard exceptions only:

- `std::invalid_argument` for invalid caller input.
- `std::runtime_error` for connection/state failures.
- `std::optional` only for expected absence of a frame or timeout.

Do not add a custom `Result<T>`, error-code hierarchy, or public error callback.

---

## 9. NatNet Backend Implementation

Implement the NatNet backend directly inside `MocapClient::Impl` in `client.cpp`.

### 9.1 Internal state

Use only the state needed for v1:

```text
ClientConfig config
unique_ptr<NatNetClient> natnet_client
ServerInfo server_info
unordered_map<int, string> rigid_body_names
optional<Frame> latest_frame
uint64_t reception_sequence
bool connected
atomic<bool> accept_frames
mutex frame_mutex
condition_variable frame_cv
```

A separate generic backend interface is not needed.

### 9.2 Connection parameters

For unicast:

```text
connectionType      = ConnectionType_Unicast
serverAddress       = config.server_address
localAddress        = config.local_address
serverCommandPort   = config.command_port
serverDataPort      = config.data_port
multicastAddress    = nullptr
```

For multicast, use the same addresses and ports but pass `config.multicast_address` and the multicast connection type.

Do not hard-code Dartmouth-specific IP addresses.

### 9.3 Frame callback

The NatNet callback must do only this:

1. Capture `std::chrono::steady_clock::now()` immediately.
2. Return immediately if `accept_frames == false`.
3. Copy the frame number.
4. Derive timing values.
5. Copy rigid-body IDs, names, positions, quaternions, tracking-valid bits, and mean errors.
6. Lock the frame mutex.
7. Replace the single latest-frame slot.
8. Increment `reception_sequence`.
9. Unlock and notify the condition variable.
10. Return.

The callback must not:

- publish ROS messages,
- call Python,
- perform coordinate transforms,
- write files,
- print each frame,
- filter data,
- update MR. POP JSON,
- invoke consumer callbacks.

### 9.4 Name mapping

Build the ID-to-name map once during `connect()` from rigid-body data descriptions.

For an unexpected rigid-body ID not present in the map, use:

```text
rigid_body_<id>
```

Do not refresh names while connected. Renaming or adding Motive rigid bodies requires reconnecting in v1.

### 9.5 Tracking validity

Use the NatNet rigid-body tracking-valid bit.

- Copy every rigid body into the frame.
- Set `tracking_valid` from that frame's NatNet value.
- Never retain or substitute the last valid pose.

### 9.6 Timing calculations

Use the server high-resolution clock frequency and NatNet timestamp fields.

When the required values are available:

```text
software_latency_seconds =
    (TransmitTimestamp - CameraDataReceivedTimestamp)
    / HighResClockFrequency

system_latency_seconds =
    (TransmitTimestamp - CameraMidExposureTimestamp)
    / HighResClockFrequency

transit_latency_seconds =
    SecondsSinceHostTimestamp(TransmitTimestamp)

client_latency_seconds =
    SecondsSinceHostTimestamp(CameraMidExposureTimestamp)
```

Availability rules:

- `system_latency_seconds` and `client_latency_seconds` are absent when `CameraMidExposureTimestamp == 0`.
- `software_latency_seconds` is absent when its timestamps or clock frequency are unavailable.
- `transit_latency_seconds` is absent when `TransmitTimestamp == 0`.
- Store only finite, non-negative values; otherwise leave the field empty.

The raw host ticks and clock frequency remain private implementation details.

### 9.7 NatNet logging

Do not introduce a core logging dependency. Do not expose a NatNet log callback in v1. Connection failures must include the returned NatNet error code in the thrown exception message.

---

## 10. Latest-Frame Buffer Semantics

Use a single replaceable frame slot, not a queue.

```text
NatNet frame N arrives  -> latest = N
NatNet frame N+1 arrives -> latest = N+1
slow consumer reads       -> receives N+1
```

This intentionally prioritizes freshness over lossless delivery.

The internal `reception_sequence` is separate from Motive's frame number. It exists only to wake `wait_for_next_frame()` reliably if Motive frame numbers wrap or reset.

Do not expose `reception_sequence` publicly.

---

## 11. Diagnostic CLI

Create `a2r_mocap_print` without ROS or a third-party CLI parser.

### 11.1 Supported arguments

```text
--server <ip>                 required
--local <ip>                  required
--connection <unicast|multicast>  default: unicast
--command-port <port>         default: 1510
--data-port <port>            default: 1511
--multicast-address <ip>      default: 239.255.42.99
--help
```

Parse these arguments manually. Do not add configuration-file loading.

### 11.2 Runtime behavior

- Connect and print client SDK version and Motive/server information once.
- Receive every frame with `wait_for_next_frame()`.
- Count frames continuously.
- Once per second, print:
  - observed receive rate,
  - latest frame number,
  - available latency values,
  - each rigid body's name, ID, tracking-valid state, position, quaternion, and mean error.
- Exit cleanly on Ctrl-C.

Printing once per second avoids flooding the terminal at the mocap frame rate while still validating reception rate and current data.

Do not add JSON output, recording, plotting, or interactive commands.

---

## 12. Python API

### 12.1 Packaging

Use:

- pybind11,
- scikit-build-core,
- root `pyproject.toml`,
- CMake source directory `core/`.

The installed package name is:

```python
import a2r_mocap
```

The compiled extension may be named `_a2r_mocap` internally and re-exported by `a2r_mocap/__init__.py`.

### 12.2 Bound API

Expose:

- `Version`
- `Vector3`
- `Quaternion`
- `Pose`
- `RigidBody`
- `FrameTiming`
- `Frame`
- `RigidTransform`
- `ServerInfo`
- `ConnectionType`
- `ClientConfig`
- `MocapClient`
- `inverse()`
- `compose()`
- `transform_pose()`
- `transform_frame()`

Python enum values:

```text
ConnectionType.UNICAST
ConnectionType.MULTICAST
```

### 12.3 Python-specific behavior

- `wait_for_next_frame(timeout_seconds: float)` rejects a negative value in the binding before checking connection state, then converts non-negative seconds to the C++ timeout type.
- Release the Python GIL while blocking in `wait_for_next_frame()`.
- Convert `std::nullopt` to `None`.
- Allow standard C++ exceptions to map to Python exceptions through pybind11.
- Expose the latency optionals as `float | None`.
- Do not expose the raw `steady_clock::time_point` as an epoch-based Python timestamp.
- Instead expose a read-only `FrameTiming.receive_age_seconds` property computed from the current steady clock.
- Keep the remaining value-class fields directly readable and writable.

Example:

```python
import a2r_mocap

config = a2r_mocap.ClientConfig()
config.server_address = "10.10.30.123"
config.local_address = "10.10.30.3"
config.connection_type = a2r_mocap.ConnectionType.UNICAST

client = a2r_mocap.MocapClient(config)
client.connect()

frame = client.wait_for_next_frame(0.5)
if frame is not None:
    for body in frame.rigid_bodies:
        print(body.name, body.tracking_valid, body.pose.position)

client.disconnect()
```

### 12.4 Deliberate omissions

Do not add:

- NumPy as a required dependency,
- Python callbacks,
- asynchronous Python APIs,
- a context-manager API,
- a separate Python NatNet implementation.

---

## 13. ROS 2 Wrapper

The ROS package is `a2r_mocap_ros`. The executable is `a2r_mocap_node`.

### 13.1 ROS dependency boundary

`a2r_mocap_ros` depends on:

- `a2r_mocap`,
- `rclcpp`,
- `geometry_msgs`,
- `tf2`,
- `tf2_ros`.

The core package does not depend on ROS.

Do not use ROS messages inside the core library.

### 13.2 ROS distribution policy

Implement against long-standing ROS 2 APIs and remain distribution-agnostic by design:

- no `ROS_DISTRO` checks,
- no distro-specific source branches,
- no distro pin in `package.xml`,
- no compatibility abstraction until a real incompatibility is encountered.

The README should list only distributions actually tested; it must not claim guaranteed support for every ROS 2 distribution.

Use C++17.

### 13.3 Node parameters

```text
server_address       string, required, default ""
local_address        string, required, default ""
connection_type      string, default "unicast"
command_port         integer, default 1510
data_port            integer, default 1511
multicast_address    string, default "239.255.42.99"
target_frame         string, default "motive_world"
rigid_bodies         string array, default []
publish_pose_topics  bool, default true
publish_tf           bool, default true
```

Semantics:

- Empty `rigid_bodies` means publish every valid rigid body.
- A nonempty list is an exact-name allow-list.
- `target_frame == "motive_world"` means use the raw frame and perform no TF2 lookup.
- Do not add a ROS YAML parser to the core. Normal ROS parameter files remain usable through ROS itself.

Do not add parameters for axis swapping, filtering, staleness thresholds, reconnect policy, topic prefixes, queue lengths, or frame-rate throttling in v1.

### 13.4 Node execution model

The node owns:

- one `MocapClient`,
- one TF2 buffer/listener,
- one TF broadcaster,
- a map of lazily created pose publishers,
- one worker thread.

Worker loop:

```text
while running:
    frame = client.wait_for_next_frame(100 ms)
    if timeout: continue
    resolve target transform with TF2 if needed
    call a2r_mocap::transform_frame()
    compute one ROS measurement timestamp
    publish selected valid rigid bodies
```

The 100 ms timeout is an internal shutdown aid, not a public parameter.

ROS publication must not occur in the NatNet callback.

### 13.5 TF2 behavior

The raw core frame is always `motive_world`.

If `target_frame != "motive_world"`, request the latest TF2 transform:

```text
target_frame <- motive_world
```

Convert that `TransformStamped` to `a2r_mocap::RigidTransform` and call the core `transform_frame()` function.

- Use a non-blocking/latest lookup for each received frame.
- If the transform is unavailable, throttle a warning and skip that frame.
- Do not duplicate transform math in the ROS package.
- Do not create a second transform graph.

Although the expected calibration transform is usually static, the node does not need to enforce that.

### 13.6 ROS timestamp calculation

A `steady_clock` time point has no ROS epoch, so convert it by measuring frame age at publication time.

For each frame:

1. Capture `steady_now = std::chrono::steady_clock::now()`.
2. Capture `ros_now = node->now()` immediately afterward.
3. Compute:

```text
receive_age = steady_now - frame.timing.local_receive_time
```

4. Compute:

```text
measurement_age = receive_age
```

5. If `client_latency_seconds` is available:

```text
measurement_age += client_latency_seconds
```

6. Set:

```text
header.stamp = ros_now - measurement_age
```

This estimates camera mid-exposure time when client latency is available. Otherwise it estimates local client receive time.

Use the exact same timestamp for the pose topic and TF message generated from one frame.

### 13.7 Pose topics

For each selected valid rigid body:

```text
mocap/<rigid_body_name>/pose
```

Message type:

```text
geometry_msgs/msg/PoseStamped
```

Fields:

```text
header.frame_id = target_frame
header.stamp    = computed measurement timestamp
pose            = transformed rigid-body pose
```

Use `rclcpp::SensorDataQoS()`.

Use relative topic names so ROS namespaces continue to work normally.

### 13.8 TF publication

For each selected valid rigid body, broadcast:

```text
parent: target_frame
child:  rigid_body_name
```

The transform must numerically match the corresponding `PoseStamped` message.

### 13.9 Invalid tracking behavior

When a body is invalid in the current frame:

- do not publish a pose,
- do not broadcast TF,
- do not republish its previous pose,
- do not emit a custom status message.

Consumers detect stale data through message timestamps and cessation of updates.

### 13.10 Rigid-body name policy

The core preserves Motive names exactly.

For ROS publication, accept only simple machine-friendly names matching:

```text
[A-Za-z][A-Za-z0-9_]*
```

Examples:

```text
pillar
box_left
shelf_upper
```

Do not silently sanitize names. For an invalid name, log one clear error and skip that body until the node restarts or Motive is corrected and the client reconnects.

### 13.11 ROS package omissions

Do not add a launch file or example YAML in the first implementation. Document a direct `ros2 run ... --ros-args` command in the README. Add launch/config files only if repeated real usage shows they are necessary.

Do not add automated ROS launch tests in v1.

---

## 14. Build and Installation Design

### 14.1 Core CMake

Use:

```cmake
cmake_minimum_required(VERSION 3.16)
project(a2r_mocap VERSION 0.1.0 LANGUAGES CXX)
```

Core dependencies:

- Eigen3,
- Threads,
- vendored NatNet SDK.

Targets:

```text
a2r_mocap                  shared library
a2r_mocap::a2r_mocap      exported alias
a2r_mocap_print            diagnostic executable
```

Implementation target:

```cmake
add_library(a2r_mocap SHARED
    src/client.cpp
    src/transforms.cpp)
```

NatNet is a private imported shared-library target pointing to the vendored `libNatNet.so` and headers.

Eigen and NatNet stay private because public headers expose neither dependency.

For a normal C++ or ROS build, install:

- public headers to `include/a2r_mocap`,
- `liba2r_mocap.so` to `lib`,
- `libNatNet.so` to `lib`,
- `a2r_mocap_print` to `bin`,
- exported CMake targets and config files to `lib/cmake/a2r_mocap`.

Set Linux install RPATHs:

```text
liba2r_mocap.so:    $ORIGIN
a2r_mocap_print:    $ORIGIN/../lib
```

This lets the installed core library find the vendored NatNet library placed beside it.

### 14.2 Standalone C++ build

```bash
cmake -S core -B build/core -DCMAKE_BUILD_TYPE=Release
cmake --build build/core
cmake --install build/core --prefix install/core
```

Downstream CMake:

```cmake
find_package(a2r_mocap REQUIRED)
target_link_libraries(my_target PRIVATE a2r_mocap::a2r_mocap)
```

### 14.3 Python wheel build

Root `pyproject.toml` configures scikit-build-core with `core/` as the CMake source directory.

During a scikit-build invocation:

- build `_a2r_mocap` from `bindings.cpp`, `client.cpp`, and `transforms.cpp`,
- link it directly to the vendored NatNet library,
- install `_a2r_mocap`, `__init__.py`, and `libNatNet.so` into the Python package directory,
- set the extension RPATH to `$ORIGIN`,
- do not place the standalone C++ library or CLI in the wheel.

Compiling the same canonical C++ sources into the Python extension avoids packaging an additional `liba2r_mocap.so` inside the wheel. It does not create a second implementation.

Python install:

```bash
python3 -m pip install .
```

### 14.4 ROS/colcon build

`core/package.xml` declares package name `a2r_mocap` with plain CMake build type.

`ros2/a2r_mocap_ros/package.xml` declares an `ament_cmake` package and depends on `a2r_mocap` plus the ROS dependencies.

From the repository root:

```bash
colcon build --symlink-install
source install/setup.bash
```

Colcon builds and installs the core first, then builds the ROS wrapper against the exported `a2r_mocap::a2r_mocap` target.

Do not duplicate core source files in the ROS package.

---

## 15. Minimal Testing Plan

Testing must cover the error-prone math and the public packaging paths without building a mock motion-capture framework.

### 15.1 C++ unit test

Create one dependency-free CTest executable:

```text
core/tests/test_transforms.cpp
```

Use simple assertions/helpers rather than Catch2 or GoogleTest.

Required checks:

1. Identity transform leaves a pose unchanged.
2. A known 90-degree Z rotation plus translation produces the expected position and quaternion.
3. `compose()` and `inverse()` are mutually consistent. Quaternion comparisons must treat `q` and `-q` as the same rotation.
4. `transform_frame()` changes `reference_frame` while preserving frame number, timing values, rigid-body IDs, names, tracking-valid flags, and mean errors.
5. A zero-norm quaternion throws `std::invalid_argument`.

Do not mock NatNet or test private synchronization internals.

### 15.2 Python smoke test

After `pip install .`, run one built-in `unittest` smoke test that:

- imports `a2r_mocap`,
- constructs the value types,
- transforms one pose/frame,
- verifies timeout argument validation without requiring hardware.

Do not require pytest or NumPy.

### 15.3 ROS validation

Use manual validation on the lab system rather than automated launch tests:

- package builds under the lab's installed ROS 2 distribution,
- topics appear for valid bodies,
- `header.frame_id` is correct,
- TF parent/child names are correct,
- pose and TF values agree,
- updates stop when tracking becomes invalid.

### 15.4 Hardware validation

Hardware tests are performed through the CLI, Python, and ROS interfaces. No fake backend is added for these tests.

---

## 16. Implementation Phases and Acceptance Criteria

## Phase 0 — Repository Skeleton and Third-Party SDK

### Work

1. Create the repository layout exactly as specified.
2. Add the project license selected by A2R Lab; use MIT if the lab has no other preference.
3. Add `THIRD_PARTY_NOTICES.md`.
4. Vendor the required NatNet SDK 4.4 Linux x86-64 headers and library; preserve embedded notices and document the OptiTrack Plugins EULA URL in `THIRD_PARTY_NOTICES.md` (the official archive has no standalone license file).
5. Add root `.gitignore` for CMake, colcon, Python, and editor outputs.
6. Add minimal root README sections for purpose, scope, and build entry points.

### Acceptance criteria

- Repository contains no Crazyflie-specific naming or code.
- NatNet license/notice material is preserved.
- No lab IP address appears as a library default.
- `core/` and `ros2/a2r_mocap_ros/` are independently identifiable packages to colcon.

---

## Phase 1 — Core Types, Transforms, and CMake Package

### Work

1. Implement `types.hpp`.
2. Implement `transforms.hpp` and `transforms.cpp` with Eigen3 internally.
3. Create the core shared-library target and exported CMake package.
4. Install the vendored NatNet library beside the core shared library.
5. Implement the single C++ transform test executable.
6. Verify standalone install and downstream `find_package()`.

### Acceptance criteria

- Public headers contain no NatNet, Eigen, Python, or ROS types.
- Transform conventions are documented in header comments.
- All required transform tests pass.
- A separate minimal CMake consumer can link `a2r_mocap::a2r_mocap` from the install prefix.
- Installed RPATHs allow the core library to locate `libNatNet.so` without manually copying it beside each executable.

---

## Phase 2 — NatNet Client and Diagnostic CLI

### Work

1. Implement `MocapClient::Impl` in `client.cpp`.
2. Implement typed connection configuration.
3. Implement server metadata retrieval.
4. Implement rigid-body description lookup.
5. Implement the short NatNet callback and single latest-frame slot.
6. Implement timing calculations.
7. Implement `latest_frame()` and `wait_for_next_frame()`.
8. Implement `a2r_mocap_print`.
9. Test against the existing working lab NatNet configuration first, supplying all IP addresses at runtime.

### Acceptance criteria

- CLI connects to Motive using the known working lab network settings.
- CLI reports the client SDK and Motive/server versions.
- CLI reports approximately the configured Motive stream rate rather than a heavily throttled rate.
- Every configured Motive rigid body appears with its expected ID and name.
- Position and quaternion values change correctly when a rigid body is moved and rotated.
- Occluding a body causes `tracking_valid == false`; no previous pose is substituted as valid.
- Multiple rigid bodies in one printed update share one frame number.
- Timing values are present when supported by the camera/server configuration and absent rather than fabricated when unavailable.
- Ctrl-C exits cleanly.

---

## Phase 3 — Python Bindings

### Work

1. Add root `pyproject.toml` using scikit-build-core and pybind11.
2. Bind all public value types and transform functions.
3. Bind `MocapClient` and release the GIL while waiting.
4. Add the `receive_age_seconds` Python property.
5. Package `libNatNet.so` beside the Python extension.
6. Add the small built-in `unittest` smoke test.

### Acceptance criteria

- `python3 -m pip install .` succeeds on the supported Linux system.
- `import a2r_mocap` succeeds without setting a manual NatNet library path.
- Python transform results match the C++ test cases.
- A Python script connects to Motive and receives the same rigid-body names and poses as the CLI.
- A timeout returns `None`.
- Blocking wait does not hold the GIL.
- NumPy is not installed as a dependency.

---

## Phase 4 — ROS 2 Wrapper

### Work

1. Create the `a2r_mocap_ros` package.
2. Declare the minimal parameters listed above.
3. Connect one `MocapClient` in the node.
4. Start the frame worker thread.
5. Add TF2 lookup from `motive_world` into `target_frame`.
6. Use the core `transform_frame()` implementation.
7. Implement measurement timestamp conversion.
8. Lazily create `PoseStamped` publishers.
9. Broadcast matching TF transforms.
10. Apply the valid-body filter, optional allow-list, and ROS name validation.

### Acceptance criteria

- `colcon build --symlink-install` succeeds from the repository root on the lab's ROS 2 installation.
- The core still builds standalone without ROS installed.
- With `target_frame == motive_world`, published poses numerically match the direct C++ client.
- With a known static TF2 transform, the node publishes the correctly transformed pose.
- Pose and TF output from one frame use the same timestamp and pose values.
- Empty allow-list publishes all valid bodies.
- A nonempty allow-list publishes only exact matching names.
- Invalid bodies stop publishing immediately and do not reuse an old pose.
- Missing target TF causes a throttled warning and skipped frames, not a crash.
- No distro-specific preprocessor branches are present.

---

## Phase 5 — Final Hardware Validation and Documentation

### Work

1. Run the diagnostic CLI for several minutes.
2. Test multiple rigid bodies simultaneously.
3. Move, rotate, occlude, and recover each test body.
4. Run the equivalent Python test.
5. Run the ROS node with raw `motive_world` output.
6. Run the ROS node with a supplied TF2 calibration transform.
7. Compare C++, Python, pose-topic, and TF outputs.
8. Finish README installation and usage instructions.
9. Add the individual-marker TODO.
10. Record which Linux distribution and ROS 2 distributions were actually tested.

### Acceptance criteria

- C++, Python, ROS pose topics, and ROS TF all represent the same current NatNet data.
- No interface performs an undocumented axis conversion.
- No stale pose is marked or published as current after tracking loss.
- Network addresses are always supplied by the caller or ROS parameters.
- The repository can be understood without reading the Crazyflie repository.
- The README clearly states the v1 limits and MR. POP separation.

---

## 17. README Contents

Keep the README practical and short. Include:

1. What `a2r_mocap` does.
2. Supported platform: Linux x86-64.
3. Required external setup: Motive streaming enabled and reachable network interfaces.
4. Coordinate convention: raw data is `motive_world`, meters, quaternion `(x, y, z, w)`.
5. C++ build/install commands.
6. Diagnostic CLI command.
7. Python install and minimal example.
8. ROS colcon build and direct `ros2 run` example.
9. TF2 relationship required for a non-Motive target frame.
10. Tracking-loss behavior.
11. Tested Linux/ROS versions.
12. NatNet third-party notice.
13. Explicit non-goals.
14. Individual-marker TODO.

Do not add a large architecture document, generated API website, or tutorial collection in v1.

---

## 18. Example User Workflows

### 18.1 Standalone diagnostic

```bash
./install/core/bin/a2r_mocap_print \
  --server 10.10.30.123 \
  --local 10.10.30.3
```

The addresses above are an example of the currently known lab configuration, not library defaults.

### 18.2 Python

```bash
python3 -m pip install .
python3 my_mocap_script.py
```

### 18.3 ROS 2

```bash
colcon build --symlink-install
source install/setup.bash

ros2 run a2r_mocap_ros a2r_mocap_node --ros-args \
  -p server_address:=10.10.30.123 \
  -p local_address:=10.10.30.3 \
  -p target_frame:=motive_world
```

For another target frame, publish the required TF2 transform separately and change `target_frame`.

---

## 19. MR. POP Integration Boundary

The completed repository ends at generic poses:

```text
NatNet frame
    -> a2r_mocap::Frame in motive_world
    -> explicit target_from_motive transform
    -> transformed a2r_mocap::Frame
```

A separate MR. POP-side component is responsible for:

- defining `mr_pop_world`,
- obtaining/calibrating `mr_pop_world <- motive_world`,
- applying any rigid-body-to-object-center offset,
- associating tracked names with obstacle dimensions,
- converting quaternions to MR. POP's Euler XYZ representation,
- writing or updating problem JSON,
- deciding staleness/failure policy,
- deciding whether planning assumes static or moving obstacles.

None of those responsibilities should be added to `a2r_mocap` while implementing this plan.

---

## 20. Definition of Done

The v1 implementation is complete when all of the following are true:

- One C++ `MocapClient` receives synchronized rigid-body frames from Motive.
- The callback only copies data and updates one latest-frame slot.
- Direct C++ users can wait for or retrieve complete frames.
- Generic transform utilities correctly transform complete frames.
- `pip install .` provides the same C++ behavior through Python.
- `colcon build` produces a thin ROS 2 wrapper using the installed core library.
- ROS publishes valid rigid bodies as both `PoseStamped` and TF.
- TF2 supplies the explicit `target_frame <- motive_world` transform.
- Measurement timestamps use receive age and NatNet client latency when available.
- Invalid tracking never causes a previous pose to be republished as current.
- The CLI validates the real hardware path without ROS.
- The repository contains no MR. POP-specific object or JSON logic.
- Individual-marker support is documented as a future TODO, not partially implemented.
- No speculative backend, queue, replay, filtering, callback, or compatibility framework has been added.

---

## 21. Three-Pass Plan Review Record

### Pass 1 — Scope and bloat

Checked every proposed file and feature against the v1 requirements. Removed or explicitly excluded:

- backend interfaces/factories,
- ROS launch/config files,
- custom ROS status messages,
- mock/replay infrastructure,
- frame queues,
- callback APIs,
- automatic reconnect/discovery,
- NumPy and test-framework dependencies.

### Pass 2 — API and timing consistency

Checked C++, Python, and ROS behavior for matching semantics. Resolved:

- exact transform direction and quaternion order,
- invalid-body behavior,
- latest-frame/wait semantics,
- Python timeout and GIL behavior,
- the ambiguity between a monotonic C++ receive time and a ROS epoch timestamp,
- one shared ROS timestamp for pose and TF.

### Pass 3 — Build and phase completeness

Checked that each advertised workflow has one direct build path and that every phase has objective acceptance criteria. Resolved:

- two-package repository layout for one-pass colcon discovery,
- standalone CMake export/install behavior,
- Python wheel placement of `libNatNet.so`,
- Linux RPATH behavior,
- separation of core and ROS dependencies,
- ordering from transform tests to hardware validation.

No unresolved architectural question remains that should block implementation.
