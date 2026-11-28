# a2r_mocap

`a2r_mocap` receives OptiTrack/Motive NatNet rigid-body frames and exposes one
canonical C++ implementation through C++, Python, and ROS 2. It supports Linux
x86-64 only.

Raw frames use `motive_world`, meters, and quaternions in `(x, y, z, w)` order.
No axis conversion, calibration, filtering, or stale-pose replacement occurs.
All rigid bodies from a NatNet update are returned in one `Frame`; invalid
bodies remain in the C++/Python frame with `tracking_valid == false`.

Motive streaming must be enabled and reachable through the requested network
interfaces. Server and local addresses are always supplied by the caller.

## C++

Build and install the core library and diagnostic CLI:

```bash
cmake -S core -B build/core -DCMAKE_BUILD_TYPE=Release
cmake --build build/core
cmake --install build/core --prefix install/core
```

Run the hardware diagnostic:

```bash
./install/core/bin/a2r_mocap_print --server <motive-ip> --local <local-ip>
```

## Python

```bash
python3 -m pip install .
```

```python
import a2r_mocap

config = a2r_mocap.ClientConfig()
config.server_address = "<motive-ip>"
config.local_address = "<local-ip>"
client = a2r_mocap.MocapClient(config)
client.connect()
frame = client.wait_for_next_frame(0.5)
```

`None` means a normal wait timeout. `FrameTiming.receive_age_seconds` is a
monotonic receive-age value, not an epoch timestamp.

## ROS 2

Use the Docker development environment on hosts without ROS 2:

```bash
make -C docker/dev build
make -C docker/dev test
```

Run the ROS node after sourcing the colcon workspace:

```bash
ros2 run a2r_mocap_ros a2r_mocap_node --ros-args \
  -p server_address:=<motive-ip> -p local_address:=<local-ip> \
  -p target_frame:=motive_world
```

For another target frame, TF2 must provide `target_frame <- motive_world`.
The node publishes each selected valid body on `mocap/<name>/pose` and as TF
with parent `target_frame` and child `<name>`. Tracking loss stops publication;
it does not republish the previous pose. Motive names used for ROS must match
`[A-Za-z][A-Za-z0-9_]*`.

Tested: Ubuntu 22.04 / ROS 2 Humble in `docker/dev`. Raw NatNet reception
and the Viser viewer have been checked with live Motive data. See
[docs/HARDWARE_TESTING.md](docs/HARDWARE_TESTING.md) for receiver and ROS hardware
validation scope and the unresolved non-raw ROS transform path.

## Browser visualizer (Viser)

The optional viewer displays live markers, rigid-body wireframes, pivots,
orientation axes, camera locations, labels, and bounded trails in a browser. Its panel shows stream rate, frame age,
tracking state, position in meters, quaternion `(x, y, z, w)`, and SDK-reported
latency. It does not send robot commands or change calibration.

Use the container environment:

```bash
make -C docker/dev build
make -C docker/dev visualizer-install
make -C docker/dev visualizer \
  MOCAP_SERVER="<motive-ip>" MOCAP_LOCAL="<local-client-ip>"
```

Open the localhost URL printed by Viser (normally `http://127.0.0.1:8080`).
Set `VISER_PORT=8081` if needed. Host networking lets the container use the
host's existing route to Motive. The browser binds to localhost by default.

To inspect the viewer without hardware:

```bash
make -C docker/dev visualizer-demo
```

Demo mode is labeled and generates synthetic poses. Its controls can simulate
tracking loss and a paused stream. Run the Python and viewer tests with:

```bash
make -C docker/dev visualizer-test
```

For a standalone Python installation, use `python3 -m pip install '.[visualizer]'`
and run `a2r-mocap-viewer --server <motive-ip> --local <local-client-ip>`.
The C++ core, base Python package, and ROS node do not require Viser.

The viewer keeps raw streamed pose coordinates. `--up-axis z` is the default;
`--up-axis y` changes the camera and grid convention without transforming poses.
NatNet quaternions are reordered to Viser's `(w, x, y, z)` convention for
rendering. Invalid, missing, non-finite, and stale poses are hidden, numeric pose
readouts are cleared, and trails are broken across tracking gaps. The default
stale threshold is 0.5 seconds; the Python CLI accepts `--stale-after`.
Use **Reconnect** after repairing a connection or changing Motive body names.

The viewer shows all streamed labeled and unassigned markers, with connections
between markers belonging to the same tracked rigid body. Four markers produce
six links. These links are a complete wireframe, not Motive's custom stick
topology (which is not supplied in NatNet rigid-body descriptions). Teal points
are camera-observed, amber points are Motive model-filled, and gray points are
unassigned. A smaller magenta point marks the Motive rigid-body origin (configured
pivot), which may differ from the marker centroid. The rigid-body and selected
marker panels report their respective XYZ positions in the same world frame.
Toggle body origins, marker IDs, connections, fills, names, axes, and trails.
Measured markers remain visible when a body loses tracking; its filled markers,
pose axes, and connections disappear. Stale streams hide all live geometry.

**Focus selected body** zooms to the drone. **Fit whole setup** includes camera
locations. **Show cameras** displays labeled location boxes, without inventing
lens calibration or field-of-view cones. Camera descriptions may use a different
basis from live frames: choose their source up axis explicitly (default Y-up,
as observed with the lab's Motive setup). This conversion affects only camera
location boxes; live markers and rigid-body poses are never transformed.
Reconnect to refresh calibration descriptions after changing the setup.

The native/Python API exposes marker IDs, decoded model/member IDs, positions,
size, flags, and residuals in each frame, plus rigid-body marker definitions and
camera poses via scene_description(). Existing rigid-body fields remain intact.
A body's fit residual is not a measurement of absolute accuracy.

## Scope and notices

This project intentionally excludes replay/recording, filtering,
automatic reconnect/discovery, calibration, transform graphs, MR. POP geometry, and
planner/JSON logic. See [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) for
NatNet terms.

Make sure your Motive has NatNet enabled in the settings, `Local Interface` set to the correct IP address for streaming, and the Z-Axis as the Up Axis.
