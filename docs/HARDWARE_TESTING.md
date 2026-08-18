# a2r_mocap Hardware Testing Guide

This document describes how to validate a real OptiTrack/Motive NatNet stream through all three public `a2r_mocap` interfaces:

1. standalone C++
2. Python
3. ROS 2

Run the tests in that order. Each layer depends on the layer before it, so a failure is easier to localize if the lower-level tests have already passed.

The commands below assume the repository has been cloned and the Docker development image is available. `a2r_mocap` supports Linux x86-64; the development container uses Ubuntu 22.04 / ROS 2 Humble.

> **Current limitation:** the raw `motive_world` path has been validated on real hardware. A non-raw ROS `target_frame` transform test is not yet considered validated; see [Non-raw target frame](#non-raw-target-frame-currently-unresolved).

> **Public-repo safety:** keep deployment-specific network details out of this file. Do not commit private/public keys, preshared keys, passwords, VPN endpoints, internal hostnames, local usernames, or site-specific firewall rules. Use placeholders such as `<motive-ip>` and `<local-client-ip>`.

---

## 1. Motive and network prerequisites

Before testing `a2r_mocap`, configure Motive to stream NatNet data to the machine running the client.

In Motive:

- enable NatNet streaming;
- select the correct local network interface on the Motive computer;
- use **Unicast** unless multicast is intentionally required;
- enable rigid-body streaming;
- confirm the expected rigid bodies exist and have the expected names;
- use the configured NatNet command/data ports. The project defaults are command port `1510` and data port `1511`.

For ROS 2, rigid-body names must match:

```text
[A-Za-z][A-Za-z0-9_]*
```

For example, `example_body_1` is valid.

### Set the connection variables

On the Linux host, set the Motive server address and the Linux address that should receive NatNet traffic:

```bash
export MOCAP_SERVER=<motive-ip>
export MOCAP_LOCAL=<local-client-ip>
```

Use addresses appropriate for your deployment. Do not commit site-specific IP addresses, hostnames, interface names, VPN endpoints, or credentials to this document.

Confirm Linux will route traffic to Motive using the intended source address:

```bash
ip route get "$MOCAP_SERVER"
```

The output should contain a `src` address equal to `MOCAP_LOCAL`.

A ping is a useful basic check, although ICMP can be blocked even when NatNet works:

```bash
ping -c 3 -W 1 "$MOCAP_SERVER"
```

### Routed/VPN/WireGuard deployments

If Motive and the client are on different routed subnets, verify that **new server-to-client UDP flows are allowed**, not only replies to client-initiated traffic.

NatNet unicast data was observed in the validated setup as:

```text
<motive-ip>:1511 -> <client-ip>:<ephemeral-client-port>
```

For example, using RFC 5737 documentation-only addresses:

```text
192.0.2.10:1511 -> 198.51.100.20:51010
```

Therefore, do not assume the receiving Linux socket will be bound to destination port `1511`. A routed firewall rule that only permits traffic *to* destination port `1511` can still break NatNet unicast streaming.

To inspect traffic on the Linux client:

```bash
sudo tcpdump -l -nn -i any "host $MOCAP_SERVER and udp"
```

When a NatNet client is connected and Motive is streaming, server-originated data packets should be visible.

#### Routed firewall note

If a router, VPN gateway, or host firewall sits between Motive and the client, its forwarding policy must permit Motive-originated UDP traffic toward the client. Scope any rule to the minimum required source/destination hosts, interfaces, and protocol according to the site's firewall policy.

Because NatNet unicast data can target an ephemeral client port, do not create a rule that assumes the client-side destination port is always `1511`. Do not add a broad forwarding rule just to make the test pass.

---

## 2. Start the Docker development environment

From the repository root on the **host**:

```bash
cd /path/to/a2r_mocap
```

Build the development image if needed:

```bash
make -C docker/dev build
```

Optionally verify the image contains the required compiler, Python, and ROS 2 tooling:

```bash
make -C docker/dev verify
```

Start the development container:

```bash
make -C docker/dev run
```

The repository is bind-mounted at `/workspace`, and the container uses Docker host networking. This is important for NatNet and ROS 2 network behavior.

All C++, Python, and ROS commands below are run **inside this container** unless a section explicitly says otherwise.

Inside the container:

```bash
cd /workspace

export MOCAP_SERVER=<motive-ip>
export MOCAP_LOCAL=<local-client-ip>
```


---

# C++ hardware test

## 3. Build the standalone C++ core and diagnostic CLI

This guide uses separate `hardware-core` build/install directories so the standalone C++ artifacts are easy to distinguish from the later colcon workspace.

```bash
cd /workspace

cmake -S core -B build/hardware-core -DCMAKE_BUILD_TYPE=Release
cmake --build build/hardware-core -j"$(nproc)"
cmake --install build/hardware-core --prefix install/hardware-core
```

Confirm the diagnostic program exists:

```bash
ls -lh /workspace/install/hardware-core/bin/a2r_mocap_print
```

## 4. Run the C++ hardware diagnostic

```bash
/workspace/install/hardware-core/bin/a2r_mocap_print \
  --server "$MOCAP_SERVER" \
  --local "$MOCAP_LOCAL"
```

A successful connection should first report the NatNet SDK and Motive server versions, for example:

```text
NatNet SDK <sdk-version>, server Motive <motive-version>
```

It should then continuously print frames and rigid bodies, for example:

```text
rate=120.0 Hz frame=...
  example_body_1 id=<id> valid=1 p=(...) q=(...) mean_error=...
```

### C++ acceptance test

Leave the CLI running and physically move and rotate an enabled Motive rigid body.

Confirm all of the following:

- `rate=` is close to the configured Motive stream rate;
- frame numbers continually increase;
- every expected rigid body has the correct Motive name and ID;
- while tracked, `valid=1`;
- translation changes when the rigid body is moved;
- quaternion changes when the rigid body is rotated;
- quaternions use `(x, y, z, w)` ordering;
- `q` and `-q` represent the same physical rotation;
- when tracking is lost, `valid=0`;
- an old pose may remain present in an invalid NatNet record, but it must **not** be treated as a current valid measurement;
- reacquiring the body returns to `valid=1` and live pose updates;
- Ctrl-C exits cleanly.

The raw reference frame is `motive_world`, positions are in meters, and no axis conversion, filtering, calibration, or stale-pose replacement is performed by the core library.

### If the C++ test says `no frames received`

Do not continue to Python or ROS 2 yet.

Check, in order:

1. Motive streaming is enabled.
2. `MOCAP_SERVER` is the actual Motive computer address.
3. `MOCAP_LOCAL` is the source address shown by `ip route get "$MOCAP_SERVER"`.
4. Motive is configured for the intended local interface and transmission type.
5. Routed firewalls/VPNs permit server-originated UDP traffic.
6. `tcpdump` shows Motive data traffic reaching Linux.

For unicast, a working capture commonly includes packets from server port `1511` to an ephemeral client port.

---

# Python hardware test

## 5. Install the Python package

After the standalone C++ test passes:

```bash
cd /workspace
python3 -m pip install .
```

## 6. Run the live Python test

The following test connects to the same Motive server, waits for live frames for 60 seconds, and prints the current rigid-body data once per second:

```bash
python3 - <<'PY'
import os
import time
import a2r_mocap

config = a2r_mocap.ClientConfig()
config.server_address = os.environ["MOCAP_SERVER"]
config.local_address = os.environ["MOCAP_LOCAL"]

client = a2r_mocap.MocapClient(config)

try:
    client.connect()

    info = client.server_info()
    print(
        "server:",
        info.application_name,
        info.application_version.major,
        info.application_version.minor,
        info.application_version.patch,
    )

    end = time.monotonic() + 60
    next_report = 0.0

    while time.monotonic() < end:
        frame = client.wait_for_next_frame(1.0)

        if frame is None:
            raise RuntimeError("timed out waiting for a NatNet frame")

        now = time.monotonic()
        if now < next_report:
            continue

        print(
            "frame",
            frame.timing.frame_number,
            "reference_frame=",
            frame.reference_frame,
            "receive_age=",
            round(frame.timing.receive_age_seconds, 4),
        )

        for body in frame.rigid_bodies:
            p = body.pose.position
            q = body.pose.orientation
            print(
                " ",
                body.name,
                "id=",
                body.id,
                "valid=",
                body.tracking_valid,
                "p=",
                (p.x, p.y, p.z),
                "q=",
                (q.x, q.y, q.z, q.w),
                "mean_error=",
                body.mean_error,
            )

        next_report = now + 1.0
finally:
    client.disconnect()
PY
```

While it runs, move/rotate the same rigid body and deliberately cause/recover from tracking loss.

### Python acceptance test

Confirm:

- the server information is reported successfully;
- frame numbers continually increase;
- `reference_frame` is `motive_world`;
- names and IDs match the standalone C++ CLI;
- tracked poses change as the body moves;
- `tracking_valid` becomes `True` when tracked;
- `tracking_valid` becomes `False` after tracking loss;
- tracking recovery returns to `True` and live updates;
- a `None` return from `wait_for_next_frame()` is a normal wait timeout, not a pose value;
- `receive_age_seconds` is a monotonic receive-age measurement, not an epoch timestamp.

If Python fails while the standalone C++ CLI still works against the same addresses, investigate the Python installation/binding layer before changing the network or Motive configuration.

---

# ROS 2 hardware test

## 7. Build the ROS 2 packages

Inside the Docker container:

```bash
source /opt/ros/humble/setup.bash
cd /workspace

colcon build --symlink-install \
  --packages-select a2r_mocap a2r_mocap_ros \
  --event-handlers console_direct+

source /workspace/install/setup.bash
```

## 8. Start the ROS 2 mocap node in raw `motive_world`

```bash
export MOCAP_SERVER=<motive-ip>
export MOCAP_LOCAL=<local-client-ip>

ros2 run a2r_mocap_ros a2r_mocap_node --ros-args \
  -p server_address:="$MOCAP_SERVER" \
  -p local_address:="$MOCAP_LOCAL" \
  -p target_frame:=motive_world
```

Leave this terminal running.

The node may produce little or no console output during normal operation.

## 9. Attach a second shell for ROS inspection

On the **host**, open another terminal and attach to the already-running development container:

```bash
cd /path/to/a2r_mocap
make -C docker/dev attach
```

Inside the second container shell:

```bash
source /opt/ros/humble/setup.bash
source /workspace/install/setup.bash

export BODY=<exact-motive-rigid-body-name>
```

Example:

```bash
export BODY=example_body_1
```

## 10. Verify the ROS node and parameters

```bash
ros2 node list
```

Expected node:

```text
/a2r_mocap_node
```

Optional parameter checks:

```bash
ros2 param get /a2r_mocap_node server_address
ros2 param get /a2r_mocap_node local_address
ros2 param get /a2r_mocap_node target_frame
ros2 param get /a2r_mocap_node publish_pose_topics
ros2 param get /a2r_mocap_node publish_tf
```

For the raw test, `target_frame` should be `motive_world`, and pose/TF publication should be enabled.

## 11. Verify the pose topic

First list topics:

```bash
ros2 topic list | sort
```

While the rigid body is valid in Motive, expect:

```text
/mocap/<body-name>/pose
```

For example:

```text
/mocap/example_body_1/pose
```

Important behavior: the node creates a rigid body's pose publisher lazily after it receives a **valid** frame for that body. If the body has never been valid since node startup, the `/mocap/<body>/pose` topic may not exist yet.

Once the body is valid:

```bash
ros2 topic echo --once "/mocap/${BODY}/pose"
```

Expected structure:

```yaml
header:
  stamp: ...
  frame_id: motive_world
pose:
  position:
    x: ...
    y: ...
    z: ...
  orientation:
    x: ...
    y: ...
    z: ...
    w: ...
```

Check the rate:

```bash
ros2 topic hz "/mocap/${BODY}/pose"
```

The rate should be close to Motive's stream rate while tracking is valid.

## 12. Verify TF

```bash
ros2 run tf2_ros tf2_echo motive_world "$BODY" -r 10 -p 6
```

The transform should use:

```text
parent: motive_world
child:  <body-name>
```

For a stationary body, translation and quaternion should agree with the corresponding `/mocap/<body>/pose` message.

An initial `tf2_echo` warning that a frame does not exist can occur before the first valid transform has been broadcast. If live transforms immediately follow, that initial warning alone is not a failure.

## 13. Verify ROS tracking-loss behavior

The ROS node intentionally publishes **only valid rigid bodies**.

Watch the pose topic:

```bash
ros2 topic echo "/mocap/${BODY}/pose"
```

While Motive reports the body valid, messages should continue. Deliberately occlude or lose the body. New pose messages for that body should stop. Reacquire it and verify publication resumes.

After a publisher has been created, the topic can remain visible in `ros2 topic list` while tracking is lost; the important condition is that new pose messages stop.

To verify TF publication directly:

```bash
ros2 topic echo /tf \
  --filter "any(t.child_frame_id == '${BODY}' for t in m.transforms)"
```

When tracking is lost, new matching `/tf` messages should stop; they should resume after reacquisition.

Do not use `tf2_echo` alone to prove that publication stopped, because TF2 can retain the last transform in its cache.

### ROS raw-path acceptance test

The raw ROS hardware path passes when all of the following are true:

- `/a2r_mocap_node` is running;
- `/mocap/<body>/pose` appears after the body becomes valid;
- `frame_id` is `motive_world`;
- the pose publication rate is close to Motive's configured rate;
- the pose matches the C++/Python rigid-body pose for a stationary body;
- `motive_world -> <body>` is broadcast on TF;
- TF matches the pose topic;
- pose and TF publication stop when tracking becomes invalid;
- publication resumes after reacquisition.

---

# Non-raw target frame: currently unresolved

The ROS node supports a `target_frame` parameter and is intended to transform raw `motive_world` poses when TF2 provides:

```text
target_frame <- motive_world
```

However, this hardware path is **not yet considered validated** in this guide.

A test using a static transform and:

```bash
-p target_frame:=lab_world
```

produced:

```text
Cannot transform motive_world to lab_world: "lab_world" passed to lookupTransform argument target_frame does not exist.
```

Until this path is debugged and a reproducible passing procedure is established, use `target_frame:=motive_world` for hardware acceptance and do not claim the non-raw target-frame path has passed based on this document.

Once fixed, this section should be updated with the exact passing test.

---

# Troubleshooting summary

## C++ connects but reports no frames

Likely causes include:

- Motive streaming is disabled;
- wrong Motive/server IP;
- wrong client/local IP;
- wrong Motive local interface;
- unicast/multicast mismatch;
- routed firewall blocks new Motive-to-client UDP flows.

Use:

```bash
ip route get "$MOCAP_SERVER"
sudo tcpdump -l -nn -i any "host $MOCAP_SERVER and udp"
```

## C++ works but Python fails

Keep Motive/network configuration unchanged and investigate the Python package installation or bindings:

```bash
python3 -m pip install .
python3 -c 'import a2r_mocap; print(a2r_mocap)'
```

## Python works but ROS pose topic is missing

Check:

```bash
ros2 node list
ros2 param get /a2r_mocap_node server_address
ros2 param get /a2r_mocap_node local_address
ros2 param get /a2r_mocap_node target_frame
ros2 topic list | sort
```

Then make sure the body is currently **valid** in Motive. The ROS node skips invalid bodies and may not create the pose publisher until the first valid frame arrives.

Also verify the rigid-body name is valid for ROS:

```text
[A-Za-z][A-Za-z0-9_]*
```

## Motive names changed while a client is running

Restart the CLI, Python process, or ROS node after changing Motive rigid-body definitions/names so the client reconnects and refreshes its rigid-body description map.

## Connectivity is repaired while a client is running

The current implementation does not automatically reconnect after connection failure. Restart the CLI, Python process, or ROS node after repairing connectivity.

---

# Validated hardware behavior

Real-hardware validation has confirmed the following behavior:

```text
Transport:               NatNet unicast
Observed stream rate:    approximately 120 Hz in the validated setup
Observed data traffic:   <motive-ip>:1511 -> <client-ip>:<ephemeral-port>
Raw reference frame:     motive_world
```

Exact site-specific IP addresses, hostnames, interface names, VPN topology, and rigid-body configuration are intentionally omitted from this public guide.

The validated sequence passed:

```text
Motive/NatNet network stream
        -> standalone C++
        -> Python bindings
        -> ROS 2 PoseStamped
        -> ROS 2 TF
```

The non-raw ROS `target_frame` transform path remains excluded from this passing sequence until separately resolved.
