# a2r_mocap Docker Development Environment

This directory defines the canonical ROS 2 development environment for
`a2r_mocap`. A contributor's host computer needs Docker and GNU Make, but does
**not** need a local ROS 2 installation.

The design follows a simple development model:

- ROS 2 Humble and build dependencies live in the Docker image.
- The actual `a2r_mocap` repository stays on the host.
- The repository is bind-mounted at `/workspace` inside the container.
- Source code is never copied into the image.
- Development containers are disposable (`--rm`).
- Shell history persists outside the repository under `~/.cache/a2r_mocap/`.
- Docker uses the host network so ROS 2 DDS and eventual Motive/NatNet UDP
  traffic use the development computer's normal network interfaces.

This is development infrastructure only. It does not define or change the
`a2r_mocap` library architecture or implementation plan.

## Repository placement

These files live at:

```text
<repo>/
└── docker/
    └── dev/
        ├── Dockerfile
        ├── Makefile
        ├── .dockerignore
        └── README.md
```

For example, on the original development machine:

```text
/home/roy/a2r_mocap/docker/dev
```

The Makefile resolves the repository root automatically as two directories
above itself. It therefore works either from this directory or with `make -C`.

## Host prerequisites

The host needs:

- Docker
- GNU Make

ROS 2, `colcon`, Eigen, and the ROS development packages are intentionally
provided by the container instead of being installed on the host.

Check the host prerequisites with:

```bash
docker --version
make --version
```

## First-time environment validation

From the repository root:

```bash
make -C docker/dev build
make -C docker/dev verify
```

Or equivalently:

```bash
cd docker/dev
make build
make verify
```

`make verify` checks the container for:

- ROS 2 Humble
- the `ros2` CLI
- `colcon`
- `rosdep`
- CMake
- a C++ compiler
- Python 3 and pip
- Eigen3
- `rclcpp`
- `geometry_msgs`
- `tf2`
- `tf2_ros`

A successful run ends with:

```text
a2r_mocap Docker development environment OK
```

Until this has been run successfully on a real development computer, this
Docker scaffold should be considered **unverified**.

## Interactive development

Start the development container:

```bash
make -C docker/dev run
```

The shell opens at:

```text
/workspace
```

`/workspace` is the actual host checkout of `a2r_mocap`, not a copied snapshot.
Editing files on the host therefore changes the files seen inside the container
immediately.

To open another shell in the same running container:

```bash
make -C docker/dev attach
```

Interactive shells automatically source:

```bash
source /opt/ros/humble/setup.bash
```

If `/workspace/install/setup.bash` exists from an earlier build, that overlay is
also sourced automatically.

## Building and testing implementation code

Once the planned ROS packages and tests exist, the standard fresh-container
validation is:

```bash
make -C docker/dev test
```

That runs:

```bash
colcon build --symlink-install
source install/setup.bash
colcon test
colcon test-result --verbose
```

Because the repository is bind-mounted, normal colcon outputs (`build/`,
`install/`, and `log/`) are created in the host checkout. The repository's
`.gitignore` should ignore those directories.

For interactive work, the same commands can be run after `make run`.

## Adding dependencies

Do not rely on packages installed manually inside a disposable development
container.

If `a2r_mocap` requires another system-level development dependency, encode it
in this Dockerfile and rebuild the image. ROS package dependencies should also
be declared normally in the package metadata created by the implementation.
Python build/runtime dependencies should be declared in the Python project
metadata rather than being installed ad hoc.

After changing the Dockerfile:

```bash
make -C docker/dev build
make -C docker/dev verify
```

## ROS domain

The default is:

```make
DOMAIN_ID ?= 0
```

Override it when isolation from other ROS 2 systems on the same network is
needed:

```bash
make -C docker/dev run DOMAIN_ID=42
```

`ROS_DOMAIN_ID` affects ROS 2/DDS discovery. It does not configure NatNet.

## Networking

The container uses:

```text
--network host
```

This is deliberate for a Linux robotics development machine. It avoids Docker
bridge/NAT complications for ROS 2 DDS and for eventual Motive/NatNet UDP
traffic.

The container does **not** use `--privileged`. Network-based mocap development
does not by itself require unrestricted host-device access. Add narrowly scoped
hardware/device access later only if a concrete implementation requirement
proves it necessary.

## What this scaffold does not do

This directory intentionally does **not** implement `a2r_mocap` itself. In
particular, it does not create:

- the ROS package(s);
- the ROS-independent core library;
- NatNet client integration;
- messages or topic APIs;
- transforms or calibration logic;
- Python bindings;
- project-specific planner integration.

Those remain implementation-plan work. This Docker directory only provides a
reproducible development and test environment so the absence of ROS 2 on a
contributor's host is not an implementation blocker.

## Viser visualizer

The image includes the pinned optional Viser dependency. Install the current
Python bindings into the bind-mounted checkout with:

```bash
make -C docker/dev visualizer-install
```

Launch the live viewer with caller-supplied network addresses:

```bash
make -C docker/dev visualizer \
  MOCAP_SERVER="<motive-ip>" MOCAP_LOCAL="<local-client-ip>"
```

Or launch synthetic poses with `make -C docker/dev visualizer-demo`.
Both targets start a disposable container using host networking without
privileged mode. The browser binds to localhost; `VISER_HOST` and `VISER_PORT`
override its bind address and requested port. The installed package lives in
the ignored `install/visualizer` directory, so restarting a container does not
lose it. Launch/test targets refresh the package when source files change. Dependencies
and Python/native execution remain inside the container.
