IMAGE_NAME ?= a2r-mocap-humble
CONTAINER_NAME ?= a2r-mocap-dev
DOMAIN_ID ?= 0

# Resolve paths from this Makefile rather than from the caller's current
# directory. This makes both `cd docker/dev && make ...` and
# `make -C docker/dev ...` work correctly.
DEV_DIR := $(abspath $(dir $(lastword $(MAKEFILE_LIST))))
PROJECT_ROOT ?= $(abspath $(DEV_DIR)/../..)
STATE_DIR ?= $(HOME)/.cache/a2r_mocap
HISTORY_FILE ?= $(STATE_DIR)/bash_history

.PHONY: build verify run attach stop test clean

build:
	docker build -t $(IMAGE_NAME) -f "$(DEV_DIR)/Dockerfile" "$(DEV_DIR)"

# Proves that the Docker image supplies the development environment required by
# a2r_mocap without requiring ROS 2 on the host.
verify:
	docker run --rm \
		--network host \
		--env ROS_DOMAIN_ID=$(DOMAIN_ID) \
		$(IMAGE_NAME) \
		bash -lc 'source /opt/ros/humble/setup.bash && \
			echo "ROS_DISTRO=$$ROS_DISTRO" && \
			test "$$ROS_DISTRO" = "humble" && \
			ros2 --help >/dev/null && \
			colcon --help >/dev/null && \
			rosdep --version >/dev/null && \
			cmake --version | head -n 1 && \
			c++ --version | head -n 1 && \
			python3 --version && \
			python3 -m pip --version && \
			pkg-config --exists eigen3 && \
			ros2 pkg prefix rclcpp >/dev/null && \
			ros2 pkg prefix geometry_msgs >/dev/null && \
			ros2 pkg prefix tf2 >/dev/null && \
			ros2 pkg prefix tf2_ros >/dev/null && \
			echo "a2r_mocap Docker development environment OK"'

# Start the disposable development container. The repository remains on the
# host and is bind-mounted at /workspace, so edits are immediately visible.
run:
	mkdir -p "$(STATE_DIR)"
	touch "$(HISTORY_FILE)"
	docker run -it --rm \
		--name $(CONTAINER_NAME) \
		--network host \
		--env ROS_DOMAIN_ID=$(DOMAIN_ID) \
		--volume "$(PROJECT_ROOT):/workspace" \
		--volume "$(HISTORY_FILE):/root/.bash_history" \
		--workdir /workspace \
		$(IMAGE_NAME)

# Open another shell in an already-running development container.
attach:
	docker exec -it $(CONTAINER_NAME) /bin/bash

stop:
	-docker stop $(CONTAINER_NAME)

# Use after the repository contains the planned colcon packages/tests.
# The build/install/log directories are intentionally written into the mounted
# host checkout, exactly as they would be in a normal ROS 2 workspace.
test:
	docker run --rm \
		--network host \
		--env ROS_DOMAIN_ID=$(DOMAIN_ID) \
		--volume "$(PROJECT_ROOT):/workspace" \
		--workdir /workspace \
		$(IMAGE_NAME) \
		bash -lc 'source /opt/ros/humble/setup.bash && \
			colcon build --symlink-install --event-handlers console_direct+ && \
			source install/setup.bash && \
			colcon test --event-handlers console_direct+ && \
			colcon test-result --verbose'

# Removes only the Docker image. It does not delete repository source or
# colcon build/install/log directories from the host checkout.
clean:
	-docker image rm $(IMAGE_NAME)

# Optional Viser viewer; connection addresses are supplied only at runtime.
MOCAP_SERVER ?=
MOCAP_LOCAL ?=
VISER_HOST ?= 127.0.0.1
VISER_PORT ?= 8080
VIEWER_PREFIX := /workspace/install/visualizer
VIEWER_STAMP := $(PROJECT_ROOT)/install/visualizer/.installed
VIEWER_INPUTS := $(PROJECT_ROOT)/pyproject.toml \
	$(PROJECT_ROOT)/core/CMakeLists.txt \
	$(PROJECT_ROOT)/core/python/bindings.cpp \
	$(wildcard $(PROJECT_ROOT)/core/python/a2r_mocap/*.py) \
	$(wildcard $(PROJECT_ROOT)/core/src/*.cpp) \
	$(wildcard $(PROJECT_ROOT)/core/include/a2r_mocap/*.hpp) \
	$(wildcard $(PROJECT_ROOT)/core/vendor/natnet/include/*.h) \
	$(PROJECT_ROOT)/core/vendor/natnet/lib/libNatNet.so \
	$(wildcard $(PROJECT_ROOT)/core/cmake/*.in) \
	$(PROJECT_ROOT)/docker/dev/Dockerfile
VIEWER_DOCKER = docker run --rm --init --network host \
	--user "$(shell id -u):$(shell id -g)" \
	--volume "$(PROJECT_ROOT):/workspace" --workdir /workspace
VIEWER_COMMAND = $(VIEWER_DOCKER) --env PYTHONPATH="$(VIEWER_PREFIX)" \
	$(IMAGE_NAME) python3 -m a2r_mocap.visualizer

.PHONY: visualizer-install visualizer visualizer-demo visualizer-test

$(VIEWER_STAMP): $(VIEWER_INPUTS)
	$(VIEWER_DOCKER) $(IMAGE_NAME) python3 -m pip install --no-cache-dir \
		--no-deps --upgrade --target "$(VIEWER_PREFIX)" .
	touch "$@"

visualizer-install: $(VIEWER_STAMP)

visualizer: $(VIEWER_STAMP)
	@test -n "$(MOCAP_SERVER)" || { echo "Set MOCAP_SERVER=<motive-ip>" >&2; exit 2; }
	@test -n "$(MOCAP_LOCAL)" || { echo "Set MOCAP_LOCAL=<client-ip>" >&2; exit 2; }
	$(VIEWER_COMMAND) --server "$(MOCAP_SERVER)" --local "$(MOCAP_LOCAL)" \
		--host "$(VISER_HOST)" --port "$(VISER_PORT)"

visualizer-demo: $(VIEWER_STAMP)
	$(VIEWER_COMMAND) --demo --host "$(VISER_HOST)" --port "$(VISER_PORT)"

visualizer-test: $(VIEWER_STAMP)
	$(VIEWER_DOCKER) --env PYTHONPATH="$(VIEWER_PREFIX)" \
		$(IMAGE_NAME) python3 -m unittest discover -s tests -v
