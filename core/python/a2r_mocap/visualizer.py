"""Browser visualizer for NatNet markers, rigid-body wireframes, and camera calibration.

Viser is an optional dependency. This module never sends robot commands or
changes the tracking coordinate frame.
"""
from __future__ import annotations

import argparse
from collections import deque
from itertools import combinations
from dataclasses import dataclass, field
import math
import signal
import threading
import time
from typing import Any, Optional, Tuple


@dataclass(frozen=True)
class Body:
    id: int
    name: str
    valid: bool
    position: Tuple[float, float, float]
    xyzw: Tuple[float, float, float, float]
    mean_error: float = 0.0


@dataclass(frozen=True)
class Point:
    id: int
    model_id: int
    member_id: int
    position: Tuple[float, float, float]
    inferred: bool = False
    unlabeled: bool = False


@dataclass(frozen=True)
class Snapshot:
    frame_number: int
    received_at: float
    bodies: Tuple[Body, ...]
    latency_ms: Optional[float] = None
    points: Tuple[Point, ...] = ()


def viser_rotation(xyzw):
    """Validate and convert NatNet xyzw to the normalized wxyz Viser expects."""
    if len(xyzw) != 4 or not all(math.isfinite(v) for v in xyzw):
        raise ValueError("Non-finite or malformed quaternion")
    norm = math.sqrt(sum(v * v for v in xyzw))
    if not math.isfinite(norm) or norm < 1e-12:
        raise ValueError("Zero quaternion")
    x, y, z, w = (v / norm for v in xyzw)
    return w, x, y, z


def current_bodies(snapshot, now, stale_after):
    """Never present invalid, missing, malformed, or stale poses as live."""
    if snapshot is None or now - snapshot.received_at > stale_after:
        return {}
    result = {}
    for body in snapshot.bodies:
        if not body.valid or not all(math.isfinite(v) for v in body.position):
            continue
        try:
            viser_rotation(body.xyzw)
        except ValueError:
            continue
        result[body.id] = body
    return result


def current_points(snapshot, now, stale_after, *, inferred=True, unlabeled=True):
    """Keep measured points during body loss; hide stale and untrusted fills."""
    if snapshot is None or now - snapshot.received_at > stale_after:
        return ()
    valid_ids = current_bodies(snapshot, now, stale_after)
    return tuple(p for p in snapshot.points
                 if all(math.isfinite(v) for v in p.position)
                 and (not p.unlabeled or unlabeled)
                 and (not p.inferred or (inferred and p.model_id in valid_ids)))


def connections(points, valid_body_ids):
    """All pairs within each tracked body; never connect separate assets."""
    groups = {}
    for point in points:
        if not point.unlabeled and point.model_id in valid_body_ids:
            groups.setdefault(point.model_id, []).append(point)
    return tuple((a, b) for group in groups.values() for a, b in combinations(group, 2))


def camera_position(position, source_up, target_up):
    """Explicit camera-description basis conversion, separate from live data."""
    x, y, z = position
    if source_up == target_up:
        return x, y, z
    return (x, -z, y) if source_up == "y" else (x, z, -y)


def camera_distance(radius, aspect, vertical_fov):
    """Fit a bounding sphere along the narrower viewport dimension."""
    vertical_half = vertical_fov / 2
    horizontal_half = math.atan(math.tan(vertical_half) * max(0.05, aspect))
    return max(0.25, radius * 1.25 / math.sin(min(vertical_half, horizontal_half)))


def snapshot_from_frame(frame, now):
    age = frame.timing.receive_age_seconds
    received_at = now - age if math.isfinite(age) and age >= 0 else -math.inf
    latency = frame.timing.client_latency_seconds
    markers = tuple(getattr(frame, "markers", ()))
    points = [
        Point(m.id, m.model_id, m.member_id,
              (m.position.x, m.position.y, m.position.z),
              m.occluded or m.model_filled, m.unlabeled)
        for m in markers if m.point_cloud_solved or m.model_filled
    ]
    # NatNet also repeats unlabeled points in OtherMarkers. Avoid double dots.
    if not any(m.unlabeled for m in markers):
        points.extend(Point(-(i + 1), 0, i, (v.x, v.y, v.z), unlabeled=True)
                      for i, v in enumerate(getattr(frame, "unlabeled_markers", ())))
    return Snapshot(
        frame.timing.frame_number, received_at,
        tuple(Body(b.id, b.name, b.tracking_valid,
                   (b.pose.position.x, b.pose.position.y, b.pose.position.z),
                   (b.pose.orientation.x, b.pose.orientation.y,
                    b.pose.orientation.z, b.pose.orientation.w),
                   b.mean_error) for b in frame.rigid_bodies),
        latency * 1000 if latency is not None and math.isfinite(latency) else None,
        tuple(points),
    )


def demo_snapshot(elapsed, now, valid=True):
    yaw = elapsed * 0.5
    position = (0.3 * math.cos(yaw), 0.3 * math.sin(yaw),
                0.35 + 0.1 * math.sin(elapsed))
    body = Body(1, "Demo four-marker body", valid, position,
                (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)))
    points = []
    for i, (x, y, z) in enumerate(((.06, .07, .0), (.07, -.05, .0),
                                  (-.07, .06, .003), (-.05, -.07, .001))):
        points.append(Point(65537 + i, 1, i + 1,
                            (position[0] + x * math.cos(yaw) - y * math.sin(yaw),
                             position[1] + x * math.sin(yaw) + y * math.cos(yaw),
                             position[2] + z)))
    return Snapshot(int(elapsed * 120), now, (body,), points=tuple(points))


@dataclass
class BodyVisual:
    frame: Any
    label: Any
    trail: Any
    pivot: Any
    history: deque = field(default_factory=lambda: deque(maxlen=3600))
    last_frame: int = -1


class Viewer:
    def __init__(self, args):
        import numpy as np
        import viser

        self.np = np
        self.args = args
        self.server = viser.ViserServer(host=args.host, port=args.port,
                                        label="A2R Motion Capture")
        self.server.gui.configure_theme(
            control_width="medium", dark_mode=True, brand_color=(20, 184, 166),
            show_share_button=False,
        )
        self.server.scene.set_up_direction("+" + args.up_axis)
        self.server.scene.add_grid(
            "/floor", width=6, height=6, cell_size=0.1, section_size=1.0,
            plane="xy" if args.up_axis == "z" else "xz",
        )
        self.server.scene.add_frame("/origin", axes_length=0.06, axes_radius=0.001)
        self.server.initial_camera.position = (1.1, -1.4, 0.9) if args.up_axis == "z" else (1.1, 0.9, -1.4)
        self.server.initial_camera.look_at = (0.0, 0.0, 0.2) if args.up_axis == "z" else (0.0, 0.2, 0.0)

        self.reconnect = threading.Event()
        self.clear_requested = threading.Event()
        self.focus_requested = threading.Event()
        self.fit_requested = threading.Event()
        self.visuals = {}
        self.camera_visuals = []
        self.camera_data = ()
        self.point_labels = {}
        self.point_cloud = self.server.scene.add_point_cloud(
            "/markers", points=np.zeros((1, 3), dtype=np.float32),
            colors=np.zeros((1, 3), dtype=np.uint8), point_size=0.012,
            point_shape="circle", visible=False)
        self.links = self.server.scene.add_line_segments(
            "/connections", points=np.zeros((1, 2, 3), dtype=np.float32),
            colors=np.zeros((1, 2, 3), dtype=np.uint8), line_width=3, visible=False)
        self.known = {}
        self.labels = {}

        gui = self.server.gui
        gui.add_markdown(
            "**Motion capture setup**\n\n"
            "Meters · X red / Y green / Z blue\n\n"
            "Magenta: rigid-body origin · teal: observed markers · amber: Motive-filled "
            "· gray: unassigned. "
            "Lines connect markers within each tracked body. Drag to orbit; scroll to zoom."
        )
        with gui.add_folder("Stream"):
            self.mode = gui.add_text("Source", initial_value="DEMO" if args.demo else args.server, disabled=True)
            self.status = gui.add_text("Status", initial_value="Starting", disabled=True)
            self.rate = gui.add_text("Received rate", initial_value="—", disabled=True)
            self.frame_number = gui.add_text("Frame", initial_value="—", disabled=True)
            self.age = gui.add_text("Frame age", initial_value="—", disabled=True)
            self.counts = gui.add_text("Visible geometry", initial_value="—", disabled=True)
            self.latency = gui.add_text("SDK latency", initial_value="—", disabled=True)
            reconnect = gui.add_button("Reconnect" if not args.demo else "Reset demo")
            reconnect.on_click(lambda _: self.reconnect.set())
        with gui.add_folder("Rigid body"):
            self.selected = gui.add_dropdown("Body", options=("No bodies",))
            self.tracking = gui.add_text("Tracking", initial_value="Waiting", disabled=True)
            self.xyz = [
                gui.add_text(axis + " (m)", initial_value="—", disabled=True)
                for axis in ("X", "Y", "Z")
            ]
            self.quaternion = gui.add_text("Quaternion xyzw", initial_value="—", disabled=True)
            self.fit = gui.add_text("Fit residual (m)", initial_value="—", disabled=True)
            gui.add_markdown("XYZ is the Motive rigid-body origin (configured pivot), "
                             "not the marker centroid. All positions use the same world frame.")
            gui.add_button("Focus selected body").on_click(lambda _: self.focus_requested.set())
        with gui.add_folder("Marker position"):
            self.selected_marker = gui.add_dropdown("Marker", options=("No markers",))
            self.marker_kind = gui.add_text("Marker state", initial_value="—", disabled=True)
            self.marker_xyz = [gui.add_text(axis + " marker (m)", initial_value="—", disabled=True)
                               for axis in ("X", "Y", "Z")]
        with gui.add_folder("View"):
            self.show_pivots = gui.add_checkbox("Show body origins", initial_value=True)
            self.axes = gui.add_checkbox("Show body axes", initial_value=True)
            self.names = gui.add_checkbox("Show names", initial_value=True)
            self.trails = gui.add_checkbox("Show trails", initial_value=False)
            self.show_points = gui.add_checkbox("Show markers", initial_value=True)
            self.show_links = gui.add_checkbox("Show connections", initial_value=True)
            self.show_inferred = gui.add_checkbox("Show Motive-filled markers", initial_value=True)
            self.show_unlabeled = gui.add_checkbox("Show unassigned markers", initial_value=True)
            self.show_marker_ids = gui.add_checkbox("Show marker IDs", initial_value=False)
            self.show_cameras = gui.add_checkbox("Show cameras", initial_value=False)
            self.camera_up = gui.add_dropdown("Camera description up axis",
                                              options=("y", "z"), initial_value="y")
            gui.add_button("Fit whole setup").on_click(lambda _: self.fit_requested.set())
            self.only_selected = gui.add_checkbox("Only selected body", initial_value=False)
            self.trail_seconds = gui.add_slider("Trail seconds", min=1, max=30, step=1, initial_value=5)
            gui.add_button("Clear trails").on_click(lambda _: self.clear_requested.set())
            if args.demo:
                self.demo_valid = gui.add_checkbox("Demo tracking valid", initial_value=True)
                self.demo_paused = gui.add_checkbox("Pause demo stream", initial_value=False)
        self.server.gui.add_markdown(
            "Poses are shown in the streamed world frame. The viewer does not "
            "swap live marker axes or change Motive calibration. Connections are all "
            "marker pairs, not Motive custom sticks. Camera descriptions have a separate "
            "up-axis selector (the lab's descriptions arrive Y-up). Invalid poses disappear; "
            f"a stream older than {args.stale_after:g} s is marked stale."
        )

    def _make_visual(self, body):
        root = "/bodies/" + str(body.id)
        frame = self.server.scene.add_frame(root, axes_length=0.08, axes_radius=0.0015)
        pivot = self.server.scene.add_icosphere(root + "/origin", radius=0.004,
                                               color=(230, 90, 210), subdivisions=2)
        label = self.server.scene.add_label(root + "/name", text=body.name + " [" + str(body.id) + "]",
                                             position=(0.0, 0.0, 0.08))
        trail = self.server.scene.add_line_segments(
            "/trails/" + str(body.id),
            points=self.np.zeros((1, 2, 3), dtype=self.np.float32),
            colors=self.np.array([[[20, 184, 166], [20, 184, 166]]], dtype=self.np.uint8),
            line_width=3.0, visible=False,
        )
        self.visuals[body.id] = BodyVisual(frame, label, trail, pivot)

    def set_scene(self, scene):
        for handle in self.camera_visuals:
            handle.remove()
        self.camera_visuals.clear()
        self.camera_data = tuple(scene.cameras) if scene else ()
        for i, camera in enumerate(self.camera_data):
            handle = self.server.scene.add_box(
                f"/cameras/{i}", dimensions=(0.10, 0.06, 0.07),
                color=(130, 155, 190), visible=False)
            self.server.scene.add_label(f"/cameras/{i}/name", camera.name,
                                       position=(0.0, 0.0, 0.10))
            self.camera_visuals.append(handle)

    def _render_geometry(self, snapshot, now, live, selected_id):
        points = current_points(snapshot, now, self.args.stale_after,
                                inferred=self.show_inferred.value,
                                unlabeled=self.show_unlabeled.value)
        if self.only_selected.value:
            points = tuple(p for p in points if p.model_id == selected_id)
        marker_options = {
            (f"{self.known.get(p.model_id, 'Body ' + str(p.model_id))} / {p.member_id}"
             if not p.unlabeled else f"Unassigned {p.member_id}"): p for p in points}
        options = tuple(marker_options) or ("No markers",)
        if self.selected_marker.options != options:
            old = self.selected_marker.value
            self.selected_marker.options = options
            self.selected_marker.value = old if old in options else options[0]
        selected = marker_options.get(self.selected_marker.value)
        self.marker_kind.value = ("Motive-filled" if selected.inferred else
                                 "Unassigned observation" if selected.unlabeled else
                                 "Camera-observed") if selected else "Unavailable"
        for index, handle in enumerate(self.marker_xyz):
            handle.value = f"{selected.position[index]:+.4f}" if selected else "—"
        edges = connections(points, live)
        self.point_cloud.visible = self.show_points.value and bool(points)
        if points:
            self.point_cloud.points = self.np.asarray([p.position for p in points], dtype=self.np.float32)
            self.point_cloud.colors = self.np.asarray(
                [(245, 170, 55) if p.inferred else (155, 163, 175) if p.unlabeled
                 else (20, 220, 190) for p in points], dtype=self.np.uint8)
        self.links.visible = self.show_links.value and bool(edges)
        if edges:
            self.links.points = self.np.asarray(
                [[a.position, b.position] for a, b in edges], dtype=self.np.float32)
            self.links.colors = self.np.asarray(
                [[(245, 170, 55) if a.inferred or b.inferred else (20, 184, 166)] * 2
                 for a, b in edges], dtype=self.np.uint8)
        for handle in self.point_labels.values():
            handle.visible = False
        if self.show_marker_ids.value and self.show_points.value:
            # Do not retain an unbounded label cache as unlabeled IDs change.
            ids = {p.id for p in points}
            for key in set(self.point_labels) - ids:
                self.point_labels.pop(key).remove()
            for p in points:
                if p.id not in self.point_labels:
                    self.point_labels[p.id] = self.server.scene.add_label(
                        f"/marker_ids/{p.id}", text=f"{p.model_id}:{p.member_id}")
                label = self.point_labels[p.id]
                label.position = tuple(v + (.015 if i == 2 else 0) for i, v in enumerate(p.position))
                label.visible = True
        camera_positions = []
        for camera, handle in zip(self.camera_data, self.camera_visuals):
            raw = camera.pose.position
            position = camera_position((raw.x, raw.y, raw.z),
                                       self.camera_up.value, self.args.up_axis)
            handle.position = position
            # Boxes mark locations only: NatNet provides no lens/FOV calibration.
            handle.visible = self.show_cameras.value
            camera_positions.append(position)
        self.counts.value = (f"{len(points)} markers · {len(edges)} links · "
                             f"{len(self.camera_data)} cameras")
        if self.fit_requested.is_set():
            self.fit_requested.clear()
            positions = [p.position for p in points] + camera_positions
            if positions:
                bounds = self.np.asarray(positions)
                center = (bounds.min(axis=0) + bounds.max(axis=0)) / 2
                radius = max(0.1, float(self.np.linalg.norm(bounds.max(axis=0) - bounds.min(axis=0))) / 2)
                self._aim(center, radius)

    def _aim(self, center, radius):
        direction = self.np.asarray((0.7, -0.9, 0.65) if self.args.up_axis == "z"
                                    else (0.7, 0.65, -0.9))
        direction /= self.np.linalg.norm(direction)
        for client in self.server.get_clients().values():
            distance = camera_distance(radius, client.camera.aspect, client.camera.fov)
            # Setting position shifts look_at in Viser: assign the target last.
            client.camera.position = tuple(self.np.asarray(center) + direction * distance)
            client.camera.look_at = tuple(center)

    def render(self, snapshot, now, rate, error=None):
        if snapshot:
            for body in snapshot.bodies:
                self.known[body.id] = body.name
                if body.id not in self.visuals:
                    self._make_visual(body)
        labels = {f"{name} [{body_id}]": body_id for body_id, name in sorted(self.known.items())}
        options = tuple(labels) or ("No bodies",)
        if options != self.selected.options:
            old_selection = self.selected.value
            self.selected.options = options
            self.selected.value = old_selection if old_selection in options else options[0]
        self.labels = labels
        selected_id = labels.get(self.selected.value)
        live = current_bodies(snapshot, now, self.args.stale_after)
        age = max(0.0, now - snapshot.received_at) if snapshot else None
        clear = self.clear_requested.is_set()
        self.clear_requested.clear()

        with self.server.atomic():
            self._render_geometry(snapshot, now, live, selected_id)
            for body_id, visual in self.visuals.items():
                body = live.get(body_id)
                if clear or body is None:
                    visual.history.clear()
                visual.frame.visible = body is not None and (not self.only_selected.value or body_id == selected_id)
                visual.frame.show_axes = self.axes.value
                visual.pivot.visible = self.show_pivots.value
                visual.label.visible = self.names.value
                if body:
                    visual.frame.position = body.position
                    visual.frame.wxyz = viser_rotation(body.xyzw)
                    visual.label.text = body.name + " [" + str(body.id) + "]"
                    if snapshot.frame_number != visual.last_frame:
                        visual.history.append((now, body.position))
                        visual.last_frame = snapshot.frame_number
                    while visual.history and now - visual.history[0][0] > self.trail_seconds.value:
                        visual.history.popleft()
                show_trail = self.trails.value and visual.frame.visible and len(visual.history) >= 2
                visual.trail.visible = show_trail
                if show_trail:
                    points = self.np.asarray([p for _, p in visual.history], dtype=self.np.float32)
                    visual.trail.points = self.np.stack((points[:-1], points[1:]), axis=1)
                    visual.trail.colors = self.np.broadcast_to(
                        self.np.array((20, 184, 166), dtype=self.np.uint8),
                        (len(points) - 1, 2, 3),
                    ).copy()

            self.status.value = error or (
                "Waiting for frames" if snapshot is None else
                "STALE — poses hidden" if age > self.args.stale_after else
                "DEMO" if self.args.demo else "LIVE"
            )
            self.rate.value = f"{rate:.1f} Hz" if snapshot else "—"
            self.frame_number.value = str(snapshot.frame_number) if snapshot else "—"
            self.age.value = f"{age * 1000:.1f} ms" if age is not None and math.isfinite(age) else "—"
            self.latency.value = f"{snapshot.latency_ms:.1f} ms" if snapshot and snapshot.latency_ms is not None else "—"

            body = live.get(selected_id)
            self.tracking.value = (
                "Tracked" if body else "No body selected" if selected_id is None else
                "Stream stale" if snapshot is None or age > self.args.stale_after else "Tracking lost / pose unavailable"
            )
            for index, handle in enumerate(self.xyz):
                handle.value = f"{body.position[index]:+.4f}" if body else "—"
            self.quaternion.value = ", ".join(f"{v:+.3f}" for v in body.xyzw) if body else "—"
            self.fit.value = f"{body.mean_error:.6f}" if body and math.isfinite(body.mean_error) else "—"

        if self.focus_requested.is_set():
            self.focus_requested.clear()
            body = live.get(selected_id)
            if body:
                points = current_points(snapshot, now, self.args.stale_after)
                distances = [math.dist(p.position, body.position)
                             for p in points if p.model_id == body.id]
                self._aim(body.position, max([0.1] + distances))


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--server", help="Motive server address")
    parser.add_argument("--local", help="Client address on the network reaching Motive")
    parser.add_argument("--demo", action="store_true", help="Show synthetic poses without contacting Motive")
    parser.add_argument("--host", default="127.0.0.1", help="Browser server bind address")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--fps", type=float, default=30.0, help="Maximum browser scene update rate")
    parser.add_argument("--stale-after", type=float, default=0.5, help="Hide poses after this many seconds without a fresh frame")
    parser.add_argument("--up-axis", choices=("z", "y"), default="z", help="Camera/grid up direction; does not transform pose data")
    args = parser.parse_args(argv)
    if not args.demo and (not args.server or not args.local):
        parser.error("--server and --local are required unless --demo is used")
    if not 1 <= args.port <= 65535:
        parser.error("--port must be in 1..65535")
    if not math.isfinite(args.fps) or not 1 <= args.fps <= 120:
        parser.error("--fps must be in 1..120")
    if not math.isfinite(args.stale_after) or args.stale_after <= 0:
        parser.error("--stale-after must be positive")
    return args


def main(argv=None):
    args = parse_args(argv)
    try:
        viewer = Viewer(args)
    except ImportError as error:
        raise SystemExit("Install the optional visualizer dependencies: pip install '.[visualizer]'") from error
    print(f"Open http://{viewer.server.get_host()}:{viewer.server.get_port()}", flush=True)
    print("DEMO: synthetic poses" if args.demo else f"NatNet unicast: server={args.server}, local={args.local}", flush=True)
    viewer.reconnect.set()
    client = None
    snapshot = None
    error = None
    started = time.monotonic()
    rate_start = started
    frame_count = 0
    rate = 0.0
    last_render = 0.0
    def terminate(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, terminate)
    try:
        while True:
            if viewer.reconnect.is_set():
                viewer.reconnect.clear()
                if client:
                    client.disconnect()
                    client = None
                snapshot = None
                viewer.set_scene(None)
                frame_count = 0
                started = rate_start = time.monotonic()
                rate = 0.0
                error = None
                viewer.render(None, started, 0.0, "Connecting" if not args.demo else "DEMO")
                if not args.demo:
                    from . import ClientConfig, MocapClient
                    config = ClientConfig()
                    config.server_address = args.server
                    config.local_address = args.local
                    candidate = MocapClient(config)
                    try:
                        candidate.connect()
                        viewer.set_scene(candidate.scene_description())
                        client = candidate
                    except Exception as exc:
                        candidate.disconnect()
                        error = "Connection failed: " + str(exc)
                        print(error, flush=True)
            now = time.monotonic()
            if args.demo:
                time.sleep(1.0 / 120)
                if not viewer.demo_paused.value:
                    elapsed = now - started
                    snapshot = demo_snapshot(elapsed, now, viewer.demo_valid.value)
                    frame_count += 1
            elif client:
                try:
                    frame = client.wait_for_next_frame(0.05)
                    if frame is not None:
                        snapshot = snapshot_from_frame(frame, time.monotonic())
                        frame_count += 1
                except Exception as exc:
                    error = "Receive failed: " + str(exc)
                    client.disconnect()
                    client = None
                    print(error, flush=True)
            else:
                time.sleep(0.02)
            now = time.monotonic()
            if now - rate_start >= 1:
                rate = frame_count / (now - rate_start)
                rate_start, frame_count = now, 0
            if now - last_render >= 1.0 / args.fps:
                viewer.render(snapshot, now, rate, error)
                last_render = now
    except KeyboardInterrupt:
        pass
    finally:
        if client:
            client.disconnect()
        viewer.server.stop()


if __name__ == "__main__":
    main()
