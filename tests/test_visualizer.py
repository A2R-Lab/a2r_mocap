import math
import unittest
from types import SimpleNamespace

from a2r_mocap.visualizer import Body, Snapshot, current_bodies, parse_args, snapshot_from_frame, viser_rotation, Point, current_points, connections, camera_position, demo_snapshot, camera_distance


class VisualizerTest(unittest.TestCase):
    def body(self, **changes):
        values = dict(id=11, name="Drone with spaces", valid=True,
                      position=(1.0, 2.0, 3.0), xyzw=(0.0, 0.0, 0.0, 1.0))
        values.update(changes)
        return Body(**values)

    def test_natnet_quaternion_is_reordered_and_normalized(self):
        half = math.sqrt(0.5)
        rotation = viser_rotation((0.0, 0.0, half * 2, half * 2))
        self.assertAlmostEqual(rotation[0], half)
        self.assertAlmostEqual(rotation[3], half)
        self.assertEqual(rotation[1:3], (0.0, 0.0))

    def test_tracking_loss_and_recovery_do_not_reuse_old_pose(self):
        tracked = Snapshot(1, 10.0, (self.body(),))
        self.assertIn(11, current_bodies(tracked, 10.1, 0.5))
        lost = Snapshot(2, 10.2, (self.body(valid=False),))
        self.assertEqual(current_bodies(lost, 10.3, 0.5), {})
        recovered = Snapshot(3, 10.4, (self.body(position=(4.0, 5.0, 6.0)),))
        self.assertEqual(current_bodies(recovered, 10.5, 0.5)[11].position, (4.0, 5.0, 6.0))

    def test_stream_timeout_and_missing_body_hide_geometry(self):
        frame = Snapshot(1, 10.0, (self.body(),))
        self.assertEqual(current_bodies(frame, 10.6, 0.5), {})
        self.assertEqual(current_bodies(Snapshot(2, 10.1, ()), 10.2, 0.5), {})
        self.assertEqual(current_bodies(None, 10.2, 0.5), {})

    def test_nonfinite_positions_and_bad_rotations_are_not_live(self):
        for body in (
            self.body(position=(math.nan, 0.0, 0.0)),
            self.body(xyzw=(0.0, 0.0, 0.0, 0.0)),
            self.body(xyzw=(0.0, math.inf, 0.0, 1.0)),
        ):
            self.assertEqual(current_bodies(Snapshot(1, 10.0, (body,)), 10.1, 0.5), {})

    def test_raw_position_and_identity_are_preserved(self):
        body = self.body()
        shown = current_bodies(Snapshot(1, 10.0, (body,)), 10.1, 0.5)[11]
        self.assertEqual(shown.position, (1.0, 2.0, 3.0))
        self.assertEqual(shown.name, "Drone with spaces")

    def test_receiver_age_is_preserved_instead_of_marking_old_frames_fresh(self):
        frame = SimpleNamespace(
            timing=SimpleNamespace(receive_age_seconds=2.0, frame_number=8,
                                   client_latency_seconds=None),
            rigid_bodies=(),
        )
        snapshot = snapshot_from_frame(frame, 10.0)
        self.assertEqual(snapshot.received_at, 8.0)
        self.assertEqual(current_bodies(snapshot, 10.0, 0.5), {})

    def test_connections_use_actual_points_and_do_not_cross_bodies(self):
        points = (Point(1, 11, 1, (1, 2, 3)), Point(2, 11, 2, (4, 5, 6)),
                  Point(3, 12, 1, (9, 9, 9)), Point(4, 0, 4, (0, 0, 0), unlabeled=True))
        self.assertEqual(connections(points, {11, 12}), ((points[0], points[1]),))
        self.assertEqual(connections(points, {}), ())

    def test_lost_body_keeps_measured_markers_but_hides_model_fill(self):
        observed = Point(1, 11, 1, (.1, .2, .3))
        filled = Point(2, 11, 2, (.4, .5, .6), inferred=True)
        invalid = Point(3, 11, 3, (math.nan, 0, 0))
        unassigned = Point(4, 0, 4, (.7, .8, .9), unlabeled=True)
        snapshot = Snapshot(1, 10, (self.body(valid=False),),
                            points=(observed, filled, invalid, unassigned))
        self.assertEqual(current_points(snapshot, 10.1, .5), (observed, unassigned))
        self.assertEqual(current_points(snapshot, 10.1, .5, unlabeled=False), (observed,))
        self.assertEqual(current_points(snapshot, 10.6, .5), ())

    def test_marker_flags_and_coordinates_are_copied_without_duplicate_unassigned(self):
        def marker(id, unlabeled=False, filled=False):
            return SimpleNamespace(id=id, model_id=0 if unlabeled else 11, member_id=id,
                                   position=SimpleNamespace(x=1., y=2., z=3.),
                                   occluded=filled, model_filled=filled,
                                   point_cloud_solved=not filled, unlabeled=unlabeled)
        frame = SimpleNamespace(
            timing=SimpleNamespace(receive_age_seconds=0., frame_number=1,
                                   client_latency_seconds=.01),
            rigid_bodies=(), markers=(marker(1), marker(2, filled=True),
                                     marker(3, unlabeled=True)),
            unlabeled_markers=(SimpleNamespace(x=1., y=2., z=3.),))
        snapshot = snapshot_from_frame(frame, 10)
        self.assertEqual(len(snapshot.points), 3)
        self.assertEqual(snapshot.points[0].position, (1., 2., 3.))
        self.assertTrue(snapshot.points[1].inferred)
        self.assertTrue(snapshot.points[2].unlabeled)

    def test_demo_has_four_real_endpoints_and_six_connections(self):
        snapshot = demo_snapshot(0, 10)
        self.assertEqual(len(snapshot.points), 4)
        self.assertEqual(len(connections(snapshot.points, {1})), 6)

    def test_camera_basis_conversion_is_explicit_and_invertible(self):
        self.assertEqual(camera_position((1, 2, 3), "y", "z"), (1, -3, 2))
        self.assertEqual(camera_position((1, -3, 2), "z", "y"), (1, 2, 3))
        self.assertEqual(camera_position((1, 2, 3), "z", "z"), (1, 2, 3))

    def test_focus_accounts_for_narrow_browser_aspect(self):
        portrait = camera_distance(.1, .24, math.pi / 3)
        landscape = camera_distance(.1, 1.6, math.pi / 3)
        self.assertGreater(portrait, landscape)
        half_horizontal = math.atan(math.tan(math.pi / 6) * .24)
        self.assertGreater(portrait * math.sin(half_horizontal), .1)

    def test_demo_has_no_network_address_requirement(self):
        args = parse_args(["--demo"])
        self.assertIsNone(args.server)
        self.assertEqual(args.up_axis, "z")


if __name__ == "__main__":
    unittest.main()
