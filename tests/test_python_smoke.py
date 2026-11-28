import unittest

import a2r_mocap


class SmokeTest(unittest.TestCase):
    def test_transform_and_timeout_validation(self):
        pose = a2r_mocap.Pose()
        pose.position.x = 1.0
        transform = a2r_mocap.RigidTransform()
        transform.translation.y = 2.0
        result = a2r_mocap.transform_pose(pose, transform)
        self.assertEqual(result.position.x, 1.0)
        self.assertEqual(result.position.y, 2.0)
        with self.assertRaises(ValueError):
            a2r_mocap.MocapClient(a2r_mocap.ClientConfig()).wait_for_next_frame(-1.0)

    def test_marker_transform_preserves_identity_flags_and_source(self):
        frame = a2r_mocap.Frame()
        marker = a2r_mocap.Marker()
        marker.id = 720897
        marker.model_id = 11
        marker.member_id = 1
        marker.position.x = 1.
        marker.point_cloud_solved = True
        marker.residual = .002
        frame.markers = [marker]
        raw = a2r_mocap.Vector3()
        raw.y = 1.
        frame.unlabeled_markers = [raw]
        transform = a2r_mocap.RigidTransform()
        transform.rotation.z = 2 ** -.5
        transform.rotation.w = 2 ** -.5
        transform.translation.x = 2.
        result = a2r_mocap.transform_frame(frame, "map", transform)
        self.assertAlmostEqual(result.markers[0].position.x, 2.)
        self.assertAlmostEqual(result.markers[0].position.y, 1.)
        self.assertAlmostEqual(result.unlabeled_markers[0].x, 1.)
        self.assertEqual(result.markers[0].id, marker.id)
        self.assertTrue(result.markers[0].point_cloud_solved)
        self.assertEqual(result.markers[0].residual, .002)
        self.assertEqual(frame.markers[0].position.x, 1.)


if __name__ == "__main__":
    unittest.main()
