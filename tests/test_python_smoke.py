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


if __name__ == "__main__":
    unittest.main()
