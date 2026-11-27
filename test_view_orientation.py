"""Check the world-to-screen transforms with asymmetric landmarks, without a display."""

import ctypes
import math
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import numpy as np

from native_view import View


class ViewOrientationTests(unittest.TestCase):
    def setUp(self):
        self.view = View.__new__(View)
        self.view.gl = Mock()
        self.view.gl.LoadMatrixf.side_effect = self.capture_matrix
        self.view.car = SimpleNamespace(length=4.0)
        self.view.sim = SimpleNamespace(track=SimpleNamespace(height_at=lambda x, z: 3.0))
        self.pose = SimpleNamespace(x=31.0, z=-17.0, heading=math.radians(57))

    def capture_matrix(self, address):
        # glLoadMatrixf consumes 16 column-major floats before returning.
        values = (ctypes.c_float * 16).from_address(address)
        self.matrix = np.array(values).reshape(4, 4).T

    def test_driving_cameras_keep_left_landmarks_left_and_verticals_upright(self):
        h = self.pose.heading
        forward = np.array([math.sin(h), 0, math.cos(h), 0])
        left = np.array([math.cos(h), 0, -math.sin(h), 0])
        ahead = np.array([self.pose.x, 3, self.pose.z, 1]) + 18 * forward
        for camera in ("nose", "chase"):
            with self.subTest(camera=camera):
                self.view.projection(800, 600, camera, self.pose)
                self.assertAlmostEqual(np.linalg.det(self.matrix[:3, :3]), 1, places=5)
                center = self.matrix @ ahead
                self.assertLess(center[2], 0)
                self.assertAlmostEqual(center[0], 0, places=5)
                self.assertLess((self.matrix @ (ahead + left))[0], center[0])
                self.assertGreater((self.matrix @ (ahead - left))[0], center[0])
                higher = self.matrix @ (ahead + [0, 1, 0, 0])
                self.assertGreater(higher[1] / -higher[2], center[1] / -center[2])

    def test_overhead_and_minimap_share_a_centered_z_up_view(self):
        x, z = self.pose.x, self.pose.z
        self.view.extent = (np.array([x-5, z-8]), np.array([x+5, z+8]))
        self.view.map_mid = np.array([x, z])
        self.view.map_scale = 3.0
        self.view.projection(800, 600, "map", self.pose)
        np.testing.assert_allclose((self.matrix @ [x, 3, z, 1])[:3], [0, 0, 0])
        # At heading zero a landmark two metres left and five ahead is up-left.
        point = self.matrix @ [x+2, 3, z+5, 1]
        np.testing.assert_allclose(point[:2], [-2, 5])
        origin = self.view.map_point(x, z)
        pixel = self.view.map_point(x+2, z+5)
        np.testing.assert_allclose(np.subtract(pixel, origin), [-6, -15])


if __name__ == "__main__":
    unittest.main()
