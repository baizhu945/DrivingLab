"""Check Vulkan draw inputs without requiring a display or graphics driver."""
import math
import unittest
from types import SimpleNamespace

import numpy as np

from driving_lab.content.kn5 import MovingPart, SurfaceMaterial
from driving_lab.graphics.vulkan_view import (
    RANGE, VERTEX, draw_ranges, packed_matrix, part_transform, projection_matrix,
)


class VulkanViewTests(unittest.TestCase):
    def test_index_units_material_flags_and_native_strides(self):
        material = SurfaceMaterial(emissive=(1., .25, 0.), alpha_ref=.6)
        groups = [(7, alpha, None, False, None, material, True, blend, 9, offset)
                  for alpha, blend, offset in [(True, False, 12), (False, True, 48)]]
        ranges = draw_ranges(groups)
        self.assertEqual((VERTEX.itemsize, RANGE.itemsize), (36, 48))
        np.testing.assert_array_equal(ranges["first"], [3, 12])
        np.testing.assert_array_equal(ranges["blend"], [0, 1])
        np.testing.assert_allclose(ranges["emissive_cutoff"], [[1., .25, 0., .6], [1., .25, 0., -1.]])

    def test_depth_conversion_and_matrix_storage(self):
        for ortho, near, far in ((False, .03, 550.), (True, -1000., 1000.)):
            projection = projection_matrix((-2., 2., -1., 1., near, far), ortho)
            packed = packed_matrix(projection)
            self.assertTrue(packed.flags.c_contiguous)
            np.testing.assert_allclose(packed.T, projection)
            for distance, depth in ((near, 0.), (far, 1.)):
                clip = projection @ [0., 0., -distance, 1.]
                self.assertAlmostEqual(.5 * (clip[2] / clip[3] + 1), depth)

    def test_rotating_wheel_uses_its_own_pivot_and_travel(self):
        state = SimpleNamespace(wheel_rotation_rad=(0., math.pi/2, 0., 0.),
                                wheel_steer_rad=(0., math.pi/2, 0., 0.),
                                wheel_suspension_travel_m=(0., .04, 0., 0.),
                                steering_angle_deg=90.)
        wheel = MovingPart("wheel", 1, (-1., .3, 2.), (1., 0., 0.))
        pose = part_transform(wheel, state)
        np.testing.assert_allclose(pose @ [-1., .3, 2., 1.], [-1., .34, 2., 1.])
        np.testing.assert_allclose(pose @ [0., 1., 0., 0.], [1., 0., 0., 0.], atol=1e-8)
        steering = MovingPart("handwheel", None, (0., 0., 0.), (0., 0., 1.))
        np.testing.assert_allclose(part_transform(steering, state) @ [0., 1., 0., 0.],
                                   [1., 0., 0., 0.], atol=1e-8)
