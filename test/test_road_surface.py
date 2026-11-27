"""Wheel contacts on a banked road, split grip and overlapping road decks."""
from types import SimpleNamespace
import unittest

import numpy as np

from driving_lab.tracks.road_surface import RoadSurface
from driving_lab.tracks.track import Track
from driving_lab.physics.vehicle import Parameters


def slab(name, left, right, base, sx=0., sz=0., reach=10.):
    vertices = np.array([(x, base+x*sx+z*sz,z) for x,z in
                         ((left,-reach),(right,-reach),(right,reach),(left,reach))])
    return name, vertices, np.array([(0,1,2),(0,2,3)])


class RoadSurfaceTest(unittest.TestCase):
    def test_named_surfaces_bank_and_overpass(self):
        road = RoadSurface([slab('1ROAD_a',-5,5,0,.1,.05),slab('1ROAD_b',-5,5,6),
                            slab('1ROADKERB_a',0,2,.07,.1,.05)],
                           {'ROAD':1.,'ROADKERB':.8})
        np.testing.assert_allclose(road.sample(-2,3,0),[-.05,1.,.1,.05])
        np.testing.assert_allclose(road.sample(1,0,0),[.17,.8,.1,.05])
        np.testing.assert_allclose(road.sample(1,0,6),[6.,1.,0,0])
        self.assertIsNone(road.sample(20,0,0))

    def test_wide_triangle_and_split_axle_grip(self):
        track = Track()
        track.surface = RoadSurface([slab('1PAVE',-500,0,0,reach=500),
                                     slab('3GRASS',0,500,0,.1,reach=500)],
                                    {'PAVE':1.,'GRASS':.5})
        grip, gradient, heights, normals = track.wheel_contacts(SimpleNamespace(x=0.,z=0.,heading=0.),Parameters())
        self.assertEqual(grip,(.5,1.,.5,1.))
        np.testing.assert_allclose(gradient,[0,.05])
        self.assertGreater(heights[0],heights[1])
        np.testing.assert_allclose(np.linalg.norm(normals,axis=1),np.ones(4))

    def test_split_audio_uses_highest_contact_and_retains_pitch(self):
        track = Track()
        track.surface = RoadSurface([slab('1PAVE_a', -5, 5, 0), slab('2PAINT_a', 0, 3, .03)],
                                    {'PAVE': 1., 'PAINT': 1.}, {'PAINT': ('kerb', 1.3)})
        state = SimpleNamespace(x=0., z=0., heading=0.)
        *_, sounds = track.wheel_contacts(state, Parameters(), with_sound=True)
        self.assertEqual(sounds, (('kerb', 1.3), ('', 1.))*2)
        state.x = 40.
        *_, sounds = track.wheel_contacts(state, Parameters(), with_sound=True)
        self.assertEqual(sounds, (('', 1.),)*4)
