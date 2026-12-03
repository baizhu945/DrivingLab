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
    def test_sampler_agrees_on_tied_faces_layer_thresholds_and_outside_edges(self):
        from unittest.mock import patch
        surface = RoadSurface([
            slab("1ROAD", -6, 6, 0., .02, -.03), slab("2TIE", -6, 6, 0., .02, -.03),
            slab("1KERB", 0, 3, .25, .02, -.03), slab("1DECK", -3, 3, .55, .02, -.03),
        ], {"ROAD": 1., "TIE": .5, "KERB": .9, "DECK": .8})
        queries = [(x, z, ref) for x in (-6., -1., 0., 3., 6., 6.01) for z in (-10., 0., 9.5)
                   for ref in (-1., .125, .26, .55, 6.)]
        sampled = [surface.sample_details(*q) for q in queries]
        with patch("driving_lab.tracks.road_surface.road_hit", None):
            self.assertEqual(sampled, [surface.sample_details(*q) for q in queries])
        self.assertEqual(surface.sample_details(-4., 0., 0.).key, "ROAD")
        self.assertEqual(surface.sample_details(1., 0., 0.).key, "KERB")
        self.assertEqual(surface.sample_details(1., 0., .55).key, "DECK")
        self.assertIsNone(surface.sample_details(6.01, 0., 0.))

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

    def test_surface_label_and_noise_obey_authored_material(self):
        from driving_lab.tracks.surface_profile import SurfaceProfile
        bumps = SurfaceProfile.from_fields(dict(SIN_HEIGHT=".02", SIN_LENGTH="2", DIRT_ADDITIVE="1",
                                                _EXT_PERLIN_OCTAVES="1"))
        self.assertIsNotNone(bumps)
        t = Track()
        t.surface = RoadSurface(
            [slab('1GROUND', -4, 4, 0), slab('1EDGE', .5, 1.5, .04)],
            {'GROUND': .8, 'EDGE': .9}, {'EDGE': ('kerb', 1.2)}, {'GROUND': 6, 'EDGE': 2}, {'GROUND': bumps})
        hit = t.surface.sample_details(.125,.625,0.)
        self.assertAlmostEqual(hit.height, .02*(1-.33451236), places=8)
        self.assertEqual((hit.geometric_height, hit.slope_x, hit.slope_z), (0., 0., 0.))
        # The physically upper strip keeps its own label, normal, and elevation.
        hits = t.wheel_contacts(SimpleNamespace(x=0,z=0,heading=0),Parameters(),
                                with_sound=True,with_materials=True)
        self.assertEqual(hits[-2:], (('EDGE','GROUND','EDGE','GROUND'), (2,6,2,6)))
        self.assertEqual(hits[2][0], .04)
        self.assertEqual(hits[4][0], ('kerb', 1.2))

    def test_roughness_switches_and_csp_octaves(self):
        from driving_lab.tracks.surface_profile import SurfaceProfile
        values = dict(SIN_HEIGHT=".015", SIN_LENGTH=2, DIRT_ADDITIVE=0)
        self.assertIsNone(SurfaceProfile.from_fields(values))
        self.assertIsNone(SurfaceProfile.from_fields(dict(values, DIRT_ADDITIVE=.5), perlin_enabled=False))
        profile = SurfaceProfile.from_fields(dict(values, _EXT_PERLIN_NOISE=1, _EXT_PERLIN_OCTAVES=4),
                                             perlin_enabled=False)
        self.assertIsNotNone(profile)
        self.assertIsNone(SurfaceProfile.from_fields(dict(values, DIRT_ADDITIVE=1, _EXT_PERLIN_NOISE=0)))
        self.assertIsNone(SurfaceProfile.from_fields(dict(values, _EXT_PERLIN_NOISE=1, SIN_LENGTH="nan")))
        self.assertIsNone(SurfaceProfile.from_fields(dict(values, _EXT_PERLIN_NOISE=1, _EXT_PERLIN_OCTAVES=11)))
        self.assertAlmostEqual(profile.elevation(-3.58,1.22), .015*(1 + (0.53510560)), places=8)

    def test_support_plane_crosses_a_shallow_step_without_tilting_to_its_face(self):
        track = Track()
        track.surface = RoadSurface([slab('1LOW',-5,0,0),slab('1HIGH',0,5,.075)],
                                    {'LOW':1., 'HIGH':1.})
        params = Parameters(front_track_m=1.5, rear_track_m=1.5)
        _, gradient, heights, normals = track.wheel_contacts(SimpleNamespace(x=0.,z=0.,heading=0.),params)
        np.testing.assert_allclose(heights,(.075,0,.075,0))
        np.testing.assert_allclose(gradient,(0.,.05))
        np.testing.assert_allclose(normals,[(0,1,0)]*4)

    def test_wheels_straddling_short_ai_segments_sample_a_continuous_grade(self):
        track = Track()
        line = [(0., .1*z, z) for z in np.arange(0.,10.,.25)] + [(8., 0., 12.), (8.,0.,0.)]
        track._set_line(np.array(line), np.full((len(line),2), 1.))
        track.progress(0.,4.4)
        _, gradient, _, _ = track.wheel_contacts(SimpleNamespace(x=0.,z=4.4,heading=0.), Parameters())
        np.testing.assert_allclose(gradient, (.1,0.), atol=1e-8)
