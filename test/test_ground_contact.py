"""The sprung body may bottom out on geometry between the four wheel contacts."""
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from driving_lab.main import Simulation
from driving_lab.physics.ground_contact import Underbody
from driving_lab.tracks.road_surface import RoadSurface
from driving_lab.tracks.track import Track


def patch_mesh(key, x0, x1, z0, z1, height):
    vertices = np.array([(x0,height,z0),(x1,height,z0),(x1,height,z1),(x0,height,z1)])
    return key, vertices, np.array([(0,1,2),(0,2,3)])


def box(position, size):
    return dict(position=dict(zip('xyz',position)), size=dict(zip('xyz',size)))


def chassis():
    # Geometry is relative to a CG 0.5 m above level ground.
    return Underbody([], [box((0,-.43,.90),(1.0,.08,.3)),
                          box((0,.05,-.3),(.5,.4,.5))])


class GroundContactTests(unittest.TestCase):
    def setUp(self):
        self.flat = patch_mesh('1ROAD',-6,6,-8,8,0.)
        self.kerb = patch_mesh('1KERB',.18,.32,.84,.94,.12)
        self.origin = np.array([0.,.5,0.])
        self.rotation = np.eye(3)
        self.body = chassis()

    def test_flat_and_procedural_grass_do_not_strike_the_floor(self):
        from driving_lab.tracks.surface_profile import SurfaceProfile
        terrain = RoadSurface([self.flat], {'ROAD':1.}, profiles={'ROAD':SurfaceProfile(.10,1.,1,.5)})
        self.assertAlmostEqual(terrain.sample_details(0.,0.,0.).height,.10)
        self.assertEqual(self.body.contacts(terrain,self.origin,self.rotation,0.), [])

    def test_upper_deck_is_not_a_low_kerb(self):
        bridge = patch_mesh('1ROAD',-2,2,-2,2,4.)
        for meshes in ([self.flat,bridge],[bridge]):
            with self.subTest(lower_deck=len(meshes)>1):
                terrain = RoadSurface(meshes,{'ROAD':1.})
                self.assertEqual(self.body.contacts(terrain,self.origin,self.rotation,0.), [])
        upper = self.origin + (0.,4.,0.)
        raised = patch_mesh('1KERB',.18,.32,.84,.94,4.12)
        terrain = RoadSurface([self.flat,bridge,raised],{'ROAD':1.,'KERB':.95})
        self.assertTrue(self.body.contacts(terrain,upper,self.rotation,4.))

    def test_wing_impulse_raises_struck_corner_without_adding_kinetic_energy(self):
        terrain = RoadSurface([self.flat,self.kerb],{'ROAD':1.,'KERB':.95})
        hits = self.body.contacts(terrain,self.origin,self.rotation,0.)
        self.assertTrue(hits)
        self.assertAlmostEqual(hits[0][0],.09)
        body = SimpleNamespace(body_height_m=.5, sprung_y=0., sprung_x=0., ms=600., ip=410., ir=250.,
                               dz=-2., dp=0., dr=0., z=0., pitch_rad=0., roll_rad=0.,
                               x=(1.,1.,-1.,-1.), y=(.75,-.75,.75,-.75), travel_m=(0.,)*4)
        p = SimpleNamespace(mass_kg=680.,yaw_inertia_kgm2=500.)
        car = SimpleNamespace(suspension=body,parameters=p,x=0.,z=0.,heading=0.,
                              u=9.,v=1.,yaw_rate=0.)
        def normal_kinetic():
            return .5*(body.ms*body.dz**2 + body.ip*body.dp**2 + body.ir*body.dr**2)
        before = normal_kinetic()
        self.assertAlmostEqual(self.body.resolve(terrain,car,self.rotation,0.),2.)
        self.assertGreater(body.dz,-2.)
        self.assertGreater(body.dp,0.)
        self.assertGreater(body.dr,0.)
        self.assertLess(normal_kinetic(),before)
        self.assertEqual((car.u,car.v,car.yaw_rate),(9.,1.,0.))

    def test_batched_deck_height_matches_point_queries_across_grid_boundary(self):
        base = patch_mesh('1ROAD',-14,14,-2,2,0.)
        bridge = patch_mesh('1ROAD',-13,13,-1,1,3.)
        stripe = patch_mesh('1KERB',11.8,12.4,-.6,.6,.09)
        terrain = RoadSurface([base,bridge,stripe],{'ROAD':1.,'KERB':.9})
        points = np.array([[-12.1,0],[-12.,0],[-11.9,0],[0.,0],[11.9,.1],[12.,0],
                           [12.1,-.3],[12.7,.1],[13.5,1.1],[35.,0]])
        for reference in (0.,3.):
            heights = terrain.geometric_heights(points,reference)
            expected = []
            for x,z in points:
                contact = terrain.sample_details(x,z,reference)
                expected.append(contact.geometric_height if contact else -np.inf)
            np.testing.assert_allclose(heights,expected)

    def test_crossing_strips_contact_even_when_all_mesh_corners_miss(self):
        # A longitudinal strip crosses a transverse wing. No rectangle corner
        # lies inside the other rectangle; only intersecting edges bound contact.
        kerb = patch_mesh('1KERB',-.05,.05,.60,1.20,.11)
        terrain = RoadSurface([self.flat,kerb],{'ROAD':1.,'KERB':.9})
        hits = self.body.contacts(terrain,self.origin,self.rotation,0.)
        xz = {tuple(np.round(h[1][::2],4)) for h in hits}
        self.assertTrue({(-.05,.75),(.05,.75),(-.05,1.05),(.05,1.05)} <= xz)
        np.testing.assert_allclose([h[0] for h in hits],.08)

    def test_native_clearance_matches_clipping_on_slopes_and_edges(self):
        from driving_lab.physics.ground_contact import above_road
        if above_road is None:
            self.skipTest("native road sampler unavailable")
        name, vertices, faces = patch_mesh('1ROAD', -3., 3., -2., 2., 0.)
        vertices[:, 1] = .12*vertices[:, 0] + .08*vertices[:, 2]
        terrain = RoadSurface([(name, vertices, faces[:, ::-1])], {'ROAD': 1.})
        cases = []
        for height in (.4, .5, .5952, .7):
            for x in (-2.99, 0., .25, 3.5):
                position = np.array([x, height, 0.])
                with patch('driving_lab.physics.ground_contact.above_road', None):
                    expected = self.body.contacts(terrain, position, self.rotation, 0.)
                actual = self.body.contacts(terrain, position, self.rotation, 0.)
                cases.append(bool(actual))
                self.assertEqual(len(expected), len(actual))
                for left, right in zip(expected, actual):
                    for a, b in zip(left, right):
                        np.testing.assert_array_equal(a, b)
        self.assertEqual(set(cases), {True, False})

    def test_session_detects_kerb_under_wing_with_four_road_tyres(self):
        with TemporaryDirectory() as tmp:
            root=Path(tmp)
            data=root/'car'/'data'
            data.mkdir(parents=True)
            (data/'colliders.ini').write_text('[COLLIDER_0]\nCENTRE=0,-.43,.9\nSIZE=1,.08,.3\n'
                                               '[COLLIDER_1]\nCENTRE=0,.05,-.3\nSIZE=.5,.4,.5\n')
            axle=dict(hub_mass_kg=20.,wheel_rate_n_m=32000.,bump=[(0,0),(.2,350)],rebound=[(0,0),(.2,450)])
            config=dict(mass_kg=680.,cg_height_m=.5,front_suspension=axle,rear_suspension=axle,
                        front_tyre_rate_n_per_m=140000.,rear_tyre_rate_n_per_m=140000.)
            args=SimpleNamespace(hz=120,track_dir=None,spawn='grid',mesh=data.parent/'car.kn5',library_root=root,
                                 vehicle_config=config,headless=True,controller=None,external=None,csv=None,
                                 heading=None,seconds=1.)
            track=Track()
            track.surface=RoadSurface([self.flat,self.kerb],{'ROAD':1.,'KERB':.95},
                                      section_ids={'ROAD':0,'KERB':1})
            with patch('driving_lab.main.Track',return_value=track):
                sim=Simulation(args)
            try:
                state=sim.step(dict(steer_deg=0.,throttle=0.,brake=1.))
                self.assertTrue(state['suspension_active'])
                self.assertTrue(state['underbody_contact'])
                np.testing.assert_allclose(state['wheel_contact_height_m'],np.zeros(4),atol=1e-8)
            finally:
                sim.close()


if __name__=='__main__':
    unittest.main()
