"""Integration of static contacts, native observations and AC chassis coordinates."""
import math
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from main import Simulation
from track import Track
from track_collision import TrackObstacles
from track_rules import vehicle_shape
from vehicle import Parameters


class CollisionSessionTests(unittest.TestCase):
    def test_barrier_changes_the_state_seen_by_the_driver(self):
        root = Path(self.enterContext(tempfile.TemporaryDirectory()))
        track = Track()
        points = np.array([[-8.,0.,6.],[8.,0.,6.],[8.,2.,6.],[-8.,2.,6.]])
        track.obstacles = TrackObstacles([("1WALL", points, np.array([[0,1,2],[0,2,3]]))])
        args = SimpleNamespace(hz=100, track_dir=None, mesh=None, vehicle_config=None,
                               csv=None, headless=True, controller=None, external=None,
                               seconds=8., heading=None, spawn="grid", library_root=root)
        with patch("main.Track", return_value=track):
            session = Simulation(args)
        self.addCleanup(session.close)
        hits = []
        for _ in range(400):
            result = session.step(dict(steer_deg=0., throttle=1., brake=0., gear=1))
            self.assertAlmostEqual(session.vehicle.z, result["z"])
            self.assertLess(result["z"],6.)
            if result["collision_speed_mps"] > 1.:
                hits.append(result)
        self.assertTrue(hits)
        self.assertLess(hits[0]["acceleration_body_x_g"], -1.)
        at_wall = session.state.z
        for _ in range(120):
            session.step(dict(steer_deg=0., throttle=.7, brake=0., gear=-1))
        self.assertLess(session.state.z, at_wall-.4)
        session.reset()
        self.assertEqual(session.state.collision_speed_mps,0.)

    def test_offset_colliders_match_the_world_chassis_point(self):
        root = Path(self.enterContext(tempfile.TemporaryDirectory()))
        (root/"data").mkdir()
        (root/"data/colliders.ini").write_text("[COLLIDER_0]\nCENTRE=.3,.2,.7\nSIZE=1,.4,2\n")
        p = Parameters(cg_offset_left_m=.1, cg_offset_up_m=.04, cg_offset_forward_m=.2)
        raw, h0, _ = vehicle_shape(root,p)
        body, h1, _ = vehicle_shape(root,p,relative_to_cg=True)
        offset = np.array([.1,.04,.2])
        np.testing.assert_allclose(p.cg_plan_offset(math.pi/2), [.2,-.1])
        self.assertAlmostEqual(h1-h0,offset[1])
        for name in ("boxes","wheels"):
            for a,b in zip(raw[name],body[name]):
                difference = [a["position"][axis] - b["position"][axis] for axis in "xyz"]
                np.testing.assert_allclose(difference,offset)

    def test_script_receives_velocity_at_the_chassis_reference(self):
        root = Path(self.enterContext(tempfile.TemporaryDirectory()))
        (root / "data").mkdir()
        (root / "data/script.lua").write_text("""
            function script.update(dt)
              local p = ac.accessCarPhysics()
              ac.broadcastSharedEvent('sensor', {left=p.localVelocity.x, forward=p.localVelocity.z})
            end
        """)
        args = SimpleNamespace(hz=100, track_dir=None, mesh=root/"car.kn5",
                               vehicle_config=dict(cg_offset_forward_m=.2, cg_offset_left_m=.1),
                               csv=None, headless=True, controller=None, external=None, seconds=1.,
                               heading=90., spawn="grid", library_root=root/"home")
        session = Simulation(args)
        self.addCleanup(session.close)
        np.testing.assert_allclose([session.state.position_ac_world_x_m, session.state.position_ac_world_z_m],
                                   [0.,0.], atol=1e-12)
        np.testing.assert_allclose([session.state.x,session.state.z], [.2,-.1])
        session.state.vx_mps, session.state.vy_mps, session.state.yaw_rate = 12., 1., 2.
        session.script_update(dict(steer_deg=0.,throttle=0.,brake=0.))
        result = session.car_script.events["sensor"]
        np.testing.assert_allclose([result["forward"],result["left"]], [12.2,.6])
