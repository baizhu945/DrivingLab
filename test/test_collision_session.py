"""Integration of static contacts, native observations and AC chassis coordinates."""
import math
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from driving_lab.main import Simulation
from driving_lab.tracks.track import Track
from driving_lab.tracks.track_collision import TrackObstacles
from driving_lab.tracks.track_rules import vehicle_shape
from driving_lab.physics.vehicle import Parameters


class CollisionSessionTests(unittest.TestCase):
    def test_barrier_changes_the_state_seen_by_the_driver(self):
        root = Path(self.enterContext(tempfile.TemporaryDirectory()))
        track = Track()
        points = np.array([[-8.,0.,6.],[8.,0.,6.],[8.,2.,6.],[-8.,2.,6.]])
        track.obstacles = TrackObstacles([("1WALL", points, np.array([[0,1,2],[0,2,3]]))])
        args = SimpleNamespace(hz=100, track_dir=None, mesh=None, vehicle_config=None,
                               csv=None, headless=True, controller=None, external=None,
                               seconds=8., heading=None, spawn="grid", library_root=root)
        with patch("driving_lab.main.Track", return_value=track):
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

    def test_recorded_model_origin_and_grid_chassis_are_distinct_on_banked_road(self):
        root = Path(self.enterContext(tempfile.TemporaryDirectory()))
        data = root/"data"
        data.mkdir()
        (data/"car.ini").write_text("[BASIC]\nGRAPHICS_OFFSET=0.15,-0.2,0.35\n")
        (data/"script.lua").write_text("""
            function script.update(dt)
              local p, c = ac.accessCarPhysics().position, ac.getCar(0).position
              ac.broadcastSharedEvent('origins', {px=p.x, py=p.y, pz=p.z, x=c.x, y=c.y, z=c.z})
            end
        """)
        track = Track()
        track.road_at = lambda x,z,with_sound=False: (0.1*x-.2*z, 1., .1, -.2) + (("",) if with_sound else ())
        args = SimpleNamespace(hz=100, track_dir=None, mesh=root/"car.kn5", vehicle_config={
            "cg_offset_forward_m": .18, "cg_offset_up_m": .07}, csv=None, headless=True,
            controller=None, external=None, seconds=1., heading=47., spawn="grid", library_root=root/"library")
        with patch("driving_lab.main.Track", return_value=track):
            grid = Simulation(args)
            self.addCleanup(grid.close)
            grid.step(dict(steer_deg=0., throttle=0., brake=1.))
            sample = grid.car_script.events["origins"]
            visual = np.array([sample[k] for k in "xyz"])
            chassis = np.array([sample["p"+k] for k in "xyz"])
            rotation = np.array(grid.state.chassis_axes).T
            np.testing.assert_allclose(visual-chassis, rotation @ [.15,-.2,.35], atol=1e-8)
            np.testing.assert_allclose(grid.chassis_at_recorded(visual[0], visual[2], grid.state.heading),
                                       chassis[[0,2]], atol=1e-8)
            path = root/"controls.csv"
            path.write_text("Time,steering_angle_deg,throttle_pct,brake_pct,position_ac_world_x_m,"
                            "position_ac_world_z_m,speed_kmh\n0,0,0,100,8,-13,0\n1,0,0,100,8,-13,0\n")
            args.spawn, args.csv = "recorded", path
            recorded = Simulation(args)
            self.addCleanup(recorded.close)
            np.testing.assert_allclose([recorded.state.position_ac_world_x_m, recorded.state.position_ac_world_z_m],
                                       [8,-13], atol=1e-8)

    def test_session_ballast_is_added_once_and_reported_to_the_car_script(self):
        root = Path(self.enterContext(tempfile.TemporaryDirectory()))
        car, track, user_library = root/"coupe", root/"circuit", root/"library"
        (car/"data").mkdir(parents=True)
        track.mkdir()
        user_library.mkdir()
        (car/"data/script.lua").write_text("""
            function script.update(dt)
                ac.broadcastSharedEvent('weight', {ballast=car.ballast})
            end
        """)
        race = user_library/"race.ini"
        args = SimpleNamespace(hz=120, track_dir=track, mesh=car/"coupe.kn5",
                               vehicle_config={"mass_kg": 400}, csv=None, headless=True,
                               controller=None, external=None, seconds=1, heading=None,
                               spawn="grid", library_root=user_library)
        for circuit, value, expected in (("circuit", "12.5", 12.5), ("other", "12.5", 0.),
                                         ("circuit", "nan", 0.), ("circuit", "-15", 0.)):
            with self.subTest(circuit=circuit, value=value):
                race.write_text(f"[RACE]\nMODEL=coupe\nTRACK={circuit}\n[CAR_0]\nBALLAST={value}")
                with patch("driving_lab.main.Track", return_value=Track()):
                    sim = Simulation(args)
                try:
                    sim.reset()
                    obs = sim.step(dict(steer_deg=0., throttle=0., brake=1.))
                    self.assertEqual(sim.vehicle.parameters.mass_kg, 400 + expected)
                    self.assertEqual(obs["ballast_kg"], expected)
                    self.assertEqual(sim.car_script.events["weight"]["ballast"], expected)
                finally:
                    sim.close()

    def test_script_wheel_and_accelerometer_follow_a_one_sided_step(self):
        root = Path(self.enterContext(tempfile.TemporaryDirectory()))
        data = root/"data"
        data.mkdir()
        (data/"script.lua").write_text("""
            function script.update(dt)
              local p = ac.accessCarPhysics()
              ac.broadcastSharedEvent('sample', {az=p.gForces.y, carAz=car.acceleration.y,
                 steerG=p.gForces.x, pitchRate=p.localAngularVelocity.x,
                 front=car.wheels[0].suspensionTravel, hub=car.wheels[0].position.y})
            end
        """)
        axle = dict(hub_mass_kg=20.,wheel_rate_n_m=30000.,bump=[[0,0],[1,1800]],
                    rebound=[[0,0],[1,2200]])
        config = dict(front_suspension=axle, rear_suspension=axle, mass_kg=750.,
                      front_tyre_rate_n_per_m=150000.,rear_tyre_rate_n_per_m=150000.)
        args = SimpleNamespace(hz=120,track_dir=None,mesh=root/'car.kn5',vehicle_config=config,
                               csv=None,headless=True,controller=None,external=None,seconds=2,
                               heading=0.,spawn="grid",library_root=root/"library")
        track = Track()
        bump = 0.
        track.road_at = lambda x,z,with_sound=False: ((bump if x>0 and z>0 else 0.),1.,0.,0.) + (
            (("",1.),) if with_sound else ())
        with patch("driving_lab.main.Track",return_value=track):
            sim=Simulation(args)
        self.addCleanup(sim.close)
        self.assertTrue(sim.state.suspension_active)
        bump=.03
        drive=dict(steer_deg=0.,throttle=0.,brake=1.)
        results=[]
        for _ in range(24):
            before=sim.state
            results.append(sim.step(drive))
            payload=sim.car_script.events["sample"]
            self.assertAlmostEqual(payload["az"], before.acceleration_body_z_g)
            self.assertAlmostEqual(payload["carAz"], payload["az"])
            self.assertAlmostEqual(payload["hub"], before.wheel_hub_height_m[0])
        self.assertGreater(max(abs(r["acceleration_body_z_g"]) for r in results), .01)
        self.assertGreater(max(r["wheel_suspension_travel_m"][0] for r in results), .001)
        self.assertGreater(max(abs(r["body_roll_rad"]) for r in results), .0001)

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
