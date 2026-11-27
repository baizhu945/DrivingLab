"""Drive a synthetic car script through the normal fixed-step simulation."""
import tempfile
import math
from pathlib import Path
from types import SimpleNamespace
import unittest

from driving_lab.main import Simulation
from driving_lab.inputs.controls import CSVDriver


class CarScriptTests(unittest.TestCase):
    def create_session(self, script):
        root = Path(self.enterContext(tempfile.TemporaryDirectory()))
        data = root / "data"
        data.mkdir()
        (data / "script.lua").write_text(script)
        (data / "settings.ini").write_text("[MOTOR]\nDEMAND=60\n")
        (data / "motor.lua").write_text("return ac.INIConfig.carData(0, 'settings.ini'):get('MOTOR','DEMAND',0)")
        args = SimpleNamespace(hz=100, track_dir=None, mesh=root/"car.kn5", vehicle_config=None,
                               csv=None, headless=True, controller=None, external=None, seconds=10,
                               heading=None, spawn="grid", library_root=root/"library")
        sim = Simulation(args)
        self.addCleanup(sim.close)
        return sim

    def test_live_outputs_and_reset(self):
        sim = self.create_session("""
            local demand = require('motor')
            function script.update(dt)
              local p = ac.accessCarPhysics()
              ac.overrideEngineTorque(0)
              if car.extraA then
                ac.addElectricTorque(ac.Wheel.FrontLeft, demand, true)
                ac.addElectricTorque(ac.Wheel.FrontLeft, demand, false)
                ac.setMessage('Drive', 'Motor active', nil, dt)
              end
              ac.broadcastSharedEvent('sample', {speed=p.localVelocity.z})
            end
        """)
        command = dict(steer_deg=0, throttle=1, brake=0)
        sim.step(command)
        self.assertEqual(sim.state.speed_kmh, 0)
        for _ in range(80):
            sim.step(dict(command, extra_a=True))
        self.assertIsNone(sim.script_error)
        self.assertGreater(sim.state.speed_kmh, 0)
        self.assertEqual(sim.car_script.message[:2], ("Drive", "Motor active"))
        self.assertEqual(sim.observation["electric_wheel_torques_nm"], (120, 0, 0, 0))
        self.assertGreater(sim.observation["script_events"]["sample"]["speed"], 0)
        sim.step(command)
        sim.step(command)
        self.assertIsNone(sim.car_script.message)
        sim.reset()
        self.assertEqual(sim.state.speed_kmh, 0)
        self.assertFalse(sim.car_script.events)
        self.assertIsNone(sim.car_script.message)

    def test_physics_and_public_wheel_angle_units_and_pressure(self):
        sim = self.create_session("""
            function script.update(dt)
              local w = ac.accessCarPhysics().wheels[0]
              local public = ac.getCar(0).wheels[0]
              cached = cached or public
              assert(public == cached and public.contactNormal.y > 0)
              ac.broadcastSharedEvent('wheel', {alpha=w.slipAngle, degrees=public.slipAngle,
                load=w.load, publicLoad=public.load, pressure=public.tyrePressure})
            end
        """)
        for _ in range(80):
            sim.step(dict(steer_deg=65., throttle=.4, brake=0.))
        row = sim.car_script.events["wheel"]
        self.assertGreater(abs(row["alpha"]), 1e-5)
        self.assertAlmostEqual(row["degrees"], math.degrees(row["alpha"]))
        self.assertEqual(row["load"], row["publicLoad"])
        self.assertEqual(row["pressure"], 0.)

    def test_display_controller_channels_are_finite_and_zero_based(self):
        sim = self.create_session("""
            function script.update(dt)
              local a = ac.accessCarPhysics().controllerInputs
              a[0],a[255],a[256],a[-1],a[1],a[2],a[3] = 0,1,55,66,'hello',0/0,math.huge
            end
        """)
        sim.step(dict(steer_deg=0., throttle=0., brake=1.))
        self.assertEqual(sim.car_script.controller_inputs, {0: 0., 255: 1.})
        sim.reset()
        self.assertEqual(sim.car_script.controller_inputs, {})

    def test_unsupported_script_reports_failure_and_falls_back(self):
        sim = self.create_session("function script.update(dt) ac.unimplemented() end")
        command = dict(steer_deg=0, throttle=.5, brake=0)
        sim.step(command)
        self.assertIn("unimplemented", sim.script_error)
        self.assertIsNone(sim.car_script)
        self.assertGreater(sim.state.speed_kmh, 0)
        self.assertNotIn("script_events", sim.observation)

    def test_csv_switches_change_at_the_recorded_time(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "input.csv"
            path.write_text("Time,steering_angle_deg,throttle_pct,brake_pct,extra_a\n"
                            "0,0,0,90,0\n1,0,0,90,1\n2,0,10,0,1\n")
            replay = CSVDriver(path)
            self.assertFalse(replay.switches_at(.999)["extra_a"])
            self.assertTrue(replay.switches_at(1)["extra_a"])
            self.assertTrue(replay.switches_at(3)["extra_a"])


if __name__ == "__main__":
    unittest.main()
