"""Test garage settings against a generated vehicle and the simulated forces."""
from pathlib import Path
import tempfile
import unittest

from driving_lab.ui.garage_setup import adjustments, apply_adjustments, vehicle_configuration
from driving_lab.physics.vehicle import GRAVITY, Vehicle


class GarageSetupTest(unittest.TestCase):
    def test_declared_adjustments_apply_to_physics_and_respect_bounds(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            data = root / "data"
            data.mkdir()
            (data / "brakes.ini").write_text("[DATA]\nFRONT_SHARE=.58 ; fraction\n")
            (data / "car.ini").write_text("[BASIC]\nTOTALMASS=810\n[CONTROLS]\nSTEER_LOCK=300\nSTEER_RATIO=10\n")
            (data / "suspensions.ini").write_text("[BASIC]\nWHEELBASE=2.7\nCG_LOCATION=.47\n")
            (data / "drivetrain.ini").write_text("[TRACTION]\nTYPE=FWD\n")
            (data / "setup.ini").write_text(
                "////////////\n[FRONT_BIAS]\nMIN=48\nMAX=78\nSTEP=2\n"
                "[BRAKE_POWER_MULT]\nMIN=60\nMAX=100\nSTEP=5\n[PRESSURE_LF]\nMIN=12\nMAX=24\nSTEP=1")
            native = vehicle_configuration(root, {"brake_force_n": 6000, "mass_kg": 900})
            self.assertEqual(native["mass_kg"], 900)
            self.assertEqual(native["wheelbase_m"], 2.7)
            self.assertEqual(native["drive_front_fraction"], 1)
            self.assertEqual(native["steering_lock_deg"], 300)
            self.assertEqual(vehicle_configuration(root, native), native)
            options = adjustments(root, native)
            self.assertEqual([o.key for o in options], ["FRONT_BIAS", "BRAKE_POWER_MULT"])
            self.assertAlmostEqual(options[0].default, 58)
            with self.assertRaises(ValueError):
                apply_adjustments(native, options, {"FRONT_BIAS": 67})
            with self.assertRaises(ValueError):
                apply_adjustments(native, options, {"BRAKE_POWER_MULT": 0})
            config = apply_adjustments(native, options, {"FRONT_BIAS": 68, "BRAKE_POWER_MULT": 75})
            self.assertAlmostEqual(config["brake_front_fraction"], .68)
            self.assertEqual(config["brake_force_n"], 4500)
            config.update(rolling_resistance_coefficient=0, drag_area_m2=0)
            sim = Vehicle(config)
            sim.u = 6.
            snapshot = sim.step(0, 0, .4)
            front, _, rear, _ = snapshot["wheel_longitudinal_force_n"]
            self.assertAlmostEqual(front / (front + rear), .68)
            self.assertAlmostEqual(2 * (front + rear), -1800.)
            (data / "car.ini").write_text("[CONTROLS]\nSTEER_RATIO=1\nSTEER_LOCK=220\n")
            self.assertNotIn("steering_ratio", vehicle_configuration(root))

    def test_external_wheel_torques_override_throttle_and_generate_yaw(self):
        sim = Vehicle({"rolling_resistance_coefficient": 0, "drag_area_m2": 0})
        radii, widths = (.25,) * 4, (1.6, 1.7)
        sim.u = 8.
        state = sim.step(0, 1, 0, wheel_torques=(0, 45, 0, 20), wheel_radii=radii, wheel_tracks=widths)
        self.assertEqual(state["wheel_longitudinal_force_n"], (0, 180, 0, 80))
        self.assertGreater(state["yaw_rate"], 0.)
        self.assertAlmostEqual(sum(state["wheel_load_n"]), sim.parameters.mass_kg * GRAVITY)
        self.assertEqual(len(state["wheel_lateral_force_n"]), 4)
        previous = state["speed_kmh"]
        state = sim.step(0, 1, .1, wheel_torques=(-20,) * 4, wheel_radii=radii)
        self.assertLess(state["speed_kmh"], previous)
        self.assertTrue(all(force < -80 for force in state["wheel_longitudinal_force_n"]))
        for bad in ((1, 1, 1), (1, 1, 0, 1)):
            with self.assertRaises(ValueError):
                sim.step(0, 0, 0, wheel_torques=(0,) * 4, wheel_radii=bad)
