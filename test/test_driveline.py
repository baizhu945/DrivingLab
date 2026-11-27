"""Synthetic geared engine tests; no installed vehicle data is required."""
import math
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest

from driving_lab.physics.driveline import Driveline
from driving_lab.physics.vehicle import Parameters


class DrivelineTests(unittest.TestCase):
    def setUp(self):
        self.car = Path(self.enterContext(tempfile.TemporaryDirectory()))
        data = self.car / "data"
        data.mkdir()
        self.engine = data / "engine.ini"
        self.engine.write_text("[HEADER]\nPOWER_CURVE=torque.lut\nCOAST_CURVE=FROM_COAST_REF\n"
                               "[ENGINE_DATA]\nMINIMUM=1000\nLIMITER=6000\nINERTIA=.2\n"
                               "[COAST_REF]\nRPM=6000\nTORQUE=60\nNON_LINEARITY=0\n")
        (data / "torque.lut").write_text("0|0\n1000|100\n6000|200\n")
        self.trans = data / "drivetrain.ini"
        self.trans.write_text("[TRACTION]\nTYPE=AWD\n[AWD]\nFRONT_SHARE=30\n"
                              "[GEARS]\nCOUNT=2\nFINAL=4\nGEAR_R=-2.5\nGEAR_1=3\nGEAR_2=2\n"
                              "[GEARBOX]\nCHANGE_UP_TIME=20\nCHANGE_DN_TIME=20\n"
                              "[AUTO_SHIFTER]\nUP=5500\nDOWN=2500\n")
        self.box = Driveline.from_car(self.car, Parameters())

    def state(self, shaft_rpm):
        w = shaft_rpm * math.tau / 60
        return SimpleNamespace(wheel_angular_speed_rad_s=(w,)*4, vx_mps=w*self.box.radii[0])

    def drive(self, shaft_rpm, **command):
        return self.box.drive(dict(throttle=1., gear=1) | command, self.state(shaft_rpm), .01)

    def test_map_gear_ratios_axle_split_reverse_and_coast(self):
        tau = self.drive(0)
        self.assertEqual(tau, (180., 180., 420., 420.))
        self.assertAlmostEqual(sum(self.drive(3500/12)), 150*12)
        self.assertAlmostEqual(sum(self.drive(3500/12, throttle=0)), -35*12)
        self.assertEqual(sum(self.drive(0, gear=0)), 0)
        self.assertAlmostEqual(sum(self.drive(0, gear=-1)), -1000.)
        self.assertEqual(self.box.gear, -1)

    def test_auto_shift_cut_downshift_redline_and_reset(self):
        self.drive(0)
        self.assertEqual(sum(self.drive(470)), 0)
        self.assertEqual(self.box.gear, 2)
        self.drive(470)
        self.assertGreater(sum(self.drive(470)), 0)
        self.assertLessEqual(sum(self.drive(800)), 0)
        self.assertEqual(self.box.gear, 2)
        self.drive(190)
        self.assertEqual(self.box.gear, 1)
        self.box.reset()
        self.assertEqual((self.box.rpm, self.box.gear), (1000,0))
        self.assertGreater(sum(self.drive(0)),0)

    def test_unusable_car_retains_generic_drive(self):
        self.assertIsNone(Driveline.from_car(None, Parameters()))
        self.trans.write_text("[GEARS]\nCOUNT=2\nGEAR_1=nan\n")
        self.assertIsNone(Driveline.from_car(self.car, Parameters()))

    def test_sequential_gear_selection_suppresses_automatic_shifts(self):
        self.drive(480, manual_gear=1)
        self.assertEqual(self.box.gear, 1)
        self.drive(240, manual_gear=2)
        self.assertEqual(self.box.gear, 2)
        self.drive(120, manual_gear=2)
        self.assertEqual(self.box.gear, 2)
