"""Asset-free fixtures for AC hardpoints, mass budgets, tyre tables and aerodynamics."""

import json
import math
import tempfile
import unittest

import numpy as np
from pathlib import Path

from driving_lab.physics.ac_parameters import linkage_curve, lut, map_value, sample
from driving_lab.physics.vehicle import Parameters
from driving_lab.ui.garage_setup import vehicle_configuration


class AcParameterTests(unittest.TestCase):
    def setUp(self):
        self.root = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.data = self.root / "data"
        self.data.mkdir()

    def write(self, name, text):
        (self.data / name).write_text(text)

    def test_tyre_brush_parameters_and_practical_temperature(self):
        self.write("tyres.ini", "[FRONT]\nFRICTION_LIMIT_ANGLE=7\nFALLOFF_SPEED=4\n"
                   "DROPOFF_FACTOR_0=28\nDROPOFF_FACTOR_1=.6\nFLEX_GAIN=.12\nPRESSURE_FLEX_GAIN=.35\n"
                   "COMBINED_FACTOR=2.6\nCOMBINED_FACTOR_1=.7\nCOMBINED_FACTOR_LOAD_K=-.09\n"
                   "COMBINED_FACTOR_BRAKE_MULT=1.1\n[REAR]\nFALLOFF_SPEED=0\n"
                   "[_EXTENSION]\nPRACTICAL_TEMP_RATIO=.4")
        model = vehicle_configuration(self.root)
        for suffix, expected in (("falloff_speed", 4.), ("dropoff_gain", 28.), ("dropoff_exponent", .6),
                                 ("flex_gain", .12), ("pressure_flex_gain", .35), ("combined_exponent", 2.6),
                                 ("combined_shape", .7), ("combined_load_gain", -.09), ("combined_brake_mult", 1.1)):
            self.assertEqual(model["front_tyre_"+suffix], expected)
        self.assertEqual(model["rear_tyre_falloff_speed"], 0.)
        self.assertEqual(model["tyre_surface_grip_temperature_fraction"], .4)

    def test_active_compound_imports_wear_curve_and_thermal_coefficients(self):
        self.write("tyres.ini", "[COMPOUND_DEFAULT]\nINDEX=1\n[VIRTUALKM]\nUSE_LOAD=1\n"
                   "[ADDITIONAL1]\nCAMBER_TEMP_SPREAD_K=1.25\n[FRONT]\nSHORT_NAME=Other\n"
                   "[FRONT_1]\nSHORT_NAME=Prime\nWIDTH=.25\nRADIUS=.32\nWEAR_CURVE=life.lut\n"
                   "[THERMAL_FRONT_1]\nROLLING_K=.4\nFRICTION_K=.15\nPATCH_TRANSFER=.005\n"
                   "SURFACE_TRANSFER=.02\nCORE_TRANSFER=.003\nINTERNAL_CORE_TRANSFER=0")
        self.write("life.lut", "0|98\n1|100\n8|75")
        model = vehicle_configuration(self.root)
        self.assertEqual(model["tyre_compound_short_name"], "Prime")
        self.assertEqual(model["front_tyre_wear_curve"], [(0., .98), (1., 1.), (8., .75)])
        self.assertEqual(model["front_tyre_patch_transfer"], .005)
        self.assertEqual(model["front_tyre_internal_core_transfer"], 0.)
        self.assertEqual(model["front_tyre_core_transfer"], .003)
        self.assertEqual(model["front_tyre_surface_transfer"], .02)
        self.assertEqual(model["tyre_camber_temperature_spread"], 1.25)
        self.assertEqual(model["tyre_wear_use_load"], 1.)

    def test_vertical_fins_retain_mounting_and_angle_dependent_areas(self):
        self.write("suspensions.ini", "[BASIC]\nWHEELBASE=2.4\nCG_LOCATION=.4")
        self.write("aero.ini", "[FIN_0]\nCHORD=.5\nSPAN=2\nPOSITION=.3,.4,-1\nANGLE=2\n"
                   "CL_GAIN=.5\nLUT_AOA_CL=(-10=2|0=0|10=-2)\nLUT_AOA_CD=(0=.1|10=.3)")
        model = vehicle_configuration(self.root)
        fin, = model["aero_fins"]
        self.assertEqual([fin[k] for k in ("forward_m","left_m","up_m")], [-1.,.3,.4])
        self.assertEqual(fin["curve"], [(-12.,1.,.1),(-2.,0.,.1),(8.,-1.,.3)])

    def test_tie_rod_respects_length_and_mirroring(self):
        controls = {
            "STEER_LOCK": "30",
            "STEER_RATIO": "1",
            "LINEAR_STEER_ROD_RATIO": ".001",
        }
        dwb = {
            "WBTYRE_TOP": "0,.2,0",
            "WBTYRE_BOTTOM": "0,-.2,0",
            "WBTYRE_STEER": "0,0,.1",
            "WBCAR_STEER": ".4,0,.1",
        }
        cosmic = {
            "TYPE": "COSMIC",
            "DJ2_KP": "1",
            "DJ2_BODY_B": "HUB_L",
            "DJ2_POS_B": "0,.2,0",
            "DJ8_KP": "0",
            "DJ8_BODY_A": "HUB_L",
            "DJ8_POS_A": "0,-.2,0",
            "STEER_JOINT_0_BODY_B": "HUB_L",
            "STEER_JOINT_0_POS_A": ".4,0,.1",
            "STEER_JOINT_0_POS_B": "0,0,.1",
        }
        result = linkage_curve(controls, dwb)
        self.assertEqual(result, linkage_curve(controls, cosmic))
        self.assertAlmostEqual(
            result["steering_ratio"], math.radians(1) / 0.01, places=4
        )
        curve = result["steering_curve"]
        self.assertEqual(curve[len(curve) // 2], (0.0, 0.0, 0.0))
        for i, (handwheel, left, right) in enumerate(curve):
            self.assertAlmostEqual(left, -curve[-i - 1][2])
            # Rotation about the vertical kingpin must preserve the tie-rod length.
            length = math.hypot(
                0.1 * math.sin(right) - (0.4 + 0.001 * handwheel),
                0.1 * math.cos(right) - 0.1,
            )
            self.assertAlmostEqual(length, 0.4, places=7)
        self.assertEqual(linkage_curve(controls, {}), {})

    def test_tyre_constants_and_caster_camber_from_authored_data(self):
        self.write("tyres.ini", "[FRONT]\nRATE=150000\nPRESSURE_SPRING_GAIN=5500\n"
                   "RADIUS_ANGULAR_K=.01\nBRAKE_DX_MOD=-.03\nCX_MULT=1.2\nCAMBER_GAIN=.1")
        self.write("suspensions.ini", "[FRONT]\nSTATIC_CAMBER=-1.2\n"
                   "WBTYRE_TOP=0,.2,-.03\nWBTYRE_BOTTOM=0,-.2,0\n"
                   "WBTYRE_STEER=0,0,.1\nWBCAR_STEER=.4,0,.1")
        self.write("car.ini", "[CONTROLS]\nSTEER_LOCK=40\nSTEER_RATIO=1\nLINEAR_STEER_ROD_RATIO=.001")
        spec = vehicle_configuration(self.root)
        self.assertEqual(spec["front_tyre_rate_n_per_m"], 150000.)
        self.assertAlmostEqual(spec["front_tyre_radius_growth_m_per_rad_s"], .00001)
        self.assertEqual(spec["front_tyre_brake_dx_mod"], -.03)
        self.assertEqual(spec["front_tyre_cx_mult"], 1.2)
        self.assertEqual(spec["front_tyre_pressure_spring_gain"], 5500.)
        curve = spec["steering_camber_curve"]
        self.assertAlmostEqual(curve[len(curve)//2][1], math.radians(-1.2))
        self.assertEqual(curve[0][1], curve[-1][2])
        self.assertLess(curve[-1][2], curve[-1][1])
        offset = vehicle_configuration(self.root, {"front_static_camber_deg": -2.5})["steering_camber_curve"]
        self.assertAlmostEqual(offset[len(offset)//2][1], math.radians(-2.5))
        self.assertAlmostEqual(offset[-1][1] - offset[-1][2], curve[-1][1] - curve[-1][2])

    def test_mass_centre_inertia_and_brakes_use_distinct_mass_elements(self):
        self.write(
            "car.ini",
            "[BASIC]\nTOTALMASS=480\nINERTIA=2,1,3\n"
            "[_EXTENSION_DRIVER]\nMASS=-20\nNEGATIVE_MASS=1",
        )
        self.write(
            "suspensions.ini",
            "[BASIC]\nWHEELBASE=2\nCG_LOCATION=.5\n"
            "[FRONT]\nTYPE=COSMIC\nTRACK=2\nBASEY=0\nHUB_MASS=10\n"
            "BODY_0_MASS=50\nBODY_0_CARPOS=0,.1,.4\nBODY_0_INERTIA=0,0,0\n"
            "[REAR]\nTRACK=2\nBASEY=0\nHUB_MASS=10",
        )
        self.write("brakes.ini", "[DATA]\nMAX_TORQUE=100\nFRONT_SHARE=.6")
        self.write("tyres.ini", "[FRONT]\nRADIUS=.25\n[REAR]\nRADIUS=.25")
        model = vehicle_configuration(self.root)
        self.assertAlmostEqual(model["mass_kg"], 500)
        self.assertAlmostEqual(model["cg_height_m"], 0.26)
        self.assertAlmostEqual(model["front_weight_fraction"], 0.52)
        self.assertAlmostEqual(model["brake_force_n"], 800)
        main_iy = 410 * 13 / 12
        self.assertAlmostEqual(
            model["yaw_inertia_kgm2"], main_iy + 40 * 2 + 50 * 0.4**2 - 500 * 0.04**2
        )
        self.assertEqual(vehicle_configuration(self.root, model), model)

    def test_default_compound_tables_and_overrides(self):
        self.write(
            "tyres.ini",
            "[COMPOUND_DEFAULT]\nINDEX=1\n[FRONT]\nRADIUS=.24\n"
            "[FRONT_1]\nRADIUS=.28\nDX_REF=1.2\nDX_CURVE=long.lut\n"
            "DY_CURVE=(0=1.7|800=1.3)\n[THERMAL_FRONT_1]\nPERFORMANCE_CURVE=temp.lut",
        )
        self.write("long.lut", "0|2\n1000|1.6 ; test\n")
        self.write("temp.lut", "10|.8\n60|1\n")
        model = vehicle_configuration(self.root)
        self.assertEqual(model["front_wheel_radius_m"], 0.28)
        self.assertAlmostEqual(sample(model["front_tyre_curve_x"], 500), 1.8)
        self.assertAlmostEqual(sample(model["front_tyre_curve_y"], 400), 1.5)
        self.assertAlmostEqual(sample(model["front_tyre_temp_curve"], 35), 0.9)
        override = vehicle_configuration(self.root, {"front_tyre_mu_x": 1.15})
        self.assertNotIn("front_tyre_curve_x", override)
        self.assertEqual(override["front_tyre_mu_x"], 1.15)
        outside = self.root / "other"
        outside.write_text("0|7\n")
        self.assertEqual(lut(self.data, "../other"), [])
        self.assertEqual(
            vehicle_configuration(self.root, json.loads(json.dumps(model)))[
                "front_tyre_mu_x"
            ],
            1.2,
        )

    def test_pressure_speed_sensitivity_and_awd_percentage(self):
        self.write(
            "tyres.ini",
            "[FRONT]\nPRESSURE_STATIC=22\nPRESSURE_IDEAL=25\n"
            "PRESSURE_D_GAIN=.012\nPRESSURE_RR_GAIN=.5\nSPEED_SENSITIVITY=.002\n",
        )
        for share in (".35", "35"):
            self.write(
                "drivetrain.ini", "[TRACTION]\nTYPE=AWD\n[AWD]\nFRONT_SHARE=" + share
            )
            model = vehicle_configuration(self.root)
            self.assertAlmostEqual(model["drive_front_fraction"], 0.35)
            self.assertEqual(model["front_tyre_cold_pressure_psi"], 22.0)
            self.assertEqual(model["front_tyre_ideal_pressure_psi"], 25.0)
            self.assertEqual(model["front_tyre_pressure_loss_per_psi"], 0.012)
            self.assertEqual(model["front_pressure_rolling_coefficient_per_psi"], .0005)
            self.assertEqual(model["front_tyre_speed_sensitivity_s_per_m"], 0.002)

    def test_only_mapped_wing_responds_to_wind_yaw(self):
        self.write("car.ini", "[RIDE]\nPICKUP_FRONT_HEIGHT=-.1\nPICKUP_REAR_HEIGHT=-.1")
        self.write("suspensions.ini", "[BASIC]\nWHEELBASE=2\nCG_LOCATION=.5\n"
                   "[FRONT]\nBASEY=0\nTRACK=2\n[REAR]\nBASEY=0\nTRACK=2")
        self.write("tyres.ini", "[FRONT]\nRADIUS=.3\n[REAR]\nRADIUS=.3")
        self.write("area.lut", ".1 .3\n.1 2 2\n.3 2 2")
        self.write("balance.lut", ".1 .3\n.1 .4 .4\n.3 .4 .4")
        self.write("aero.ini", "[WING_0]\n[MAP_0]\nMAP_CL_RH=area.lut\nMAP_CD_RH=area.lut\n"
                   "MAP_BALANCE_RH=balance.lut\nMAP_SPEED_CL=(0=.2|80=1)\n"
                   "DRAG_OFFSET=.2,.3\nDRAG_OFFSET_Z=(|0=.4|1=.4|)\nMAP_YAW_CD=(-10=1|0=1|10=1.1)\nMAP_YAW_CL=(-10=1|0=1|10=.5)\n"
                   "MAP_YAW_BALANCE=(-10=0|0=0|10=.1)\n"
                   "[WING_1]\nCHORD=1\nSPAN=1\nLUT_AOA_CD=(0=.4)\nLUT_AOA_CL=(0=.2)")
        raw = vehicle_configuration(self.root)
        params = Parameters.from_config(raw)
        self.assertEqual(len(params.aero_yaw_maps), 1)
        self.assertEqual(params.aero_yaw_maps[0].drag_point_m, (.2, .3, .4))
        for speed, angle, expected in ((80, 0, (2.4,.9,1.3)), (80, 10, (2.6,.6,.6)),
                                       (80, -10, (2.4,.9,1.3)), (40, 10, (2.6,.4,.4))):
            np.testing.assert_allclose(params.aero_areas(speed, angle), expected)
        # At broadside the conventional wing loses its forward dynamic pressure.
        # The mapped wing still generates its authored yaw-dependent downforce.
        np.testing.assert_allclose(params.aero_areas(80, 90, axial_fraction=0.), (2.6, .5, .5))
        params = Parameters.from_config(vehicle_configuration(self.root, {"drag_area_m2": .8}))
        np.testing.assert_allclose(params.aero_areas(80, 10), (.8,.6,.6))

    def test_wing_and_two_dimensional_map(self):
        self.write("car.ini", "[RIDE]\nPICKUP_FRONT_HEIGHT=-.1\nPICKUP_REAR_HEIGHT=-.1")
        self.write(
            "suspensions.ini",
            "[BASIC]\nWHEELBASE=2\nCG_LOCATION=.5\n"
            "[FRONT]\nBASEY=0\nTRACK=2\n[REAR]\nBASEY=0\nTRACK=2",
        )
        self.write("tyres.ini", "[FRONT]\nRADIUS=.3\n[REAR]\nRADIUS=.3")
        self.write(
            "aero.ini",
            "[WING_0]\nCHORD=2\nSPAN=1\nCL_GAIN=.5\nPOSITION=0,0,.5\n"
            "LUT_AOA_CL=(0=1|10=2)\nLUT_AOA_CD=(0=.2|10=.4)\nANGLE=5",
        )
        wing = vehicle_configuration(self.root)
        self.assertAlmostEqual(wing["drag_area_m2"], 0.6)
        self.assertAlmostEqual(wing["front_lift_area_m2"], 1.125)
        self.write(
            "aero.ini",
            "[WING_0]\n[MAP_0]\nMAP_CL_RH=map.lut\nMAP_CD_RH=map.lut\n"
            "MAP_BALANCE_RH=balance.lut\nCD_MULT=.5\nMAP_SPEED_CL=(0=0|90=1)",
        )
        self.write("map.lut", ".1 .3\n.1 2 4\n.3 6 8")
        self.write("balance.lut", ".1 .3\n.1 .4 .4\n.3 .4 .4")
        self.assertAlmostEqual(map_value(self.data, "map.lut", 0.2, 0.2), 5.0)
        mapped = vehicle_configuration(self.root)
        self.assertAlmostEqual(mapped["aero_speed_curve"][0][2], 0.0)
        self.assertAlmostEqual(mapped["aero_speed_curve"][-1][2], 2.0)
        self.assertAlmostEqual(mapped["aero_speed_curve"][-1][3], 3.0)
        np.testing.assert_allclose(Parameters.from_config(mapped).aero_areas(90, 90, axial_fraction=0.),
                                   (2.5, 2., 3.))
        override = vehicle_configuration(self.root, {"drag_area_m2": 0.4})
        self.assertTrue(all(row[1] == 0.4 for row in override["aero_speed_curve"]))
