"""Contact-patch dynamics, loads and visual wheel state on synthetic vehicles."""
import math
import unittest

from vehicle import GRAVITY, Vehicle


class ContactTests(unittest.TestCase):
    def test_standing_steering_ackermann_and_reset(self):
        vehicle = Vehicle()
        state = vehicle.step(150, 0, 0)
        lf, rf, lr, rr = state["wheel_steer_rad"]
        self.assertGreater(lf, rf)
        self.assertGreater(rf, 0)
        self.assertEqual((lr, rr), (0, 0))
        self.assertLess(state["speed_kmh"], .001)
        state = vehicle.step(-150, 0, 0)
        self.assertAlmostEqual(state["wheel_steer_rad"][0], -rf)
        self.assertAlmostEqual(state["wheel_steer_rad"][1], -lf)
        self.assertEqual(vehicle.reset()["wheel_rotation_rad"], (0.,)*4)

    def test_steering_curve_and_tyre_temperature_tables(self):
        nominal = {"steering_curve": [[-100, -.2, -.3], [0, 0, 0], [100, .3, .2]],
                   "front_tyre_temp_curve": [[0, .4], [100, 1.]],
                   "front_tyre_curve_x": [[1000, 1.6], [3000, 1.2]]}
        sim = Vehicle(nominal)
        angles = sim.road_wheel_angles(50)
        self.assertAlmostEqual(angles[0], .15)
        self.assertAlmostEqual(angles[1], .1)
        for axle in sim.tyres:
            self.assertEqual(axle.capacities(0., 10., 1.), (0., 0.))
        tyre = sim.tyres[0]
        fx, fy = tyre.capacities(2000, 50, .5)
        self.assertAlmostEqual(fx, 2000 * 1.4 * .7 * .5)
        self.assertGreater(fy, 0.)

    def test_dynamic_wheel_inertia_spinning_and_lock(self):
        sim = Vehicle({"friction_coefficient": .7, "drive_front_fraction": 0,
                       "front_wheel_inertia_kgm2": 1., "rear_wheel_inertia_kgm2": 1.,
                       "drive_force_n": 10000, "brake_force_n": 20000,
                       "rolling_resistance_coefficient": 0., "drag_area_m2": 0.})
        for _ in range(120):
            state = sim.step(0, 1, 0)
        self.assertGreater(state["vx_mps"], 0)
        self.assertGreater(state["wheel_rotation_rad"][2], state["wheel_rotation_rad"][0])
        self.assertGreater(state["wheel_slip_ratio"][2], .15)
        for _ in range(2000):
            state = sim.step(0, 0, 1)
        self.assertAlmostEqual(state["speed_kmh"], 0, places=8)
        self.assertEqual(state["wheel_angular_speed_rad_s"], (0.,)*4)
        sim.reset()
        for _ in range(120):
            state = sim.step(0, .25, 0, gear=-1)
        self.assertTrue(all(a < 0 for a in state["wheel_rotation_rad"]))

    def test_pressure_temperature_and_speed_sensitivity(self):
        sim = Vehicle({"rear_tyre_cold_pressure_psi": 18, "rear_tyre_ideal_pressure_psi": 22,
                       "rear_tyre_pressure_loss_per_psi": .015, "rear_tyre_speed_sensitivity_s_per_m": .002})
        tyre = sim.tyres[1]
        self.assertAlmostEqual(tyre.pressure(20, 20), 18.)
        self.assertGreater(tyre.pressure(40, 20), 18.)
        optimum = tyre.capacities(2000, 20, 1, pressure=22)
        cold = tyre.capacities(2000, 20, 1, pressure=18)
        fast = tyre.capacities(2000, 20, 1, speed=30, pressure=18)
        self.assertLess(fast[0], cold[0])
        self.assertLess(cold[0], optimum[0])

    def test_cornering_load_transfer_conserves_normal_load(self):
        sim = Vehicle({"front_track_m": 1.6, "rear_track_m": 1.5})
        sim.u = 12.
        for _ in range(100):
            state = sim.step(60, .2, 0)
        fl, fr, rl, rr = state["wheel_load_n"]
        self.assertGreater(state["yaw_rate"], 0.)
        self.assertLess(fl, fr)
        self.assertLess(rl, rr)
        self.assertAlmostEqual(sum((fl, fr, rl, rr)), GRAVITY*sim.parameters.mass_kg)
        self.assertGreater(state["wheel_angular_speed_rad_s"][1], state["wheel_angular_speed_rad_s"][0])

    def test_surface_grip_and_gradient(self):
        sim = Vehicle({"rolling_resistance_coefficient": 0., "drag_area_m2": 0.})
        sim.surface_grip = (0., 1., 0., 1.)
        state = sim.step(0., .5, 0.)
        fx = state["wheel_longitudinal_force_n"]
        self.assertEqual(fx[::2], (0., 0.))
        self.assertGreater(fx[1], 0.)
        self.assertGreater(state["yaw_rate"], 0.)
        sim.reset()
        sim.road_gradient = (.10, 0.)
        state = sim.step(0., 0., 0.)
        self.assertAlmostEqual(state["acceleration_body_x_g"], -.1/math.sqrt(1.01), places=6)
        self.assertLess(state["vx_mps"], 0.)

    def test_forces_at_the_cg_do_not_transfer_wheel_load(self):
        sim = Vehicle({"friction_coefficient": 0., "drag_area_m2": 2.})
        sim.u = 20.
        sim.road_gradient = (.08, .05)
        state = sim.step(0., 0., 0.)
        self.assertLess(state["acceleration_body_x_g"], 0.)
        load = sum(state["wheel_load_n"]) / 4.
        for value in state["wheel_load_n"]:
            self.assertAlmostEqual(value, load)

    def test_tail_fin_reacts_to_local_flow_and_generates_yaw_moment(self):
        spec = {"forward_m": -1.5, "left_m": 0., "up_m": .2,
                "curve": [[-90., 2., .05], [0., 0., .05], [90., -2., .05]]}
        sim = Vehicle({"aero_fins": [spec], "friction_coefficient": 0., "drag_area_m2": 0.})
        fin, = sim.parameters.aero_fins
        fx, fy = fin.forces(18., 2., 0.)
        self.assertLess(fy, 0.)
        self.assertLess(fx*18 + fy*2, 0.)  # The lift part does not add kinetic energy.
        sim.u = 18.
        sim.yaw_rate = 1.
        before = sim.yaw_rate
        state = sim.step(0., 0., 0.)
        self.assertLess(state["yaw_rate"], before)
        self.assertGreater(state["acceleration_body_y_g"], 0.)
        with self.assertRaises(ValueError):
            Vehicle({"aero_fins": [dict(spec, curve=[[0., float("nan"), .1]])]})
