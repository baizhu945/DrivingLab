"""Asset-free tests for the independently implemented nominal vehicle model."""
import math
import unittest

from driving_lab.physics.vehicle import Parameters, Vehicle


class GenericVehicleTest(unittest.TestCase):
    def test_default_needs_no_assets(self):
        vehicle = Vehicle(dt=0.01)
        self.assertEqual(vehicle.model_info["asset_dependencies"], [])
        self.assertEqual(vehicle.state["speed_kmh"], 0.0)
        self.assertEqual(vehicle.state["telemetry"], {})

    def test_broadside_mapped_wing_load_reaches_the_wheels(self):
        car = Vehicle({"drag_area_m2": 0., "front_lift_area_m2": 3., "rear_lift_area_m2": 4.,
                       "aero_yaw_maps": [dict(speed=[(0., 0., 2., 4.)],
                                              yaw=[(0., 1., 1., 0.), (90., .5, 1., 0.)])]}, dt=.001)
        car.wind_world_mps = (-20., 0.)
        state = car.step(0., 0., 0.)
        # The additional conventional front area receives no longitudinal flow.
        q = .5 * car.air_density * 20.**2
        static_axle_load = .5 * car.parameters.mass_kg * 9.80665
        self.assertAlmostEqual(sum(state["wheel_load_n"][:2]), static_axle_load + q)
        self.assertAlmostEqual(sum(state["wheel_load_n"][2:]), static_axle_load + 2*q)

    def test_mapped_drag_above_cg_transfers_load_to_rear_axle(self):
        cfg = {"wheelbase_m": 2., "drag_area_m2": 2., "aero_yaw_maps": [
            dict(speed=[(0., 1.2, 0., 0.)], yaw=[(0., 1., 1., 0.)], drag_point_m=(.1, .25, 0.))]}
        car = Vehicle(cfg, dt=.001)
        car.wind_world_mps = (0., -20.)
        state = car.step(0., 0., 0.)
        drag = .5 * car.air_density * 20.**2 * 1.2
        static = .5 * car.parameters.mass_kg * 9.80665
        self.assertAlmostEqual(sum(state["wheel_load_n"][:2]), static - drag*.25/2.)
        self.assertAlmostEqual(sum(state["wheel_load_n"][2:]), static + drag*.25/2.)
        self.assertAlmostEqual(state["yaw_rate"], .001 * drag*.1/car.parameters.yaw_inertia_kgm2)

    def test_fixed_input_is_exactly_repeatable(self):
        vehicle = Vehicle(dt=0.005)

        def run():
            vehicle.reset(10.0, -20.0, 0.3)
            for i in range(1000):
                state = vehicle.step(40 * math.sin(i * 0.01), 0.4, 0.0)
            return state

        self.assertEqual(run(), run())

    def test_forward_left_turn_and_brake(self):
        vehicle = Vehicle(dt=0.005)
        for _ in range(600):
            state = vehicle.step(40, 0.5, 0)
        self.assertGreater(state["speed_kmh"], 5)
        self.assertGreater(state["x"], 0)
        self.assertGreater(state["heading"], 0)
        self.assertGreater(state["yaw_rate"], 0)
        for _ in range(1000):
            state = vehicle.step(0, 0, 1)
        self.assertLess(state["speed_kmh"], 0.01)

    def test_reverse_and_enable_are_generic_controls(self):
        vehicle = Vehicle(dt=0.01)
        for _ in range(100):
            disabled = vehicle.step(0, 1, 0, enabled=False)
        self.assertEqual(disabled["speed_kmh"], 0)
        self.assertFalse(disabled["ready"])
        for _ in range(100):
            reverse = vehicle.step(0, 0.3, 0, gear=-1)
        self.assertLess(reverse["vx_mps"], 0)
        self.assertLess(reverse["z"], 0)

    def test_environment_and_uniform_grip(self):
        vehicle = Vehicle(dt=0.01)
        vehicle.track_grip = 0
        vehicle.ambient_temperature_c = 10
        vehicle.road_temperature_c = 10
        vehicle.blankets_temperature_c = 40
        vehicle.reset()
        for _ in range(100):
            state = vehicle.step(0, 1, 0)
        self.assertEqual(state["speed_kmh"], 0)
        self.assertLess(state["tyre_temperature_c"], 40)

    def test_configuration_and_bad_inputs(self):
        p = Parameters.from_config({"mass_kg": 1500})
        self.assertEqual(p.mass_kg, 1500)
        with self.assertRaises(ValueError):
            Parameters.from_config({"unknown": 1})
        with self.assertRaises(ValueError):
            Vehicle({"wheelbase_m": 0})
        with self.assertRaises(ValueError):
            Vehicle(dt=0)
        vehicle = Vehicle()
        with self.assertRaises(ValueError):
            vehicle.step(math.nan, 0, 0)
        with self.assertRaises(ValueError):
            vehicle.step(0, 0, 0, gear=2)


if __name__ == "__main__":
    unittest.main()
