"""Contact-patch dynamics, loads and visual wheel state on synthetic vehicles."""
import math
import unittest

from driving_lab.physics.vehicle import GRAVITY, Vehicle


class ContactTests(unittest.TestCase):
    def test_camber_grip_changes_with_corner_direction_and_wheel_side(self):
        cfg = {"front_static_camber_deg": -4, "front_tyre_peak_angle_deg": 7,
               "front_tyre_camber_curve": [[-4, .8], [0, 1], [4, 1.2]]}
        def front_forces(lateral):
            car = Vehicle(cfg, dt=.001)
            car.u, car.v = 12., lateral
            return [abs(f) for f in car.step(0,0,0)["wheel_lateral_force_n"][:2]]

        left, right = front_forces(2.)
        self.assertLess(left, right)
        opposite = front_forces(-2.)
        self.assertAlmostEqual(left, opposite[1])
        self.assertAlmostEqual(right, opposite[0])
        self.assertAlmostEqual(left/right, .8/1.2)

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

    def test_loaded_patch_aligns_and_sliding_loses_pneumatic_trail(self):
        tyre = Vehicle({"front_tyre_aligning_scale": .8}).tyres[0]
        mz = tyre.aligning_torque(500., 10., .3, .29, 0.)
        self.assertLess(mz, 0.)
        self.assertEqual(tyre.aligning_torque(500., -10., .3, .29, 0.), -mz)
        self.assertEqual(tyre.aligning_torque(500., 10., .3, .3, 0.), 0.)
        self.assertLess(abs(tyre.aligning_torque(500., 10., .3, .29, 2.)), abs(mz)/4.)

    def test_two_layer_tyre_heating_and_cooling(self):
        tyre = Vehicle({"front_tyre_tread_area_m2": .25, "front_tyre_friction_heat": .2,
                        "front_tyre_core_rolling_heat": .4, "front_tyre_surface_rolling_heat": .8}).tyres[0]
        surface, core = tyre.temperatures(20.,20.,20.,20.,10.,1000.,100.,True,.01)
        self.assertGreater(surface, core)
        self.assertGreater(core, 20.)
        # Both layers together receive the declared fraction of slip work plus rolling losses.
        delta_energy = (.001*(surface-20.) + .002*(core-20.)) * 1.7e6 * tyre.area
        self.assertAlmostEqual(delta_energy, .01*(.2*1000.+100.))
        cooled, warmed = tyre.temperatures(50.,20.,20.,20.,15.,0.,0.,False,.01)
        self.assertLess(cooled,50.)
        self.assertGreater(warmed,20.)
        airborne = tyre.temperatures(20.,20.,20.,40.,0.,0.,0.,False,.01)
        self.assertEqual(airborne, (20.,20.))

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
        self.assertAlmostEqual(cold[0] / optimum[0], 1 / (1 + .015 * 4))
        self.assertEqual(cold, tyre.capacities(2000, 20, 1, pressure=26))

    def test_longitudinal_relaxation_consistently_solves_braked_wheel_and_tyre(self):
        tyre = Vehicle({"front_wheel_inertia_kgm2": .6, "front_tyre_peak_angle_deg": 8.}).tyres[0]
        dt, radius, roll = .005, .3, 14.
        previous, gain = .04, .2
        fx, _, speed = tyre.contact(roll/radius, roll, radius, 700., 0., 1400., 1400.,
                                   0., dt, previous_slip=previous, slip_gain=gain)
        self.assertAlmostEqual(tyre.inertia*(speed-roll/radius)/dt, radius*(700.-fx), places=5)
        strain = previous*(1.-gain) + gain*(speed*radius-roll)/roll
        expected = 1400.*tyre._friction(strain*tyre.inverse_peak*tyre.cx_mult)[0]
        self.assertAlmostEqual(fx, expected, places=4)
        fx, _, stopped = tyre.contact(0., roll, radius, 0., 5000., 1400., 1400.,
                                      0., dt, previous_slip=previous, slip_gain=gain)
        self.assertEqual(stopped, 0.)
        locked = previous*(1.-gain)-gain
        expected = -1400.*tyre._friction(abs(locked)*tyre.inverse_peak*tyre.cx_mult)[0]
        self.assertAlmostEqual(fx, expected, places=6)

    def test_accelerating_wheel_inertia_reacts_on_axle_loads(self):
        car = Vehicle({"friction_coefficient": 0., "rolling_resistance_coefficient": 0.,
                       "front_wheel_inertia_kgm2": .6, "rear_wheel_inertia_kgm2": .6}, dt=.001)
        # A rolling initial condition has no reaction until the angular momentum changes.
        car.wheel_angular_speed_rad_s[:] = (40.,)*4
        drive = dict(steer_deg=0., throttle=0., brake=0.)
        car.step(**drive)
        self.assertAlmostEqual(car.spin_pitch_transfer, 0.)
        car.step(**drive, wheel_torques=(50.,)*4)
        self.assertAlmostEqual(car.spin_pitch_transfer, 200.)
        result = car.step(**drive, wheel_torques=(50.,)*4)
        front = sum(result['wheel_load_n'][:2])
        weight = car.parameters.mass_kg * 9.80665
        self.assertAlmostEqual(front, weight*car.parameters.front_weight_fraction - 200./car.parameters.wheelbase_m)
        # Calipers decelerating freely spinning wheels react in the opposite direction.
        car.step(0., 0., 1.)
        self.assertLess(car.spin_pitch_transfer, 0.)
        # The rolling wheel axes precess as the vehicle yaws, even at fixed wheel speed.
        car.reset(0., 0., 0.)
        car.wheel_angular_speed_rad_s[:] = (40.,)*4
        car.yaw_rate = .5
        car.step(**drive)
        self.assertAlmostEqual(car.spin_roll_transfer, 4 * .6 * 40 * .5)


    def test_combined_slip_peak_sliding_limit_and_wheel_momentum(self):
        sim = Vehicle({"front_wheel_inertia_kgm2": .6, "front_tyre_peak_angle_deg": 8,
                       "front_tyre_falloff": .73, "front_tyre_cx_mult": 1.08})
        tyre = sim.tyres[0]
        for slip in (0., .25, .99, 1., 1.01, 2., 10., 1.e7):
            f, _ = tyre._friction(slip)
            self.assertGreaterEqual(f, 0.)
            self.assertLessEqual(f, 1.)
        self.assertAlmostEqual(tyre._friction(1.)[0], 1.)
        self.assertAlmostEqual(tyre._friction(1.e7)[0], .73, places=6)
        self.assertAlmostEqual(tyre._friction(1.)[1], 0., places=8)
        for velocity in (-20., 0., 20.):
            for torque_force in (-4000., -500., 0., 500., 4000.):
                spin = velocity/.3
                fx, fy, new_spin = tyre.contact(spin, velocity, .3, torque_force, 0.,
                                                3100., 3300., .1, .002)
                self.assertAlmostEqual((new_spin-spin)*tyre.inertia, .002*.3*(torque_force-fx))
                self.assertLessEqual(math.hypot(fx/3100., fy/3300.), 1.+1e-10)
                self.assertGreater(fy, 0.)
        rolling = tyre.contact(40., 12., .3, 0., 0., 3000., 3000., .08, .002)
        locked = tyre.contact(0., 12., .3, 0., 15000., 3000., 3000., .08, .002)
        self.assertEqual(locked[2], 0.)
        self.assertLess(locked[0], -2000.)
        self.assertLess(locked[1], rolling[1] / 5)
        self.assertEqual(tyre.contact(0., 0., .3, 300., 400., 3000., 3000., 0., .002), (0.,0.,0.))
        reverse = tyre.contact(0., -12., .3, 0., 15000., 3000., 3000., -.08, .002)
        self.assertAlmostEqual(reverse[0], -locked[0])
        self.assertAlmostEqual(reverse[1], -locked[1])

    def test_authored_brush_peak_transition_and_derivative(self):
        tyre = Vehicle({"front_tyre_peak_angle_deg": 8, "front_tyre_falloff": .65,
                        "front_tyre_falloff_speed": 4., "front_tyre_dropoff_gain": 18.,
                        "front_tyre_dropoff_exponent": .6}).tyres[0]
        peak = math.tan(tyre.peak_angle)
        self.assertEqual(tyre._friction(.5, peak)[0], .875)
        self.assertEqual(tyre._friction(1., peak), (1., 0.))
        for slip in (.1, .6, 1.001, 2., 15.):
            val, slope = tyre._friction(slip, peak)
            delta = 1.e-6
            numeric = (tyre._friction(slip+delta, peak)[0] - tyre._friction(slip-delta, peak)[0])/(2*delta)
            self.assertAlmostEqual(slope, numeric, places=6)
            self.assertGreater(val, 0.)
            self.assertLessEqual(val, 1.)
        self.assertAlmostEqual(tyre._friction(1.e14, peak)[0], .65)
        self.assertGreater(tyre._friction(2., peak)[0], tyre._friction(2., 2*peak)[0])

    def test_combined_envelope_shape_preserves_axes_and_wheel_momentum(self):
        for setting in ({"front_tyre_falloff_speed": -.2}, {"rear_tyre_combined_brake_mult": 0.},
                        {"tyre_surface_grip_temperature_fraction": 1.2}):
            with self.assertRaises(ValueError):
                Vehicle(setting)
        tyre = Vehicle({"front_tyre_combined_exponent": 3., "front_tyre_combined_shape": .5,
                        "front_tyre_combined_brake_mult": 1.1, "front_tyre_combined_load_gain": -5.,
                        "front_tyre_peak_angle_deg": 7., "front_tyre_falloff_speed": 2.,
                        "front_tyre_falloff": .8, "front_wheel_inertia_kgm2": .55}).tyres[0]
        exp, shape = tyre.envelope_parameters(tyre.reference_load)
        self.assertEqual((exp, shape), (3., .5))
        self.assertLess(tyre.envelope_parameters(2.*tyre.reference_load)[0], exp)
        tx = ty = math.sqrt(.5)
        self.assertAlmostEqual(tyre.envelope_radius(tx, ty, exp, shape), 2**(1/2-1/3))
        self.assertEqual(tyre.envelope_radius(1., 0., 3., .5), 1.)
        self.assertAlmostEqual(tyre.envelope_radius(-tx, ty, 2.4, 2.), tyre.envelope_radius(ty, -tx, 2.4, 2.))
        self.assertLess(tyre.envelope_radius(tx, ty, 1., 0.), 1.)
        for drive in (-1500., 0., 1500.):
            fx, fy, spin = tyre.contact(60., 18., .3, drive, 0., 2600., 2900., .08, .002,
                                        arm=.28, load=1500.)
            self.assertAlmostEqual(.55*(spin-60.), .002*(drive*.3 - fx*.28))
            self.assertGreater(fy, 0.)

    def test_pressure_and_load_change_peak_together(self):
        tyre = Vehicle({"front_tyre_peak_angle_deg": 6., "front_tyre_flex_gain": .2,
                        "front_tyre_ideal_pressure_psi": 25., "front_tyre_pressure_flex_gain": .5,
                        "front_tyre_reference_load_n": 2000.}).tyres[0]
        self.assertAlmostEqual(tyre.peak_tangent(2000., 25.), math.tan(math.radians(6.)))
        self.assertAlmostEqual(tyre.peak_tangent(4000., 25.), math.tan(math.radians(7.2)))
        self.assertGreater(tyre.peak_tangent(2000., 18.), tyre.peak_tangent(2000., 25.))
        self.assertGreater(tyre.peak_tangent(0., 400.), 0.)

    def test_camber_thrust_compression_growth_and_reset(self):
        sim = Vehicle({axle+field: value for axle in ("front", "rear") for field, value in {
            "_static_camber_deg": -1.5, "_tyre_camber_gain": .1, "_tyre_rate_n_per_m": 200000.,
            "_tyre_pressure_spring_gain": 5000., "_tyre_radius_growth_m_per_rad_s": .00001,
            "_tyre_cold_pressure_psi": 20., "_tyre_peak_angle_deg": 8., "_wheel_inertia_kgm2": .5
        }.items()})
        sim.u = 12.
        sim.wheel_angular_speed_rad_s = [40.]*4
        st = sim.step(0., 0., 0.)
        self.assertLess(st["wheel_lateral_force_n"][0], 0.)
        self.assertAlmostEqual(st["wheel_lateral_force_n"][0], -st["wheel_lateral_force_n"][1])
        self.assertAlmostEqual(st["yaw_rate"], 0.)
        self.assertTrue(all(r < .3 for r in st["wheel_loaded_radius_m"]))
        self.assertTrue(all(r > .3 for r in st["wheel_rolling_radius_m"]))
        tyre = sim.tyres[0]
        self.assertEqual(tyre.loaded_radius(.3, 0., 20.), .3)
        self.assertGreater(tyre.loaded_radius(.3, 1000., 25.), tyre.loaded_radius(.3, 1000., 20.))
        self.assertEqual(sim.reset()["wheel_rolling_radius_m"], (.3,)*4)

    def test_tread_speed_and_patch_torque_use_distinct_radii(self):
        for peak in (0., 8.):
            tyre = Vehicle({"front_tyre_peak_angle_deg": peak, "front_wheel_inertia_kgm2": .7}).tyres[0]
            rolling, arm, dt = .31, .28, .002
            for direction in (-1, 1):
                omega = 40.*direction
                speed = omega*rolling
                fx, _, spin = tyre.contact(omega, speed, rolling, 0., 0., 2000., 2000., 0., dt, arm=arm)
                self.assertAlmostEqual(fx, 0.)
                self.assertAlmostEqual(spin, omega)
                drive, loss = direction*400., 10.
                fx, _, spin = tyre.contact(omega, speed, rolling, drive, loss, 2000., 2000., 0., dt, arm=arm)
                self.assertGreater(direction*fx, 0.)
                self.assertAlmostEqual(tyre.inertia*(spin-omega)/dt,
                                       (drive-direction*loss)*rolling - fx*arm, places=7)

    def test_underinflation_increases_rolling_resistance_in_both_directions(self):
        def coast(ideal, direction):
            params = {"drag_area_m2": 0., "rolling_resistance_coefficient": .01}
            for axle in ("front", "rear"):
                params.update({f"{axle}_tyre_cold_pressure_psi": 20.,
                               f"{axle}_tyre_ideal_pressure_psi": ideal,
                               f"{axle}_pressure_rolling_coefficient_per_psi": .001})
            car = Vehicle(params)
            car.u = direction * 10.
            return car.step(0., 0., 0.)["acceleration_body_x_g"]
        for direction in (-1, 1):
            normal = coast(20., direction)
            self.assertAlmostEqual(coast(18., direction), normal)
            self.assertAlmostEqual(coast(25., direction) - normal, -direction * .005, places=6)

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


class TyreConditionTests(unittest.TestCase):
    def test_rotating_tread_distributes_heat_and_a_locked_spot_cools(self):
        from driving_lab.physics.tyre_condition import TreadRing

        ring = TreadRing()
        ring.advance(0., math.tau, 5., 0., .01)
        self.assertEqual(ring.at(1.), 0.)
        ring.advance(.1, 0., 2., 0., .01)
        self.assertAlmostEqual(ring.at(.1), 22.)
        self.assertAlmostEqual(ring.at(2.), -2.)
        ring.advance(.1, 0., 0., 1., 3.)
        self.assertAlmostEqual(ring.at(.1), 22.*math.exp(-3.))

        # Moving backward over a sector boundary deposits the same work as
        # traversing that arc forward. Both updates conserve the mean.
        forward, reverse = TreadRing(), TreadRing()
        forward.advance(-.5, .9, 1., 0., .01)
        reverse.advance(.4, -.9, 1., 0., .01)
        points = [(i+.5)*math.tau/ring.sectors for i in range(ring.sectors)]
        self.assertAlmostEqual(sum(forward.at(a) for a in points), 0.)
        for angle in points:
            self.assertAlmostEqual(forward.at(angle), reverse.at(angle))

    def test_wear_sliding_load_lut_and_reset(self):
        model = {"tyre_wear_use_load": 1,
                 "front_tyre_wear_curve": [(0, .98), (.005, 1.), (.04, .70)],
                 "front_wheel_inertia_kgm2": .5, "brake_force_n": 50000}
        sim = Vehicle(model)
        tyre = sim.tyre_conditions[0]
        self.assertEqual(tyre.wear_increment(0., 4000, .01, 1), 0.)
        self.assertEqual(tyre.wear_increment(5., 0, .01, 1), 0.)
        self.assertAlmostEqual(tyre.wear_increment(5., 2000, 1., .5), .0025)
        self.assertGreater(tyre.wear_grip(.005), tyre.wear_grip(0.))
        self.assertLess(tyre.wear_grip(.03), tyre.wear_grip(.005))

        sim.u = 12.
        for _ in range(5):
            state = sim.step(0., 0., 1.)
        self.assertGreater(state["wheel_virtual_km"][0], 0.)
        self.assertAlmostEqual(state["wheel_wear_fraction"][0], state["wheel_virtual_km"][0]/.04)
        self.assertEqual(state["wheel_angular_speed_rad_s"][0], 0.)
        self.assertGreater(state["wheel_normalized_slip"][0], 1.)
        sim.reset()
        sim.tyre_wear_rate = 0.
        sim.u = 12.
        self.assertEqual(sim.step(0., 0., 1.)["wheel_virtual_km"], (0.,)*4)

    def test_wear_multiplier_changes_the_actual_braking_force(self):
        model = {"front_wheel_inertia_kgm2": .5, "brake_force_n": 50000,
                 "front_tyre_wear_curve": [[0., 1.], [2., .6]]}
        def braking_force(km):
            sim = Vehicle(model, dt=.001)
            sim.u = 12.
            sim.tyre_virtual_km[0] = km
            return abs(sim.step(0., 0., 1.)["wheel_longitudinal_force_n"][0])
        self.assertAlmostEqual(braking_force(2.) / braking_force(0.), .6)

    def test_tread_bands_and_practical_grip_share_the_contact_source(self):
        spec = {"front_tyre_tread_area_m2": .4, "front_tyre_surface_transfer": .02,
                "front_tyre_core_transfer": .003, "front_tyre_internal_core_transfer": .004,
                "front_tyre_ideal_pressure_psi": 28, "front_tyre_cold_pressure_psi": 20,
                "front_tyre_friction_heat": .25, "front_static_camber_deg": -3,
                "front_wheel_inertia_kgm2": .5, "brake_force_n": 50000,
                "front_tyre_temp_curve": [(0., .5), (60., 1.), (65., 1.), (110., .8)]}
        sim = Vehicle(spec)
        sim.u = 16.
        for _ in range(15):
            state = sim.step(0., 0., 1.)
        self.assertLess(state["wheel_inside_temperature_c"][0], state["wheel_outside_temperature_c"][0])
        self.assertGreater(state["wheel_inside_temperature_c"][1], state["wheel_outside_temperature_c"][1])
        for i in (0, 1):
            core = state["wheel_temperature_c"][i]
            mean = sum(state['wheel_'+part+'_temperature_c'][i] for part in ('inside','middle','outside'))/3.
            self.assertAlmostEqual(mean, state["wheel_surface_temperature_c"][i])
            self.assertGreater(state["wheel_practical_temperature_c"][i], core+.25*(mean-core))
            self.assertGreater(state["wheel_temperature_grip"][i], .5)
            self.assertEqual(state["wheel_optimal_temperature_c"][i], 62.5)
            low, high = state["wheel_temperature_window_c"][i]
            self.assertLess(low, 60.)
            self.assertGreater(high, 65.)
        self.assertIsNone(state["wheel_optimal_temperature_c"][3])

    def test_gauge_pressure_uses_session_air_density(self):
        tyre = Vehicle({"front_tyre_cold_pressure_psi": 18}).tyres[0]
        self.assertAlmostEqual(tyre.pressure(20., 20., 1.1), 18.)
        self.assertGreater(tyre.pressure(60., 20., 1.3), tyre.pressure(60., 20., 1.1))
