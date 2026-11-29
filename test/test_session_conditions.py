import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from driving_lab.session_conditions import (Conditions, EnvironmentSettings, ac_config_file, matched_race,
                                            race_fingerprint, saved_camera, selected_skin)
from driving_lab.physics.vehicle import Vehicle


class ConditionsTest(unittest.TestCase):
    def test_ideal_and_custom_resolve_actual_environment(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            track = root / 'ExampleTrack'
            (root/'track-atmosphere.json').write_text('{"exampletrack":{"air_pressure_pa":99550}}')
            ideal = Conditions.for_session(root, None, track, environment=EnvironmentSettings())
            custom = EnvironmentSettings(mode='custom', ambient_c=32, road_c=36, wind_speed_kmh=20,
                                         wind_direction_deg=90)
            hot = Conditions.for_session(root, None, track, environment=custom)
            self.assertEqual((ideal.ambient_c, ideal.road_c, ideal.initial_tyre_c, ideal.wind_z_kmh), (26, 36, 26, 0))
            self.assertEqual((hot.ambient_c, hot.road_c, hot.initial_tyre_c), (32, 36, 32))
            self.assertAlmostEqual(hot.wind_x_kmh, 8.8)
            self.assertAlmostEqual(hot.wind_z_kmh, 0)
            self.assertAlmostEqual(ideal.air_density_kg_m3, 1.159297, places=6)
            self.assertAlmostEqual(hot.air_density_kg_m3 / ideal.air_density_kg_m3, 299.15/305.15)
            self.assertEqual(EnvironmentSettings.from_selection(custom.to_selection()), custom)
            self.assertEqual(EnvironmentSettings.from_selection({'mode':'custom', 'ambient_c':float('nan')}),
                             EnvironmentSettings())
            for values in ({'wind_speed_kmh':-1}, {'ambient_c':True}, {'wind_direction_deg':361}):
                with self.assertRaises(ValueError):
                    EnvironmentSettings(mode='custom', **values)
            self.assertEqual(EnvironmentSettings(mode='custom', ambient_c=18).road_temperature_c, 25)

    def test_environment_keeps_race_assists_and_snapshot_has_priority(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            car, track = root/'car', root/'track'
            (car/'data').mkdir(parents=True)
            (car/'data/tyres.ini').write_text('[ADDITIONAL1]\nBLANKETS_TEMP=63')
            (root/'assists.ini').write_text('[ASSISTS]\nTYRE_BLANKETS=1\nTYRE_WEAR=1.5')
            (root/'race.ini').write_text('[RACE]\nMODEL=car\nTRACK=track\n[TEMPERATURE]\nAMBIENT=18\nROAD=25\n'
                                        '[DYNAMIC_TRACK]\nSESSION_START=90\n'
                                        '[WIND]\nSPEED_KMH_MIN=10\nSPEED_KMH_MAX=10\nDIRECTION_DEG=0')
            inherited = Conditions.for_session(root, car, track, environment=EnvironmentSettings())
            self.assertAlmostEqual(inherited.wind_z_kmh, -4.4)
            ideal = Conditions.for_session(root, car, track, environment=EnvironmentSettings(mode='ideal'))
            self.assertEqual((ideal.ambient_c, ideal.road_c, ideal.initial_tyre_c, ideal.wind_z_kmh, ideal.grip,
                              ideal.tyre_wear_rate), (26, 36, 63, 0, .9, 1.5))
            exact = root/'measured.json'
            exact.write_text('{"ambient_c":30,"road_c":32,"wind_z_kmh":10}')
            measured = Conditions.for_session(root, car, track, exact, environment=EnvironmentSettings(mode='ideal'))
            self.assertEqual((measured.ambient_c, measured.road_c, measured.wind_z_kmh), (30, 32, 10))

    def test_track_elevation_drives_pressure_at_the_selected_temperature(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            track = root/'hill'
            (root/'track-atmosphere.json').write_text('{"hill":{"altitude_m":150}}')
            for temp in (18, 26, 32):
                settings = EnvironmentSettings(mode='custom', ambient_c=temp)
                conditions = Conditions.for_session(root, None, track, environment=settings)
                sea_level = Conditions.for_session(root, None, None, environment=settings)
                expected = math.exp(-9.80665 * 150 / (287.05 * (273.15 + temp)))
                self.assertAlmostEqual(conditions.air_density_kg_m3 / sea_level.air_density_kg_m3, expected)

    def test_matching_external_session_and_linked_assists(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            library, cfg = root/'library', root/'cfg'
            library.mkdir()
            cfg.mkdir()
            (cfg/'controls.ini').touch()
            (library/'ac-controls.ini').symlink_to(cfg/'controls.ini')
            car, track = root/'Car', root/'Track'
            (car/'data').mkdir(parents=True)
            (car/'data/tyres.ini').write_text('[ADDITIONAL1]\nBLANKETS_TEMP=63')
            (cfg/'race.ini').write_text('[RACE]\nMODEL=car\nTRACK=track\n[TEMPERATURE]\nAMBIENT=0\nROAD=4\n'
                                        '[WIND]\nSPEED_KMH_MIN=6\nSPEED_KMH_MAX=14\nDIRECTION_DEG=0\n'
                                        '[DYNAMIC_TRACK]\nSESSION_START=94\n[LIGHTING]\nSUN_ANGLE=-20')
            (cfg/'assists.ini').write_text('[ASSISTS]\nTYRE_BLANKETS=1\nTYRE_WEAR=2.5')
            cond = Conditions.for_session(library, car, track)
            self.assertEqual((cond.ambient_c, cond.road_c, cond.initial_tyre_c, cond.grip), (0, 4, 63, .94))
            self.assertEqual(cond.tyre_wear_rate, 2.5)
            self.assertEqual((cond.wind_x_kmh, cond.wind_z_kmh, cond.sun_angle_deg), (0, -10, -20))
            self.assertEqual(Conditions.for_session(library, car, root/'Other'), Conditions())
            (library/'assists.ini').write_text('[ASSISTS]\nTYRE_BLANKETS=0\nTYRE_WEAR=0')
            self.assertEqual(Conditions.for_session(library, car, track).tyre_wear_rate, 0)
            self.assertEqual(ac_config_file(library, 'assists.ini'), library/'assists.ini')
            self.assertEqual(Conditions.for_session(library, car, track).initial_tyre_c, 0)
            (library/'race.ini').write_text('[RACE]\nMODEL=car\nTRACK=track\nCONFIG_TRACK=short')
            self.assertEqual(Conditions.for_session(library, car, track), Conditions())

    def test_missing_sibling_of_linked_controls_falls_back_to_game_documents(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            library, linked, game = [root/name for name in ('library', 'declarative', 'game')]
            for directory in (library, linked, game):
                directory.mkdir()
            (linked/'controls.ini').touch()
            (library/'ac-controls.ini').symlink_to(linked/'controls.ini')
            (game/'race.ini').touch()
            with patch('driving_lab.session_conditions.library_root', return_value=library), \
                    patch('driving_lab.session_conditions.ac_documents_config', return_value=game):
                self.assertEqual(ac_config_file(library, 'race.ini'), game/'race.ini')
                (linked/'race.ini').touch()
                self.assertEqual(ac_config_file(library, 'race.ini'), linked/'race.ini')

    def test_captured_light_and_density_are_scoped_to_matching_weather(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            car, track = root/'car', root/'track'
            ini = root/'race.ini'
            race = '[RACE]\nMODEL=car\nTRACK=track\n[WEATHER]\nNAME=clear\n[WIND]\nSPEED_KMH_MIN=10\nSPEED_KMH_MAX=10\n'
            ini.write_text(race+'DIRECTION_DEG=90')
            signature = race_fingerprint(matched_race(root, car, track))
            (root/'reference-conditions.json').write_text(json.dumps(dict(
                race_fingerprint=signature, conditions=dict(sun_direction=[1,1,0], air_density_kg_m3=1.08))))
            current = Conditions.for_session(root, car, track)
            self.assertEqual(current.air_density_kg_m3, 1.08)
            self.assertEqual(current.wind_x_kmh, 10)
            ini.write_text(race+'DIRECTION_DEG=270')
            changed = Conditions.for_session(root, car, track)
            self.assertIsNone(changed.sun_direction)
            self.assertEqual(changed.wind_x_kmh, -10)

    def test_multiple_reference_conditions_select_only_the_matching_race(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            car, track = root / "car", root / "track"
            directory = root / "reference-conditions"
            directory.mkdir()
            def weather(speed):
                (root / "race.ini").write_text(f"[RACE]\nMODEL=car\nTRACK=track\n[WIND]\n"
                                               f"SPEED_KMH_MIN={speed}\nSPEED_KMH_MAX={speed}\nDIRECTION_DEG=0")
                return race_fingerprint(matched_race(root, car, track))
            for speed in (4, 12):
                key = weather(speed)
                (directory / (key + ".json")).write_text(json.dumps(dict(
                    race_fingerprint=key, conditions={"wind_x_kmh": speed / 2})))
            for speed in (12, 4, 20):
                weather(speed)
                result = Conditions.for_session(root, car, track)
                self.assertEqual(result.wind_x_kmh, 0 if speed == 20 else speed / 2)
                self.assertEqual(result.wind_z_kmh, -speed)

    def test_selected_skin_and_camera_use_the_local_names(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            car = root/'car'
            for name in ("Base", "Blue"):
                (car/'skins'/name).mkdir(parents=True)
            self.assertEqual(selected_skin(car, {"CAR_0": {"SKIN": "bLuE"}}).name, "Blue")
            self.assertEqual(selected_skin(car, {"CAR_0": {"SKIN": "../unknown"}}).name, "Base")
            (root/'camera_manager.ini').write_text('[LAST_CAMERA]\nMODE=0')
            self.assertEqual(saved_camera(root), "cockpit")
            (root/'camera_manager.ini').write_text('[LAST_CAMERA]\nMODE=2\nDRIVABLE_MODE=3')
            self.assertEqual(saved_camera(root), "nose")
            self.assertEqual(saved_camera(car), "chase")

    def test_snapshot_replaces_external_config_and_survives_reset(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp)/'conditions.json'
            snapshot = dict(wind_z_kmh=36, air_density_kg_m3=1.06, ambient_c=6, sun_direction=[0, 2, 0])
            path.write_text(json.dumps(snapshot))
            cond = Conditions.for_session(Path(tmp), None, None, path)
            self.assertEqual(cond.sun_direction, (0, 1, 0))
            car = Vehicle()
            cond.apply(car)
            for _ in range(2):
                state = car.reset(0, 0, 0)
                self.assertEqual(state['wind_world_mps'], (0, 10))
                self.assertEqual(state['wheel_temperature_c'], (6,)*4)
                self.assertEqual(state['air_density_kg_m3'], 1.06)
            for data in ({'tyre_wear_rate': -1}, {'grip': -1}, {'air_density_kg_m3': 'nan'}, {'sun_direction': [0,0,0]},
                         {'sun_direction': [1,2]}, {'wind': 0}):
                path.write_text(json.dumps(data))
                with self.assertRaises(ValueError):
                    Conditions.for_session(Path(tmp), None, None, path)

    def test_fore_aft_wind_changes_load_and_drag_but_not_rolling_speed(self):
        def flow(heading, wind, density):
            car = Vehicle({'rolling_resistance_coefficient': 0, 'front_lift_area_m2': .8,
                           'rear_lift_area_m2': .8, 'drag_area_m2': 1}, dt=.002)
            Conditions(wind_z_kmh=wind, air_density_kg_m3=density).apply(car)
            car.reset(0, 0, heading)
            car.u = 10
            state = car.step(0, 0, 0)
            return state['acceleration_body_x_g'], sum(state['wheel_load_n'])
        tail, still, head = [flow(0, wind, 1.2) for wind in (36, 0, -36)]
        self.assertAlmostEqual(tail[0], 0)
        self.assertLess(head[0], still[0])
        self.assertGreater(head[1], still[1])
        self.assertLess(still[0], tail[0])
        self.assertGreater(still[1], tail[1])
        self.assertAlmostEqual(flow(math.pi, 36, 1.2)[0], head[0])
        self.assertAlmostEqual(flow(0, -36, .6)[0], head[0]/2, places=5)

    def test_tailwind_overtaking_a_forward_facing_fin_releases_lift(self):
        from driving_lab.physics.vehicle import VerticalFin
        fin = VerticalFin(0, 0, .5, ((-90, 1, 0), (90, -1, 0)))
        self.assertEqual(fin.forces(-2, 1, 0), (0., 0.))
        self.assertLess(fin.forces(2, 1, 0)[1], 0.)

    def test_crosswind_produces_opposite_sideslip_with_symmetric_fins(self):
        params = {'rolling_resistance_coefficient': 0, 'drag_area_m2': .6,
                  'aero_fins': [dict(forward_m=-1, left_m=0, up_m=.6,
                                    curve=[(-90,1,.2), (0,0,.2), (90,-1,.2)])]}
        vals = []
        for wind in (-36, 36):
            car = Vehicle(params, dt=.002)
            Conditions(wind_x_kmh=wind).apply(car)
            car.reset(0, 0, 0)
            car.u = 12
            state = car.step(0, 0, 0)
            vals.append((state['acceleration_body_y_g'], state['yaw_rate']))
        for left, right in zip(*vals):
            self.assertNotEqual(left, 0)
            self.assertAlmostEqual(left, -right)
