from types import SimpleNamespace
import unittest

from driving_lab.ui.tyres_overlay import (
    BLUE, COMPACT_SIZE, FULL_SIZE, GREEN, GREY, RED, YELLOW,
    TyresOverlay, bottom_layout, pressure_colour, slip_warning, thermal_colour, wheel_faces,
)


def readings():
    return SimpleNamespace(
        speed_kmh=36., brake_pct=50.,
        wheel_temperature_c=(46., 60., 67., 70.),
        wheel_surface_temperature_c=(54.,) * 4,
        wheel_inside_temperature_c=(46., 70., 52., 34.),
        wheel_middle_temperature_c=(45., 66., 50., 33.),
        wheel_outside_temperature_c=(43., 60., 48., 32.),
        wheel_practical_temperature_c=(40., 60., 62., 80.),
        wheel_optimal_temperature_c=(60.,) * 4,
        wheel_temperature_grip=(.96, 1., .9991, .97),
        wheel_pressure_psi=(23.9, 25., 31., 0.),
        wheel_optimal_pressure_psi=(25.,) * 4,
        wheel_load_n=(500., 500., 0., 600.),
        wheel_normalized_slip=(7., 1.5, 3., .1),
        wheel_slip_ratio=(-1., .05, -.99, .01),
        wheel_angular_speed_rad_s=(0., 30., 0., 31.),
        wheel_rolling_radius_m=(.33,) * 4,
        wheel_wear_fraction=(.0, .5, .75, 1.),
        wheel_wear_grip=(.97, 1., .95, .84),
        tyre_compound_short_name="S",
    )


class TyresOverlayTests(unittest.TestCase):
    def test_tread_channels_retain_sdk_order_and_temperature_is_separate_from_wear(self):
        fl, fr, rl, rr = wheel_faces(readings())
        self.assertEqual(fl.bands, ("46", "45", "43"))
        self.assertEqual(fr.bands, ("70", "66", "60"))
        self.assertEqual(rl.bands, ("52", "50", "48"))
        self.assertEqual(rr.bands, ("34", "33", "32"))
        self.assertEqual((fl.rubber, fr.rubber, rr.rubber), (BLUE, GREEN, RED))
        self.assertEqual((fl.remaining, fr.remaining, rr.remaining), (34, 17, 0))
        self.assertEqual((fl.wear_ink, fr.wear_ink, rr.wear_ink), (YELLOW, GREEN, RED))
        self.assertEqual((fl.warning, fr.warning, rl.warning, rr.warning), ("LOCK", "SLIP", "", ""))
        self.assertEqual((fl.pressure, rr.pressure), ("23psi", "—"))
        self.assertEqual(pressure_colour(25., 25.), GREEN)
        self.assertEqual(pressure_colour(18., 20.), (0, 128, 255))
        self.assertEqual(pressure_colour(22., 20.), (255, 128, 0))
        self.assertEqual(pressure_colour(25., 50.), BLUE)
        self.assertNotEqual(thermal_colour(55., 60., .995), thermal_colour(65., 60., .995))
        self.assertEqual(thermal_colour(20., None, None), GREY)
        self.assertEqual(thermal_colour(32., 55., .985), (0, 64, 255))
        self.assertEqual(thermal_colour(49., 55., .995), (0, 191, 128))
        self.assertEqual(thermal_colour(61., 55., .995), (128, 191, 0))
        state = readings()
        state.wheel_wear_fraction = (.8, .9, 1., .56)
        self.assertEqual(wheel_faces(state)[0].remaining, 6)
        state.wheel_wear_grip = (.98, .95, .98001, .95001)
        self.assertEqual(tuple(w.wear_ink for w in wheel_faces(state)), (YELLOW, RED, GREEN, YELLOW))
        state.wheel_wear_available = (True, False, True, False)
        for face in wheel_faces(state)[1::2]:
            self.assertEqual((face.remaining, face.wear_ink), (0, GREY))

    def test_stationary_airborne_reversing_and_burnout(self):
        self.assertEqual(slip_warning(0., 600., 4., -1., 0., .3, 100), "")
        self.assertEqual(slip_warning(40., 0., 6., -1., 0., .3, 100), "")
        self.assertEqual(slip_warning(-40., 600., 6., 1., 0., .3, 100), "LOCK")
        self.assertEqual(slip_warning(0., 600., 5., 12., 100., .3, 50), "SLIP")
        self.assertEqual(slip_warning(40., 600., 1.01, .1, 36., .3, 0), "")

    def test_cached_readouts_and_each_wheel_in_the_rendered_frame(self):
        panel, state = TyresOverlay(), readings()
        full = panel.image(state, False)
        self.assertIs(panel.image(state, False), full)
        self.assertEqual(full.size, FULL_SIZE)
        self.assertEqual(full.getpixel((80, 91))[:3], BLUE)
        self.assertEqual(full.getpixel((150, 91))[:3], GREEN)
        self.assertEqual(full.getpixel((150, 163))[:3], RED)
        self.assertEqual(full.getpixel((52, 100))[:3], YELLOW)
        self.assertEqual(full.getpixel((183, 125))[:3], GREEN)
        self.assertNotEqual(full.getpixel((183, 100))[:3], GREEN)
        state.wheel_temperature_c = (30.,) * 4
        self.assertIsNot(panel.image(state, False), full)
        self.assertEqual(panel.image(state, True).size, COMPACT_SIZE)

    def test_bottom_hud_panels_stay_onscreen_and_disjoint(self):
        for w in (320, 480, 640, 800, 820, 1024, 1920, 2560, 3840):
            for h in (240, 360, 480, 720, 1440):
                with self.subTest(w=w, h=h):
                    compact, (x, y), (hx, hy, hw, hh) = bottom_layout(w, h)
                    tw, th = COMPACT_SIZE if compact else FULL_SIZE
                    self.assertTrue(0 <= x <= w - tw and 0 <= y <= h - th)
                    self.assertTrue(0 <= hx <= w - hw and 0 <= hy <= h - hh)
                    self.assertTrue(x + tw <= hx or y + th <= hy)
