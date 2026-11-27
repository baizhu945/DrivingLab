"""Exercise the input layer with SDL-generated devices and synthetic positions."""

import ctypes as C
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

from driving_lab.inputs.native_controls import SDL, Binding, Calibration, Devices, Inputs, parse_axis

# SDL exposes all axes as signed 16-bit channels, regardless of the attached device.
AXIS_MAX = (1 << (8 * C.sizeof(C.c_int16) - 1)) - 1
AXIS_MIN = -AXIS_MAX - 1


class ControlTests(unittest.TestCase):
    def test_deadzone_and_asymmetric_steering(self):
        center = AXIS_MAX // 8
        _, binding = parse_axis(f"steer=0:0:{AXIS_MAX}:{AXIS_MIN}:0.1:{center}")
        self.assertEqual(binding.value("steer", center + AXIS_MAX // 64), 0)
        self.assertEqual(binding.value("steer", AXIS_MAX), -1)
        self.assertEqual(binding.value("steer", AXIS_MIN), 1)
        with self.assertRaises(ValueError):
            Binding("0", 0, center, center).validate("brake")

    def test_physical_ranges_use_degrees_across_cars(self):
        right, left = 32767, -32768
        for total in (270, 540, 900, 1080, 2160):
            with self.subTest(base_degrees=total):
                _, wheel = parse_axis(f"steer=wheel:0:{right}:{left}:0:0:{total/2}")
                raw = round(left * 90 / (total/2))
                for car_lock in (135, 360, 540):
                    self.assertAlmostEqual(wheel.steer_degrees(raw, car_lock), 90., delta=.04)
                    self.assertEqual(wheel.steer_degrees(left, car_lock), min(car_lock, total/2))
                    self.assertEqual(wheel.steer_degrees(right, car_lock), -min(car_lock, total/2))
        legacy = Binding("wheel", 0, right, left, .0, 0)
        self.assertEqual(legacy.steer_degrees(-8192, 360), 90)
        self.assertEqual(legacy.steer_degrees(-8192, 120), 30)
        for angle in (0, -1, float("inf"), float("nan")):
            with self.assertRaises(ValueError):
                Binding("wheel", 0, right, left, 0, 0, angle).validate("steer")
        with self.assertRaises(ValueError):
            Binding("wheel", 0, left, right, 0, None, 90).validate("brake")

    def test_measured_reference_extrapolates_and_can_keep_the_pedals(self):
        from driving_lab.inputs.native_controls import read_profile, update_profile
        from driving_lab.physics.vehicle import Vehicle

        sdl = SDL(False)
        self.addCleanup(sdl.Quit)
        attach = sdl.lib.SDL_JoystickAttachVirtual
        attach.argtypes = [C.c_int] * 4
        attach.restype = C.c_int
        index = attach(2, 1, 0, 0)
        self.assertGreaterEqual(index, 0)
        devices = Devices(sdl)
        self.addCleanup(devices.close)
        wheel = devices.lookup(str(index))
        set_axis = sdl.lib.SDL_JoystickSetVirtualAxis
        set_axis.argtypes = [C.c_void_p, C.c_int, C.c_int16]
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/"controls.json"
            saved_pedal = dict(device="pedals", axis=0, low=AXIS_MIN, high=AXIS_MAX)
            update_profile(path, {"axes": {"brake": saved_pedal}})
            args = SimpleNamespace(axis=[], button=[], controls=path)
            inputs = Inputs(devices, args)
            wizard = Calibration(inputs, include_pedals=False)
            def position(raw):
                self.assertEqual(set_axis(wheel.joystick, 0, raw), 0)
                sdl.PumpEvents()
            # An off-centre base with unequal left/right gains; the movement
            # at 90 degrees on a long-travel base can be below 4000 raw units.
            for raw, done in ((1500, False), (4200, False), (-1500, True)):
                position(raw)
                self.assertEqual(wizard.capture(), done)
            saved = read_profile(path)["axes"]
            self.assertEqual(saved["steer"]["reference_degrees"], 90)
            self.assertEqual(saved["brake"]["device"], saved_pedal["device"])
            inputs = Inputs(devices, args)
            model = Vehicle({"steering_lock_deg": 135})
            for raw, actual in ((1500, 0), (2850, -45), (-1500, 90), (6900, -180), (-7500, 270)):
                position(raw)
                for lock in (model.steer_lock, 450):
                    cmd = inputs.command([0] * 512, .01, lock)
                    self.assertAlmostEqual(cmd["steer_deg"], max(-lock, min(lock, actual)))
                    state = model.step(cmd["steer_deg"], 0, 1)
                    self.assertAlmostEqual(state["steering_angle_deg"],
                                           max(-model.steer_lock, min(model.steer_lock, actual)))

    def test_two_virtual_devices_and_saved_profile(self):
        sdl = SDL(False)
        self.addCleanup(sdl.Quit)
        attach = sdl.lib.SDL_JoystickAttachVirtual
        attach.argtypes = [C.c_int] * 4
        attach.restype = C.c_int
        wheel_index, pedal_index = (attach(2, count, 1, 0) for count in (1, 2))
        self.assertGreaterEqual(min(wheel_index, pedal_index), 0)
        devices = Devices(sdl)
        self.addCleanup(devices.close)
        wheel, pedals = (devices.lookup(str(i)) for i in (wheel_index, pedal_index))
        set_axis = sdl.lib.SDL_JoystickSetVirtualAxis
        set_axis.argtypes = [C.c_void_p, C.c_int, C.c_int16]
        set_button = sdl.lib.SDL_JoystickSetVirtualButton
        set_button.argtypes = [C.c_void_p, C.c_int, C.c_uint8]
        with tempfile.TemporaryDirectory() as directory:
            args = SimpleNamespace(
                axis=[],
                button=[f"enable={pedal_index}:0"],
                controls=Path(directory) / "controls.json",
            )
            inputs = Inputs(devices, args)
            calibration = Calibration(inputs)

            def capture(steer=0, throttle=AXIS_MAX, brake=AXIS_MIN):
                for dev, axis, value in (
                    (wheel, 0, steer),
                    (pedals, 0, throttle),
                    (pedals, 1, brake),
                ):
                    self.assertEqual(set_axis(dev.joystick, axis, value), 0)
                sdl.PumpEvents()
                return calibration.capture()

            self.assertFalse(capture())
            self.assertFalse(capture(steer=AXIS_MAX))
            self.assertFalse(capture(steer=AXIS_MIN))
            self.assertFalse(capture(throttle=AXIS_MIN))
            self.assertTrue(capture(brake=AXIS_MAX))

            inputs = Inputs(devices, args)
            set_axis(wheel.joystick, 0, AXIS_MIN)
            set_axis(pedals.joystick, 0, AXIS_MIN)
            set_button(pedals.joystick, 0, 1)
            sdl.PumpEvents()
            inputs.update_buttons()
            inputs.update_buttons()
            # A unit steering lock expresses the following checks in normalized units.
            dt = 1 / 60
            keys = [0] * 512
            output = inputs.command(keys, dt, 1)
            self.assertEqual(
                (
                    output["steer_deg"],
                    output["throttle"],
                    output["brake"],
                    output["enabled"],
                ),
                (1, 1, 1, False),
            )

            # Emulate right steering in memory without posting keyboard events.
            keys[7] = 1
            for _ in range(round(1 / dt)):
                output = inputs.command(keys, dt, 1)
            self.assertEqual(output["steer_deg"], -1)


if __name__ == "__main__":
    unittest.main()
