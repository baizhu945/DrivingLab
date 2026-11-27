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
