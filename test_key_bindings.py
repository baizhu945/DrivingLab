"""Drive the input layer with rebound keyboard keys and a virtual button device."""

import ctypes as C
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest

from bindings_ui import bind_key, captured_name
from native_controls import Devices, Inputs, SDL, keyboard_bindings, read_profile, update_profile


class KeyBindingsTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.path = Path(directory.name) / "controls.json"
        self.args = SimpleNamespace(controls=self.path, axis=[], button=[])
        self.sdl = SDL(False)
        self.addCleanup(self.sdl.Quit)
        self.devices = Devices(self.sdl)
        self.addCleanup(self.devices.close)

    def test_rebind_clear_conflict_and_runtime(self):
        keys = keyboard_bindings({})
        bind_key(keys, "left", "J")
        keys["brake"] = []
        bind_key(keys, "camera", "K")
        with self.assertRaises(ValueError):
            bind_key(keys, "extra_a", "J")
        with self.assertRaises(ValueError):
            bind_key(keys, "reset", "Escape")
        self.assertEqual(captured_name(SimpleNamespace(keysym="Left", char="")), "Left")
        self.assertIsNone(captured_name(SimpleNamespace(keysym="question", char="?")))
        update_profile(self.path, {"keys": keys, "unrelated": {"keep": True}})
        controls = Inputs(self.devices, self.args)
        state = [0] * 512
        state[4] = state[44] = 1  # Former left and brake.
        self.assertEqual(controls.command(state, 1, 300)["steer_deg"], 0)
        self.assertEqual(controls.command(state, 1, 300)["brake"], 0)
        state[13] = 1  # J
        self.assertEqual(controls.command(state, 1, 300)["steer_deg"], 300)
        self.assertEqual(controls.key_actions[14], "camera")
        controls.action(controls.key_actions[28])  # Y
        self.assertTrue(controls.command(state, 1, 300)["extra_a"])
        controls.reset()
        self.assertFalse(controls.command(state, 1, 300)["extra_a"])
        controls.save()
        stored = read_profile(self.path)
        self.assertEqual(stored["keys"], keys)
        self.assertEqual(stored["unrelated"], {"keep": True})

    def test_virtual_wheel_button_toggles_extra_once_per_press(self):
        attach = self.sdl.lib.SDL_JoystickAttachVirtual
        attach.argtypes = [C.c_int] * 4
        attach.restype = C.c_int
        index = attach(2, 1, 1, 0)
        self.assertGreaterEqual(index, 0)
        self.devices.refresh()
        wheel = self.devices.lookup(str(index))
        self.args.button = [f"extra_d={wheel.token}:0"]
        controls = Inputs(self.devices, self.args)
        set_button = self.sdl.lib.SDL_JoystickSetVirtualButton
        set_button.argtypes = [C.c_void_p, C.c_int, C.c_uint8]
        for pressed, expected in [(1, True), (1, True), (0, True), (1, False)]:
            self.assertEqual(set_button(wheel.joystick, 0, pressed), 0)
            self.sdl.PumpEvents()
            controls.update_buttons()
            self.assertEqual(controls.command([0] * 512, .01, 300)["extra_d"], expected)


if __name__ == "__main__":
    unittest.main()
