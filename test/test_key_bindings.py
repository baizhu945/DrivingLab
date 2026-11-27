"""Drive the input layer with rebound keyboard keys and a virtual button device."""

import ctypes as C
import struct
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest

from driving_lab.ui.bindings_ui import bind_key, captured_name
from driving_lab.inputs.native_controls import Devices, Inputs, SDL, keyboard_bindings, read_profile, update_profile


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

    def test_camera_default_and_existing_profiles(self):
        self.assertEqual(Inputs(self.devices, self.args).key_actions[58], "camera")
        self.assertEqual(keyboard_bindings({"keys": {"camera": ["Tab"]}})["camera"], ["F1", "Tab"])
        self.assertEqual(keyboard_bindings({"keys": {"help": ["F1"]}})["camera"], ["Tab"])
        for chosen in (["K"], []):
            self.assertEqual(keyboard_bindings({"keys": {"camera": chosen}})["camera"], chosen)
        update_profile(self.path, {"keys": {"camera": ["Tab"]}})
        self.assertEqual(keyboard_bindings(read_profile(self.path))["camera"], ["Tab"])

    def test_linked_default_preserves_profile_overrides_and_sequential_shift(self):
        self.path.with_name("ac-controls.ini").write_text(
            "[HEADER]\nINPUT_METHOD=X360\n[KEYBOARD]\nLEFT=37\n[GEARUP]\nKEY=0x55\nXBOXBUTTON=A\n"
            "[GEARDN]\nKEY=0x4A\nXBOXBUTTON=X\n[__EXT_LIGHT_A]\nKEY=0x41\n")
        update_profile(self.path, {"keys": {"shift_up": ["K"]}})
        inputs = Inputs(self.devices, self.args)
        self.assertEqual(inputs.key_names["shift_up"], ["K"])
        self.assertEqual(inputs.key_names["extra_a"], ["A"])
        self.assertEqual(inputs.pad_map["shift_up"], 0)
        self.assertNotIn("enable", inputs.pad_map)
        inputs.max_forward_gears = 2
        for role, gear in (("shift_up", 1), ("shift_up", 2), ("shift_up", 2),
                           ("shift_down", 1), ("shift_down", 0), ("shift_down", -1)):
            inputs.action(role)
            self.assertEqual(inputs.manual_gear, gear)
            self.assertEqual(inputs.gear, min(gear, 1))
        update_profile(self.path, {"keys": {}})
        self.assertEqual(Inputs(self.devices,self.args).key_names["shift_up"], ["U"])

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

    def test_high_buttons_and_hat_pulses_survive_between_frames(self):
        attach = self.sdl.lib.SDL_JoystickAttachVirtual
        attach.argtypes, attach.restype = [C.c_int] * 4, C.c_int
        index = attach(2, 3, 128, 2)
        self.assertGreaterEqual(index, 0)
        self.devices.refresh()
        wheel = self.devices.lookup(str(index))
        update_profile(self.path, {"buttons": {"shift_up": [wheel.token, 117],
                                              "apps": [wheel.token, "hat1.2"],
                                              "help": [wheel.token, "hat1.3"],
                                              "throttle": [wheel.token, 125],
                                              "reset": [wheel.token, 127]}})
        inputs = Inputs(self.devices, self.args)
        inputs.max_forward_gears = 6
        set_button = self.sdl.lib.SDL_JoystickSetVirtualButton
        set_hat = self.sdl.lib.SDL_JoystickSetVirtualHat
        set_button.argtypes = set_hat.argtypes = [C.c_void_p, C.c_int, C.c_uint8]

        # Three complete encoder pulses, all released before the render/input loop runs.
        for _ in range(3):
            for value in (1, 0):
                self.assertEqual(set_button(wheel.joystick, 117, value), 0)
                self.sdl.JoystickUpdate()
        for value in (2, 3, 0):
            self.assertEqual(set_hat(wheel.joystick, 1, value), 0)
            self.sdl.JoystickUpdate()
        self.assertEqual(set_button(wheel.joystick, 125, 1), 0)
        self.assertEqual(set_button(wheel.joystick, 127, 1), 0)
        self.sdl.JoystickUpdate()

        event = C.create_string_buffer(64)
        presses = []
        while self.sdl.PollEvent(event):
            kind, = struct.unpack_from("=I", event.raw)
            presses.extend(inputs.button_event(kind, event.raw))
        self.assertEqual(presses.count("shift_up"), 3)
        self.assertEqual([role for role in presses if role in ("apps", "help")], ["apps", "help"])
        self.assertIn("throttle", presses)
        self.assertIn("reset", presses)
        self.assertFalse(inputs.poll_button_presses())  # the snapshot cannot repeat an edge
        for role in presses:
            if role == "shift_up":
                inputs.action(role)
        self.assertEqual(inputs.manual_gear, 3)
        self.assertEqual(inputs.command([0]*512, .3, 180)["throttle"], 1.)
        self.assertEqual(set_button(wheel.joystick, 125, 0), 0)
        self.sdl.JoystickUpdate()
        inputs.update_buttons()
        self.assertEqual(inputs.command([0]*512, .3, 180)["throttle"], 0.)

    def test_separate_button_box_reconnects_to_saved_token(self):
        attach = self.sdl.lib.SDL_JoystickAttachVirtual
        attach.argtypes, attach.restype = [C.c_int] * 4, C.c_int
        detach = self.sdl.lib.SDL_JoystickDetachVirtual
        detach.argtypes, detach.restype = [C.c_int], C.c_int
        set_button = self.sdl.lib.SDL_JoystickSetVirtualButton
        set_button.argtypes = [C.c_void_p, C.c_int, C.c_uint8]
        wheel_index = attach(2, 3, 1, 0)
        box_index = attach(0, 0, 32, 1)
        self.assertGreaterEqual(min(wheel_index, box_index), 0)
        self.devices.refresh()
        box = self.devices.lookup(str(box_index))
        token = box.token
        update_profile(self.path, {"buttons": {"extra_c": [token, 31]}})
        controls = Inputs(self.devices, self.args)

        self.assertEqual(set_button(box.joystick, 31, 1), 0)
        self.sdl.PumpEvents()
        self.assertIn("extra_c", controls.update_buttons())
        self.assertTrue(controls.extras["extra_c"])
        self.assertEqual(detach(box_index), 0)
        self.sdl.PumpEvents()
        self.devices.refresh()
        self.assertIsNone(self.devices.lookup(token))
        self.assertFalse(controls.update_buttons())
        self.assertEqual(detach(wheel_index), 0)
        self.sdl.PumpEvents()
        self.devices.refresh()
        next_index = attach(0, 0, 32, 1)
        self.assertGreaterEqual(next_index, 0)
        self.devices.refresh()
        box = self.devices.lookup(token)
        self.assertIsNotNone(box)
        self.assertEqual(set_button(box.joystick, 31, 1), 0)
        self.sdl.PumpEvents()
        self.assertIn("extra_c", controls.update_buttons())
        self.assertFalse(controls.extras["extra_c"])

    def test_button_profile_rejects_invalid_controls(self):
        from driving_lab.inputs.native_controls import parse_button
        for invalid in ("camera=abc:-1", "camera=abc:hat-1.1", "camera=abc:hat0.5",
                        "camera=:3", "invalid=abc:0"):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                parse_button(invalid)
        self.assertEqual(parse_button("camera=wheel:hat2.8"), ("camera", ("wheel", "hat2.8")))
        self.assertEqual(parse_button("extra_a=0:113"), ("extra_a", ("0", 113)))

    def test_virtual_wheel_button_toggles_extra_once_per_press(self):
        attach = self.sdl.lib.SDL_JoystickAttachVirtual
        attach.argtypes = [C.c_int] * 4
        attach.restype = C.c_int
        index = attach(2, 1, 2, 0)
        self.assertGreaterEqual(index, 0)
        self.devices.refresh()
        wheel = self.devices.lookup(str(index))
        self.args.button = [f"extra_d={wheel.token}:0", f"camera={wheel.token}:1"]
        controls = Inputs(self.devices, self.args)
        set_button = self.sdl.lib.SDL_JoystickSetVirtualButton
        set_button.argtypes = [C.c_void_p, C.c_int, C.c_uint8]
        for pressed, expected in [(1, True), (1, True), (0, True), (1, False)]:
            self.assertEqual(set_button(wheel.joystick, 0, pressed), 0)
            self.sdl.PumpEvents()
            controls.update_buttons()
            self.assertEqual(controls.command([0] * 512, .01, 300)["extra_d"], expected)
        self.assertEqual(set_button(wheel.joystick, 1, 1), 0)
        self.sdl.PumpEvents()
        self.assertIn("camera", controls.update_buttons(suppress=True))
        self.assertNotIn("camera", controls.update_buttons())


if __name__ == "__main__":
    unittest.main()
