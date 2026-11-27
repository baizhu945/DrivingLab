"""Match the same keyboard chord during setup and SDL driving."""
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

from driving_lab.ui.bindings_ui import bind_key, captured_name
from driving_lab.inputs.native_controls import DEFAULT_KEYS, Devices, Inputs, SDL, canonical_key_name, update_profile


class KeyChordTests(unittest.TestCase):
    def test_capture_and_conflicts(self):
        event = SimpleNamespace(keysym="KP_Add", char="+", state=8 | 16)  # Alt and Num Lock.
        self.assertEqual(captured_name(event), "Alt+Keypad +")
        self.assertEqual(canonical_key_name("shift+ctrl+J"), "Ctrl+Shift+J")
        keys = {"help": ["Ctrl+Shift+J"], "pause": []}
        with self.assertRaises(ValueError):
            bind_key(keys, "pause", "Shift+Ctrl+J")
        with self.assertRaises(ValueError):
            bind_key(keys, "pause", "Ctrl+Escape")
        bind_key(keys, "pause", "J")
        self.assertEqual(keys["pause"], ["J"])

    def test_scancodes_and_held_chords(self):
        root = Path(self.enterContext(TemporaryDirectory()))
        path = root / "controls.json"
        keys = {role: [] for role in DEFAULT_KEYS}
        keys.update(throttle=["Ctrl+O", "Up"], brake=["Left Shift"], extra_d=["Alt+Keypad +"],
                    help=["Keypad +"], reset=["Ctrl+Shift+J"])
        update_profile(path, {"keys": keys})
        sdl = SDL(False)
        self.addCleanup(sdl.Quit)
        devices = Devices(sdl)
        self.addCleanup(devices.close)
        controls = Inputs(devices, SimpleNamespace(controls=path, axis=[], button=[]))
        self.assertEqual(controls.key_action(87, 0x100 | 0x1000), "extra_d")  # Left Alt and Num Lock.
        self.assertEqual(controls.key_action(87, 0x200), "extra_d")           # Right Alt.
        self.assertEqual(controls.key_action(87, 0), "help")
        self.assertIsNone(controls.key_action(87, 0x40))
        self.assertEqual(controls.key_action(13, 0x80 | 1), "reset")
        self.assertIsNone(controls.key_action(13, 0x80))
        state = [0] * 512
        state[18] = 1  # O without Ctrl.
        self.assertEqual(controls.command(state, 1, 360)["throttle"], 0)
        state[224] = 1
        self.assertEqual(controls.command(state, 1, 360)["throttle"], 1)
        state[224] = 0
        state[225] = 1
        self.assertEqual(controls.command(state, 1, 360)["brake"], 1)
        self.assertEqual(controls.key_action(225, 1), "brake")
        state[82] = state[226] = 1  # Holding Up while using Alt with another key.
        self.assertEqual(controls.command(state, 1, 360)["throttle"], 1)


if __name__ == "__main__":
    unittest.main()
