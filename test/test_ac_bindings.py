"""Conversion tests for AC virtual keys and logical gamepad bindings."""
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from driving_lab.inputs.ac_bindings import read_ac_defaults


class ACBindingsTest(unittest.TestCase):
    def load(self, text):
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "controls.ini"
            path.write_text(text, encoding="utf-8-sig")
            return read_ac_defaults(path)

    def test_virtual_keys_modifiers_and_builtin_camera(self):
        profile = self.load("""
[HEADER]
INPUT_METHOD=KEYBOARD
[KEYBOARD]
GAS=0x49; I
BRAKE=75
LEFT=0x25
RIGHT=0x27
[__EXT_LIGHT_A]
KEY=0x45
KEY_MODIFICATOR=; plain E
[__EXT_LIGHT_C]
KEY=0x31
KEY_MODIFICATOR=16, 17 ; Control+Shift+1
[__EXT_LIGHT_D]
KEY=107
KEY_MODIFICATOR=18 ; Alt+Keypad +
[ACTION_CHANGE_CAMERA]
KEY=-1
[RESET_RACE]
KEY=81
[HIDE_APPS]
KEY=76
""")
        keys = profile["keys"]
        self.assertEqual([keys[k] for k in ("throttle","brake","left","right")], [["I"],["K"],["Left"],["Right"]])
        self.assertEqual([keys[k] for k in ("extra_a","extra_c","extra_d")], [["E"],["Ctrl+Shift+1"],["Alt+Keypad +"]])
        self.assertEqual(keys["camera"], ["F1"])
        self.assertEqual(keys["reset"], ["Ctrl+Q"])
        self.assertEqual(keys["apps"], ["Ctrl+L"])
        self.assertEqual(profile["pad_buttons"], {})

    def test_sequential_keys_and_xinput_use_standard_buttons(self):
        body = """
[GEARUP]
KEY=65
XBOXBUTTON=Y
JOY=0
BUTTON=113
[GEARDN]
KEY=0x5A
XBOXBUTTON=-1
[__EXT_GEAR_UP]
KEY=66
KEY_MODIFICATOR=18
[__EXT_GEAR_NEUTRAL]
KEY=78
[ACTION_CHANGE_CAMERA]
KEY=86
XBOXBUTTON=BACK
"""
        profile = self.load("[HEADER]\nINPUT_METHOD=X360\n" + body)
        self.assertEqual(profile["keys"]["shift_up"], ["A", "Alt+B"])
        self.assertEqual(profile["keys"]["neutral"], ["N"])
        self.assertEqual(profile["keys"]["camera"], ["F1", "V"])
        self.assertEqual(profile["pad_buttons"]["shift_up"],3)
        self.assertIsNone(profile["pad_buttons"]["shift_down"])
        self.assertEqual(profile["pad_buttons"]["camera"],4)
        self.assertIsNone(profile["pad_buttons"]["enable"])
        self.assertEqual(self.load("[HEADER]\nINPUT_METHOD=WHEEL\n" + body)["pad_buttons"], {})

    def test_unsupported_modifier_never_becomes_a_bare_key(self):
        profile = self.load("[HEADER]\nINPUT_METHOD=KEYBOARD\n[__EXT_LIGHT_C]\nKEY=0x42\nKEY_MODIFICATOR=0xff")
        self.assertEqual(profile["keys"]["extra_c"], [])
        with self.assertRaises(ValueError):
            self.load("[ABOUT]\nNAME=Other kind of INI")


if __name__ == "__main__":
    unittest.main()
