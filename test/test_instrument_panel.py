from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

from PIL import Image
import numpy as np

from driving_lab.graphics.instrument_panel import Readout, atlas


class DigitalInstrumentTests(unittest.TestCase):
    def test_live_readings_lut_and_missing_channels(self):
        state = SimpleNamespace(speed_kmh=32., gear=1, transmission_gear=3)
        script = SimpleNamespace(controller_inputs={3: .25})
        def get(kind, lut=(), fmt=""):
            return Readout(kind, "km/h", lut, fmt, False).text(state, {"throttle": .1}, script)
        self.assertEqual(get("CPHYS_SCRIPT_3", ((0., 0.), (1., 100.)), "00.0"), "25.0")
        self.assertEqual(get("CPHYS_SCRIPT_4"), "")
        self.assertEqual(get("GEAR"), "3")
        self.assertEqual(get("SPEED"), "32")
        self.assertEqual(get("PLACE_HOLDER"), "km/h")
        self.assertEqual(get("WATER_TEMP"), "")
        self.assertEqual(get("GAS", ((0., 0.), (1., 100.))), "10")

    def test_font_atlas_uses_luminance_and_alpha(self):
        with TemporaryDirectory() as folder:
            root = Path(folder)
            Image.fromarray(np.array([[[255,255,255,128], [0,0,0,255]]], dtype=np.uint8)).save(root/"digits.png")
            (root/"digits.txt").write_text("0\n.5\n1\n")
            image, u = atlas([root], "digits")
            self.assertEqual(np.asarray(image.getchannel("A")).ravel().tolist(), [128, 0])
            np.testing.assert_allclose(u, [0., .5, 1.])
            (root/"digits.txt").write_text("nan")
            image, u = atlas([root], "digits")
            self.assertEqual(len(u), 96)
