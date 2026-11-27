"""Exercise selected KN5 node transforms and metadata refresh with synthetic tracks."""
import math
from pathlib import Path
import struct
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from kn5 import Reader
from track import Track, start_locations


def node(name, x, z, heading, children=()):
    cosine, sine = math.cos(heading), math.sin(heading)
    matrix = (cosine, 0, -sine, 0, 0, 1, 0, 0, sine, 0, cosine, 0, x, 0, z, 1)
    text = name.encode("ascii")
    return (struct.pack("<II", 1, len(text)) + text + struct.pack("<IB16f", len(children), 1, *matrix)
            + b"".join(children))


class TrackStartsTest(unittest.TestCase):
    def test_available_transforms_cache_and_exact_selection(self):
        with tempfile.TemporaryDirectory() as folder:
            directory = Path(folder)
            model = directory / "course.kn5"
            (directory / "ai").mkdir()
            positions = [(0, 0), (12, 0), (8, 9)]
            points = b"".join(struct.pack("<4fi", x, 0, z, 0, i) for i, (x, z) in enumerate(positions))
            (directory / "ai/fast_lane.ai").write_bytes(
                struct.pack("<4i", 7, 3, 0, 0) + points + struct.pack("<I", 3) + bytes(216))
            texture = bytes(262144)
            header = (b"sc6969" + struct.pack("<4I", 5, 1, 1, 1) + b"t" + struct.pack("<I", len(texture))
                      + texture + struct.pack("<I", 0))
            children = [node("AC_START_0", 1, -2, math.pi / 2),
                        node("AC_PIT_0", 0, 3, 0), node("AC_HOTLAP_START_0", -8, -4, math.pi)]
            model.write_bytes(header + node("ROOT", 5, 8, 0, children))
            # A metadata-only lookup skips the payload instead of allocating it.
            sizes = []
            original = Reader.read

            def read(reader, size):
                sizes.append(size)
                return original(reader, size)

            with patch.object(Reader, "read", read):
                places = start_locations(directory)
                calls = len(sizes)
                self.assertEqual(set(places), {"grid", "pits", "hotlap"})
                self.assertNotIn(len(texture), sizes)
                places.clear()
                self.assertIn("pits", start_locations(directory))
                self.assertEqual(len(sizes), calls)
            for kind, expected in (("grid", (6, 6, math.pi / 2)),
                                   ("pits", (5, 11, 0)), ("hotlap", (-3, 4, math.pi))):
                np.testing.assert_allclose(Track(directory, spawn=kind).start, expected, atol=1e-6)
            model.write_bytes(header + node("AC_PIT_0", 2, 3, 0))
            self.assertEqual(start_locations(directory), {"pits": (2, 3, 0)})
            self.assertEqual(Track(directory).start, (2, 3, 0))
            with self.assertRaisesRegex(ValueError, "hotlap"):
                Track(directory, spawn="hotlap")

    def test_builtin_advertises_its_defined_position(self):
        self.assertEqual(Track().starts, start_locations(None))
        with self.assertRaisesRegex(ValueError, "pits"):
            Track(spawn="pits")
