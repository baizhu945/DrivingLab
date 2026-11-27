"""Exercise selected KN5 node transforms and metadata refresh with synthetic tracks."""
import math
from pathlib import Path
import struct
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from driving_lab.content.kn5 import Reader
from driving_lab.tracks.track import Track, start_locations
from driving_lab.content.content_library import circuit_entry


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

    def test_manifest_places_secondary_model_mesh_start_and_gate(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            (root / "ai").mkdir()
            line = [(0, 0), (12, 0), (8, 9)]
            points = b"".join(struct.pack("<4fi", x, 0, z, 0, i) for i, (x, z) in enumerate(line))
            (root / "ai/fast_lane.ai").write_bytes(
                struct.pack("<4i", 7, 3, 0, 0) + points + struct.pack("<I", 3) + bytes(216))
            for name in ("ground.kn5", "timing.KN5"):
                (root / name).touch()
            manifest = root / "models.ini"
            contents = "[MODEL_1]\nFILE=timing.kn5\nPOSITION=10,1,20\nROTATION=90,0,0\n[MODEL_0]\nFILE=ground.kn5"
            manifest.write_text(contents)
            self.assertEqual(circuit_entry(root).track_dir, root)
            def read(path, geometry, **options):
                poses = {}
                if path.stem == "timing":
                    for name, x in (("AC_START_0", 0), ("AC_TIME_0_L", 1), ("AC_TIME_0_R", -1)):
                        poses[name] = np.eye(4)
                        poses[name][3, :3] = [x, 0, 3]
                parts = [(np.array([[0., 0., 3.]]), (), (255, 255, 255))] if geometry else []
                return parts, poses, dict(static=1, skinned=0, triangles=0)
            with patch("driving_lab.tracks.track.load_kn5", side_effect=read):
                track = Track(root, geometry=True)
                np.testing.assert_allclose(track.start, [13, 20, math.pi/2])
                self.assertEqual(start_locations(root)["grid"], track.start)
                self.assertEqual(list(track.model_paths), [root / "ground.kn5", root / "timing.KN5"])
                np.testing.assert_allclose(track.render_mesh[1][0], [[13, 1, 20]])
                np.testing.assert_allclose(track.gates[0][0], [13, 20])
                manifest.write_text(contents.replace("10,1,20", "11,1,20"))
                self.assertAlmostEqual(start_locations(root)["grid"][0], 14)
            manifest.write_text("[MODEL_0]\nFILE=missing.kn5\n")
            with self.assertRaises(ValueError):
                circuit_entry(root)
