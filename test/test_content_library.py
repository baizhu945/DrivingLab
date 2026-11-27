"""Asset-free regression tests for the local model library."""

import os
from pathlib import Path
import struct
import tempfile
import unittest
from unittest.mock import patch

from driving_lab.content.content_library import ContentLibrary
from driving_lab.tracks.track import Track, base_kn5


class ContentLibraryTest(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.temp = Path(folder.name)
        self.lib = ContentLibrary(self.temp / "library")
        self.lib.scan()

    def test_first_scan_creates_user_directories_with_builtin_choices(self):
        with patch.dict(os.environ, {"XDG_DATA_HOME": str(self.temp), "LOCALAPPDATA": str(self.temp)}):
            lib = ContentLibrary()
            cars, tracks = lib.scan()
        self.assertEqual(lib.root, self.temp / ("Driving Lab" if os.name == "nt" else "driving-lab"))
        self.assertTrue(lib.cars_dir.is_dir() and lib.tracks_dir.is_dir())
        self.assertEqual([car.key for car in cars], [""])
        self.assertEqual([track.key for track in tracks], [""])

    def test_car_packages_and_duplicate_labels(self):
        standalone = self.lib.cars_dir / "赛车.KN5"
        standalone.touch()
        car = self.lib.cars_dir / "club"
        (car / "data").mkdir(parents=True)
        (car / "ui").mkdir()
        (car / "ui/ui_car.json").write_text('{"name": "赛车"}')
        (car / "texture").mkdir()
        (car / "vehicle.json").write_text("{}")
        (car / "club.kn5").touch()
        (car / "body.KN5").touch()
        (car / "data/lods.ini").write_text("[LOD_0]\nFILE=body.kn5 ; primary\n")
        cars, _ = self.lib.scan()
        entries = {c.key: c for c in cars}
        self.assertEqual(entries["赛车.KN5"].mesh, standalone)
        self.assertEqual(entries["club"].mesh, car / "body.KN5")
        self.assertEqual(entries["club"].textures, car / "texture")
        self.assertEqual(entries["club"].vehicle_config, car / "vehicle.json")
        self.assertNotEqual(entries["club"].label, entries["赛车.KN5"].label)
        self.assertEqual(self.lib.issues, [])

    def test_invalid_or_ambiguous_folders_are_reported_until_fixed(self):
        car = self.lib.cars_dir / "ambiguous"
        (car / "data").mkdir(parents=True)
        (car / "one.kn5").touch()
        (car / "two.kn5").touch()
        track = self.lib.tracks_dir / "incomplete"
        track.mkdir()
        cars, tracks = self.lib.scan()
        self.assertEqual(len(cars), 1)
        self.assertEqual(len(tracks), 1)
        self.assertTrue(any("cars/ambiguous" in e for e in self.lib.issues))
        self.assertTrue(any("tracks/incomplete" in e for e in self.lib.issues))

        lods = car / "data/lods.ini"
        lods.write_text("[LOD_0]\nFILE=missing.kn5\n")
        cars, _ = self.lib.scan()
        self.assertEqual(len(cars), 1)
        self.assertTrue(any("missing.kn5" in e for e in self.lib.issues))
        lods.write_text("[LOD_0]\nFILE=two.kn5\n")
        cars, _ = self.lib.scan()
        self.assertEqual(cars[1].mesh, car / "two.kn5")
        self.assertEqual(len(self.lib.issues), 1)

    def test_linked_track_and_car_use_source_folder_for_model_lookup(self):
        source = self.temp / "course"
        (source / "ai").mkdir(parents=True)
        (source / "ai/fast_lane.ai").touch()
        (source / "target.kn5").touch()
        (source / "course.KN5").touch()
        link = self.lib.tracks_dir / "一号场地"
        link.symlink_to(source, target_is_directory=True)
        (self.lib.cars_dir / "showcase").symlink_to(source, target_is_directory=True)
        cars, tracks = self.lib.scan()
        self.assertEqual(cars[1].mesh, source / "course.KN5")
        self.assertEqual(tracks[1].track_dir, link)
        self.assertEqual(base_kn5(tracks[1].track_dir), source / "course.KN5")
        self.assertEqual(self.lib.issues, [])

    def test_selected_track_loads_geometry_metadata_and_v7_spline(self):
        track_dir = self.lib.tracks_dir / "triangle"
        (track_dir / "ai").mkdir(parents=True)
        # Minimal v5 scene with a single identity transform at the starting grid.
        node = b"AC_START_0"
        header = b"sc6969" + struct.pack("<5I", 5, 0, 0, 1, len(node))
        matrix = struct.pack("<16f", 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1)
        model = track_dir / "base.KN5"
        model.write_bytes(header + node + struct.pack("<IB", 0, 1) + matrix)
        ai = track_dir / "ai/fast_lane.ai"
        points = [(0, 0), (10, 0), (10, 10)]
        coords = b"".join(struct.pack("<4fi", x, 0, z, 0, i) for i, (x, z) in enumerate(points))
        ai.write_bytes(struct.pack("<4i", 7, 3, 0, 0) + coords + struct.pack("<i", 3) + bytes(72 * 3))

        _, tracks = self.lib.scan()
        loaded = Track(tracks[1].track_dir, geometry=True)
        self.assertEqual(loaded.model_path, model)
        self.assertEqual(loaded.center, points)
        ai.write_bytes(b"")
        with self.assertRaisesRegex(ValueError, "fast_lane.ai"):
            Track(tracks[1].track_dir)


if __name__ == "__main__":
    unittest.main()
