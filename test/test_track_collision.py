"""Static wall geometry: source tags, surface clearances and spatial queries."""

import struct
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

from driving_lab.tracks.track import Track
from driving_lab.tracks.track_collision import TrackObstacles


def panel(name, x, z0, z1, y0, y1, reverse=False):
    vertices = np.array(
        [[x, y0, z0], [x, y0, z1], [x, y1, z1], [x, y1, z0]], dtype=np.float32
    )
    faces = np.array([[0, 1, 2], [0, 2, 3]], dtype=np.int32)
    return name, vertices, faces[:, ::-1] if reverse else faces


class TrackCollisionTest(unittest.TestCase):
    def test_double_sided_and_spatial_gaps(self):
        a = panel("1WALL", 0, -6, -2, 0, 2, True)
        b = panel("2wall_guard", 0, 2, 6, 0, 2)
        bridge = panel("1WALL_deck", 0, -6, 6, 5, 7)
        obstacles = TrackObstacles((a, b, bridge))
        self.assertEqual(len(obstacles), 6)
        np.testing.assert_array_equal(
            obstacles.candidates(-0.1, -4, 0.1, -3, 0.1, 1.9), a[1][a[2]]
        )
        self.assertFalse(len(obstacles.candidates(-1, -1, 1, 1, 0.1, 2)))
        self.assertFalse(len(obstacles.candidates(2, 2.1, 3, 6, 0, 3)))
        np.testing.assert_array_equal(
            obstacles.candidates(-0.1, -1, 0.1, 1, 5.1, 6.2), bridge[1][bridge[2]]
        )

    def test_curbs_flat_geometry_and_artwork_are_not_walls(self):
        decorative = panel("WALL_graphic", 2, 0, 9, 0, 2)
        paint = (
            "1PAINT",
            np.array([[0.0, 0.0, 0.0], [0.0, 0.0, 2.0], [2.0, 0.0, 3.0]]),
            np.array([[0, 1, 2]]),
        )
        curb = panel("1KERB", 1, 0, 5, 0, 0.08)
        explicit_low_rail = panel("01WALL_rail", 3, 0, 5, 0, 0.14)
        fine_rail_face = panel("1GUARDRAIL", 5, 0, 5, .24, .30)
        steep_physical_step = panel("1CONCRETE", 4, 0, 5, 0, 0.75)
        obstacles = TrackObstacles(
            [decorative, paint, curb, explicit_low_rail, steep_physical_step, fine_rail_face]
        )
        self.assertEqual(len(obstacles), 6)
        self.assertFalse(TrackObstacles([paint, curb]))
        self.assertFalse(len(obstacles.candidates(-2, -2, 2, 5, -1, 5)))

    def test_grid_queries_match_brute_force_for_long_faces(self):
        meshes = [
            panel(f"{i}WALL", i - 5.0, -3.0, r, 0, 2, reverse=i % 2)
            for i, r in enumerate((8, 32, 400, 16000, 2, 7, 120))
        ]
        obstacle = TrackObstacles(meshes)
        for x, z, span in (
            (-7, -5, 5),
            (-4, 100, 10),
            (-3, 13000, 3),
            (-1, -4, 10),
            (99.0, 1.0, 5),
        ):
            found = obstacle.candidates(x, z, x + span, z + span, 0.1, 1.9)
            expected = [
                face
                for _, vertices, faces in meshes
                for face in vertices[faces]
                if face[:, 0].min() <= x + span
                and face[:, 0].max() >= x
                and face[:, 2].min() <= z + span
                and face[:, 2].max() >= z
            ]
            self.assertCountEqual(
                [t.tobytes() for t in found],
                [t.astype(np.float64).tobytes() for t in expected],
            )

    def test_loaded_scene_indexes_transformed_wall_without_surface_definitions(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "edge.kn5").touch()
            (root / "models.ini").write_text(
                "[MODEL_0]\nFILE=edge.kn5\nPOSITION=9,1,4\nROTATION=90,0,0"
            )
            (root / "ai").mkdir()
            coords = b"".join(
                struct.pack("<4fi", x, 0, z, 0, i)
                for i, (x, z) in enumerate(((0, 0), (2, 0), (1, 2)))
            )
            (root / "ai/fast_lane.ai").write_bytes(
                struct.pack("<4i", 7, 3, 0, 0)
                + coords
                + struct.pack("<i", 3)
                + bytes(216)
            )

            def read_mesh(path, geometry, **options):
                options["physics_meshes"].append(panel("1WALL", 0, 0, 2, 0, 2))
                return (
                    [],
                    {"AC_START_0": np.eye(4)},
                    {"static": 1, "skinned": 0, "triangles": 0},
                )

            with patch("driving_lab.tracks.track.load_kn5", side_effect=read_mesh):
                for graphics in (False, True):
                    track = Track(root, geometry=graphics)
                    hit = track.obstacles.candidates(9.5, 3.9, 10.5, 4.1, 1.1, 2.5)
                    self.assertEqual(len(hit), 2)
                    np.testing.assert_allclose(hit[:, :, 2], 4)
                    self.assertFalse(
                        len(track.obstacles.candidates(-1, -1, 1, 2, 0, 1))
                    )
