from pathlib import Path
import struct
import tempfile
import unittest

import numpy as np

from driving_lab.graphics.driver_rig import DriverRig, base_pose, clip, model_path


class DriverRigTests(unittest.TestCase):
    def test_gpu_stream_covers_unweighted_and_multiply_bound_vertices(self):
        rig = DriverRig(offset=(2., -.5, .1))
        joint = np.eye(4)
        joint[:3, :3] = np.diag([2., .5, -1.])
        joint[3, 1] = .75
        rig.nodes["arm"] = (None, joint)
        stream = np.zeros((3, 19), dtype=np.float32)
        stream[:, :6] = [[1., 2., 3., 0., 1., 0.], [2., -1., 4., 1., 0., 0.], [0., 0., 1., 0., 0., 1.]]
        stream[0, 11:15], stream[0, 15:] = [.1, .2, .3, .4], [0, 1, 1, 0]
        stream[1, 11], stream[1, 15] = 1., 1
        rig.bind(None, [(None, np.eye(4)), ("arm", np.eye(4))], stream)
        rig.bind(None, [], stream[:1])
        vertices = rig.vertex_stream()
        transforms, normals = rig.palette(-37.)
        xyz = np.zeros((4, 3))
        directions = np.zeros_like(xyz)
        for i, v in enumerate(vertices):
            for index, weight in zip(v[6:10].astype(int), v[10:]):
                xyz[i] += weight * (v[:3] @ transforms[index,:3,:3] + transforms[index,3,:3])
                directions[i] += weight * (v[3:6] @ normals[index])
        expected = rig.pose(-37.)
        np.testing.assert_allclose(xyz, expected[0], atol=2e-6)
        np.testing.assert_allclose(directions, expected[1], atol=2e-6)

    def test_bind_pose_and_two_weight_animation(self):
        rig = DriverRig(offset=(2., 0., 0.), lock=90.)
        identity = np.eye(4)
        rig.nodes["root"] = (None, identity)
        rig.nodes["wrist"] = ("root", identity)
        rig.rest["wrist"] = identity.copy()
        rig.rest["wrist"][3, 1] = 4.
        stream = np.zeros((1, 19), dtype=np.float32)
        stream[0, 4] = 1.
        stream[0, 11:15] = [.25, .75, 0., 0.]
        stream[0, 15:] = [0, 1, -1, -1]
        rig.bind("root", [("root", identity), ("wrist", identity)], stream)
        xyz, normal = rig.pose(0.)
        np.testing.assert_allclose(xyz, [[2., 3., 0.]])
        np.testing.assert_allclose(normal, [[0., 1., 0.]])
        frames = np.tile(identity, (3, 1, 1))
        frames[:, 3, 1] = [0., 4., 8.]
        rig.animation["wrist"] = frames
        np.testing.assert_allclose(rig.pose(-110.)[0], [[2., 0., 0.]])
        np.testing.assert_allclose(rig.pose(110.)[0], [[2., 6., 0.]])
        stream[0, 15] = -1.
        with self.assertRaises(ValueError):
            rig.bind("root", [("wrist", identity)], stream)

    def test_external_files_and_both_clip_versions(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            path = root / "steer.ksanim"
            name = struct.pack("<I", 4) + b"hand"
            matrix = np.eye(4, dtype="<f4")
            matrix[3, :3] = (1, 2, 3)
            path.write_bytes(struct.pack("<II", 1, 1) + name + struct.pack("<I", 1) + matrix.tobytes())
            np.testing.assert_allclose(clip(path)["hand"][0], matrix)
            keys = struct.pack("<10f", 0, 0, 0, 1, 1, 2, 3, 1, 1, 1)
            path.write_bytes(struct.pack("<II", 2, 1) + name + struct.pack("<I", 1) + keys)
            np.testing.assert_allclose(clip(path)["hand"][0], matrix)
            path.write_bytes(name + matrix.tobytes() + struct.pack("<I", 0))
            np.testing.assert_allclose(base_pose(path)["hand"], matrix)
            path.write_bytes(b"truncated")
            with self.assertRaises(ValueError):
                clip(path)
            car = root / "cars" / "prototype"
            car.mkdir(parents=True)
            self.assertIsNone(model_path(root, car, "driver_a"))
            self.assertIsNone(model_path(root, car, "../external"))
            (root / "driver").mkdir()
            installed = root / "driver/DRIVER_A.kn5"
            installed.touch()
            self.assertEqual(model_path(root, car, "driver_a"), installed)
