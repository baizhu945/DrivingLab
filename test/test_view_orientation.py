"""Check the world-to-screen transforms with asymmetric landmarks, without a display."""

import ctypes
import math
import struct
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, call

import numpy as np

from driving_lab.content.kn5 import SurfaceMaterial, cockpit_glazing, load_kn5, moving_part
from driving_lab.graphics.scene_lighting import sunlight, shadow_projection
from driving_lab.graphics.scene_target import SceneTarget
from driving_lab.graphics.native_view import View, cockpit_pose, cockpit_fov, Geometry


class SceneResolutionTests(unittest.TestCase):
    def test_native_size_on_drivers_without_framebuffer_blit(self):
        sdl = Mock()
        sdl.GL_GetProcAddress.return_value = None
        for scale in (75, 100):
            target = SceneTarget(sdl, scale)
            self.assertEqual(target.begin(2560, 1440), (2560, 1440))
            gl = Mock()
            target.present(gl, 2560, 1440)
            gl.Viewport.assert_not_called()
            target.close()

    def test_scale_resize_and_restore_native_viewport_for_hud(self):
        target = SceneTarget(None, 100)
        target.scale = 75
        target.fbo.value = 1
        gl = Mock()
        for name in ("BindFramebuffer", "BindRenderbuffer", "RenderbufferStorage",
                     "FramebufferRenderbuffer", "CheckFramebufferStatus", "BlitFramebuffer"):
            setattr(target, name, Mock())
        target.CheckFramebufferStatus.return_value = 0x8CD5
        self.assertEqual(target.begin(2560, 1440), (1920, 1080))
        target.present(gl, 2560, 1440)
        target.BlitFramebuffer.assert_called_once_with(0, 0, 1920, 1080, 0, 0, 2560, 1440, 0x4000, 0x2601)
        gl.Viewport.assert_called_once_with(0, 0, 2560, 1440)
        target.begin(2560, 1440)
        self.assertEqual(target.RenderbufferStorage.call_count, 2)
        target.CheckFramebufferStatus.return_value = 0
        self.assertEqual(target.begin(1280, 720), (1280, 720))
        target.BindFramebuffer.assert_called_with(0x8D40, 0)
        target.present(gl, 1280, 720)
        self.assertEqual(target.BlitFramebuffer.call_count, 1)


class PartAnimationTests(unittest.TestCase):
    def test_invisible_physics_mesh_read_in_headless_mode(self):
        def string(value):
            data = value.encode()
            return struct.pack("<I", len(data)) + data
        transform = np.eye(4, dtype="<f4")
        transform[3, :3] = [7, 8, 9]
        root = struct.pack("<I", 1) + string("frame") + struct.pack("<IB", 2, 1) + transform.tobytes()
        movable = struct.pack("<I", 1) + string("AC_POBJECT_000") + struct.pack("<IB", 1, 1) + transform.tobytes()
        positions = np.zeros((3, 11), dtype="<f4")
        positions[:, :3] = [[0, 0, 0], [0, 0, 1], [1, 0, 0]]
        mesh = (struct.pack("<I", 2) + string("1ROAD") + struct.pack("<IBBBBI", 0, 1, 0, 0, 0, 3)
                + positions.tobytes() + struct.pack("<I3H", 3, 0, 1, 2) + bytes(33))
        with TemporaryDirectory() as folder:
            path = Path(folder) / "course.kn5"
            # A numbered child of a movable object is not part of the fixed track.
            path.write_bytes(b"sc6969" + struct.pack("<III", 5, 0, 0) + root + mesh + movable + mesh)
            for render in (True, False):
                physics = []
                visible, _, _ = load_kn5(path, geometry=render, physics_meshes=physics)
                self.assertEqual(visible, [])
                (name, vertices, faces), = physics
                self.assertEqual(name, "1ROAD")
                np.testing.assert_array_equal(vertices, positions[:, :3] + [7, 8, 9])
                np.testing.assert_array_equal(faces, [[0, 1, 2]])
            path = Path(folder) / "collider.kn5"
            path.write_bytes(b"sc6969" + struct.pack("<III", 5, 0, 0) + mesh.replace(b"1ROAD", b"Shell"))
            physics = []
            load_kn5(path, geometry=False, physics_meshes=physics, car_collider=True)
            self.assertEqual([part[0] for part in physics], ["Shell"])

    def test_visible_marker_proxies_and_children_do_not_cover_the_start(self):
        def string(s):
            return struct.pack("<I", len(s))+s.encode()
        def node(name, children):
            return (struct.pack("<I", 1) + string(name) + struct.pack("<IB", len(children), 1)
                    + np.eye(4, dtype="<f4").tobytes() + b"".join(children))
        def mesh(name):
            stream = np.zeros((3, 11), dtype="<f4")
            stream[:, :3] = ((0, 0, 0), (0, 1, 0), (1, 0, 0))
            stream[:, 4] = 1.
            return (struct.pack("<I", 2) + string(name) + struct.pack("<IBBBBI", 0, 1, 1, 1, 0, 3)
                    + stream.tobytes() + struct.pack("<I3H", 3, 0, 1, 2) + bytes(32) + b"\1")
        material = string("paint") + string("ksPerPixel") + bytes(14)
        with TemporaryDirectory() as folder:
            path = Path(folder) / "grid.kn5"
            path.write_bytes(b"sc6969"+struct.pack("<III", 5, 0, 1)+material
                             +node("scene", [node("AC_START_0", [mesh("yellow cube")]),
                                             mesh("AC_TIME_0_L"), mesh("AC_PIT_7_SIGN")]))
            meshes, nodes, info = load_kn5(path, textured=True)
        self.assertIn("AC_START_0", nodes)
        self.assertEqual((len(meshes), info["triangles"]), (1, 1))
        np.testing.assert_allclose(meshes[0][9], [[0., 1., 0.]]*3)

    def test_animated_and_body_meshes_keep_separate_draw_transforms(self):
        transform = np.eye(4)
        transform[3, :3] = [1., 2., 3.]
        wheel = moving_part("WHEEL_LF", transform, None)
        self.assertIs(moving_part("spokes", np.eye(4), wheel), wheel)
        self.assertIs(moving_part("HUB_LF", np.eye(4), wheel), wheel)
        upright = moving_part("SUSP_RF", transform, None)
        disc = moving_part("DISC_RF", transform, upright)
        self.assertEqual(disc.kind, "wheel")
        transform[2, :3] = [0., -.6, .8]
        handwheel = moving_part("STEER_HR", transform, None)
        self.assertIsNone(moving_part("chassis", transform, None))

        gl = Mock()
        model = Geometry.__new__(Geometry)
        model.track_batches = None
        model.gl, model.ids = gl, (1, 2, 3, 4)
        model.groups = [(0, False, None, False, part, SurfaceMaterial(), True, 0, 3, offset * 12)
                        for offset, part in enumerate((None, wheel, upright, handwheel))]
        state = SimpleNamespace(steering_angle_deg=-40., wheel_steer_rad=(.10, .08, 0., 0.),
                                wheel_rotation_rad=(2., 3., 4., 5.))
        model.draw(cockpit=True, state=state)
        self.assertEqual(gl.DrawElements.call_count, 4)
        self.assertEqual(gl.PushMatrix.call_count, 3)
        self.assertEqual(gl.PopMatrix.call_count, 3)
        self.assertEqual(gl.Rotatef.call_args_list, [
            call(math.degrees(.10), 0, 1, 0), call(math.degrees(2.), 1., 0., 0.),
            call(math.degrees(.08), 0, 1, 0), call(40., 0., -.6, .8)])
        self.assertEqual(gl.Translatef.call_args_list, [call(1., 2., 3.), call(-1., -2., -3.)] * 3)


class ViewOrientationTests(unittest.TestCase):
    def setUp(self):
        self.view = View.__new__(View)
        self.view.gl = Mock()
        self.view.gl.LoadMatrixf.side_effect = self.capture_matrix
        self.view.car = SimpleNamespace(length=4.0, min_y=-0.2)
        self.view.cockpit_eye, self.view.cockpit_pitch = (0, 1.0, 0.2), .06
        self.view.cockpit_fov = 56.
        self.view.sim = SimpleNamespace(track=SimpleNamespace(height_at=lambda x, z: 3.0))
        self.pose = SimpleNamespace(x=31.0, z=-17.0, heading=math.radians(57))

    def capture_matrix(self, address):
        # glLoadMatrixf consumes 16 column-major floats before returning.
        values = (ctypes.c_float * 16).from_address(address)
        self.matrix = np.array(values).reshape(4, 4).T

    def test_driving_cameras_keep_left_landmarks_left_and_verticals_upright(self):
        h = self.pose.heading
        forward = np.array([math.sin(h), 0, math.cos(h), 0])
        left = np.array([math.cos(h), 0, -math.sin(h), 0])
        ahead = np.array([self.pose.x, 3, self.pose.z, 1]) + 18 * forward
        for camera in ("nose", "chase", "cockpit"):
            with self.subTest(camera=camera):
                self.view.projection(800, 600, camera, self.pose)
                self.assertAlmostEqual(np.linalg.det(self.matrix[:3, :3]), 1, places=5)
                center = self.matrix @ ahead
                self.assertLess(center[2], 0)
                self.assertAlmostEqual(center[0], 0, places=5)
                self.assertLess((self.matrix @ (ahead + left))[0], center[0])
                self.assertGreater((self.matrix @ (ahead - left))[0], center[0])
                higher = self.matrix @ (ahead + [0, 1, 0, 0])
                self.assertGreater(higher[1] / -higher[2], center[1] / -center[2])

    def test_seat_position_rotates_with_car_and_uses_model_ground_offset(self):
        with TemporaryDirectory() as folder:
            mesh = Path(folder) / "car.kn5"
            (mesh.parent / "data").mkdir()
            ini = mesh.parent / "data/car.ini"
            ini.write_text("[GRAPHICS]\nDRIVEREYES=0.31,0.85,-0.3\nON_BOARD_PITCH_ANGLE=-4\n")
            self.view.cockpit_eye, self.view.cockpit_pitch = cockpit_pose(mesh, [])
            self.view.projection(800, 600, "cockpit", self.pose)
        heading = self.pose.heading
        actual_eye = np.linalg.inv(self.matrix) @ [0, 0, 0, 1]
        expected = [self.pose.x + .31 * math.cos(heading) - .3 * math.sin(heading),
                    3 + .015 + .2 + .85,
                    self.pose.z - .31 * math.sin(heading) - .3 * math.cos(heading), 1]
        np.testing.assert_allclose(actual_eye, expected, atol=2e-6)
        self.assertAlmostEqual(self.matrix[2, 1], math.sin(math.radians(4)), places=6)
        self.assertEqual(self.view.gl.Frustum.call_args.args[-2], .03)

    def test_banked_road_contacts_and_seat_share_one_tangent_plane(self):
        _, _, flat = self.view.projection(800, 600, "cockpit", self.pose)
        seat_view = self.matrix @ flat
        self.pose.road_gradient = grade, crossfall = .16, -.12
        _, ground, banked = self.view.projection(800, 600, "cockpit", self.pose)
        np.testing.assert_allclose(self.matrix @ banked, seat_view, atol=3e-6)
        self.assertAlmostEqual(np.linalg.det(banked[:3, :3]), 1.)
        sn, cs = math.sin(self.pose.heading), math.cos(self.pose.heading)
        for left in (-.8, .8):
            for ahead in (-1.3, 1.3):
                x, y, z, _ = banked @ [left, self.view.car.min_y, ahead, 1]
                dx, dz = x - self.pose.x, z - self.pose.z
                surface = ground + grade*(dx*sn + dz*cs) + crossfall*(dx*cs - dz*sn)
                self.assertAlmostEqual((y - surface) / math.sqrt(1 + grade**2 + crossfall**2), .015)
        self.view.projection(800, 600, "chase", self.pose)
        self.assertAlmostEqual(self.matrix[0, 1], 0.)  # Chase horizon stays level in bank.

    def test_wheel_mesh_compression_moves_hub_and_keeps_spin_pivot(self):
        from driving_lab.graphics.native_view import pose_part
        wheel = moving_part("WHEEL_LF", np.eye(4), None)
        state = SimpleNamespace(wheel_suspension_travel_m=(.035,0,0,0), wheel_steer_rad=(0,)*4,
                                wheel_rotation_rad=(1.,0,0,0))
        gl = Mock()
        pose_part(gl, wheel, state)
        self.assertEqual(gl.Translatef.call_args_list, [call(0.,.035,0.),call(0.,0.,0.)])
        self.assertAlmostEqual(gl.Rotatef.call_args.args[0], math.degrees(1.))

    def test_cockpit_uses_the_sprung_chassis_pose_over_a_kerb(self):
        from driving_lab.main import body_rotation
        rotation = body_rotation(self.pose.heading, .045, -.08)
        self.pose.suspension_active = True
        self.pose.body_height_m = 5.2
        self.pose.chassis_axes = rotation.T
        self.pose.road_gradient = (.8, -.7)
        self.view.model_mount = np.eye(4)
        self.view.model_mount[:3, 3] = (0, -.28, .14)
        _, _, body = self.view.projection(800, 600, "cockpit", self.pose)
        expected = rotation @ self.view.model_mount[:3,3] + [self.pose.x, 5.2, self.pose.z]
        np.testing.assert_allclose(body[:3, 3], expected)
        np.testing.assert_allclose(body[:3, :3], rotation)
        # A new wheel contact alone cannot snap the shell or driver's eye to a different incline.
        self.pose.road_gradient = (-.8, .7)
        _, _, next_body = self.view.projection(800, 600, "cockpit", self.pose)
        np.testing.assert_array_equal(next_body, body)

    def test_cockpit_field_of_view_uses_library_then_linked_settings(self):
        with TemporaryDirectory() as folder:
            root, profile = Path(folder) / "local", Path(folder) / "profile"
            root.mkdir()
            profile.mkdir()
            (profile / "controls.ini").touch()
            (root / "ac-controls.ini").symlink_to(profile / "controls.ini")
            (profile / "camera_onboard.ini").write_text("[MODE]\nFOV=74")
            self.assertEqual(cockpit_fov(root), 74)
            ini = root / "camera_onboard.ini"
            ini.write_text("[MODE]\nFOV=48")
            self.assertEqual(cockpit_fov(root), 48)
            ini.write_text("[MODE]\nFOV=nan")
            self.assertEqual(cockpit_fov(root), 56)
        self.view.cockpit_fov = 74
        self.view.projection(800, 600, "cockpit", self.pose)
        top, near = self.view.gl.Frustum.call_args.args[3:5]
        self.assertAlmostEqual(top/near, math.tan(math.radians(37)))

    def test_shadow_depth_and_solar_path_at_horizon_and_zenith(self):
        center = np.array([3., 1., -2.])
        for direction in ((1., 0., 0.), (0., 1., 0.), (0., -1., 0.)):
            conditions = SimpleNamespace(sun_direction=direction)
            sun = sunlight(conditions, None)
            proj = shadow_projection(center, sun, 100)
            np.testing.assert_allclose(proj @ [*center, 1], [0., 0., 0., 1.], atol=1e-8)
            self.assertLess((proj @ [*(center + sun), 1])[2], 0.)
        night = sunlight(SimpleNamespace(sun_direction=None, sun_angle_deg=180), None)
        self.assertLess(night[1], 0.)
        self.assertAlmostEqual(np.linalg.norm(night), 1.)

    def test_packed_car_or_invalid_eyes_use_mesh_bounds(self):
        vertices = np.array([[-1, -.2, -2], [1, 1.3, 2]])
        with TemporaryDirectory() as folder:
            mesh = Path(folder) / "body.kn5"
            (mesh.parent / "data").mkdir()
            ini = mesh.parent / "data/car.ini"
            for data in (None, "DRIVEREYES=nan,1,2\nON_BOARD_PITCH_ANGLE=inf"):
                if data is not None:
                    ini.write_text("[GRAPHICS]\n" + data)
                eye, pitch = cockpit_pose(mesh, [(vertices,)])
                np.testing.assert_allclose(eye, [0, 1, 0])
                self.assertEqual(pitch, 0)
        self.assertTrue(cockpit_glazing("ksPerPixel", "FRONT_GLASS", True))
        self.assertTrue(cockpit_glazing("ksWindscreen", "front", False))
        self.assertFalse(cockpit_glazing("ksPerPixel", "GLASS_FRAME", False))
        self.assertFalse(cockpit_glazing("ksPerPixel", "dashboard", True))

    def test_overhead_and_minimap_share_a_centered_z_up_view(self):
        x, z = self.pose.x, self.pose.z
        self.view.extent = (np.array([x-5, z-8]), np.array([x+5, z+8]))
        self.view.map_mid = np.array([x, z])
        self.view.map_scale = 3.0
        self.view.projection(800, 600, "map", self.pose)
        np.testing.assert_allclose((self.matrix @ [x, 3, z, 1])[:3], [0, 0, 0])
        # At heading zero a landmark two metres left and five ahead is up-left.
        point = self.matrix @ [x+2, 3, z+5, 1]
        np.testing.assert_allclose(point[:2], [-2, 5])
        origin = self.view.map_point(x, z)
        pixel = self.view.map_point(x+2, z+5)
        np.testing.assert_allclose(np.subtract(pixel, origin), [-6, -15])




class RenderBatchTests(unittest.TestCase):
    def test_cockpit_cull_keeps_triangles_straddling_the_frustum(self):
        from driving_lab.graphics.native_view import cockpit_faces, cockpit_outcodes
        vertices = np.array([[0., 0., -1.], [0., 0., 1.], [1., 2., 1.],
                             [-1., 2., 1.], [0., -2., 1.], [0., 3., 1.]])
        faces = np.array([[0, 1, 2], [2, 3, 4], [2, 3, 5]])
        codes = cockpit_outcodes(vertices, (0., 0., 0.), 0., 60.)
        np.testing.assert_array_equal(cockpit_faces(codes, faces), faces[:2])

    def test_caster_indices_keep_small_isolated_parts_and_original_mesh(self):
        from driving_lab.graphics.native_view import shadow_vertices, shadow_faces
        vertices = np.array([[0., 0., 0.], [.001, 0., 0.], [0., 0., 1.], [0., 1., 0.]])
        faces = np.array([[0, 1, 2], [1, 2, 3]], dtype=np.uint32)
        remap = shadow_vertices(vertices)
        np.testing.assert_array_equal(shadow_faces(remap, faces), [[0, 2, 3]])
        np.testing.assert_array_equal(shadow_faces(remap, faces[:1]), [[0, 1, 2]])
        np.testing.assert_array_equal(faces, [[0, 1, 2], [1, 2, 3]])

    def test_multidraw_culls_per_range_and_keeps_eight_byte_element_offsets(self):
        from driving_lab.graphics.native_view import TrackBatches
        props = SurfaceMaterial()
        # First range always visible, second behind camera, third forward.
        groups = [(1, False, key, False, None, props, True, False, n, off)
                  for key, n, off in ((None, 3, 0), ((0,-4), 6, 12), ((0,1), 9, 36))]
        batches = TrackBatches(groups)
        rendered = []
        def submit(mode, counts, kind, offsets, entries):
            lengths = ctypes.cast(counts, ctypes.POINTER(ctypes.c_int))[:entries]
            positions = ctypes.cast(offsets, ctypes.POINTER(ctypes.c_size_t))[:entries]
            rendered.append((lengths, positions))
        geometry = Mock()
        geometry.gl.MultiDrawElements.side_effect = submit
        batches.draw(geometry, (0, 0, 0, 1, 1), None, None)
        self.assertEqual(rendered, [([3, 9], [0, 36])])
        geometry.set_material.assert_called_once_with(1, False, props, False, None)

    def test_static_shadow_reused_but_dynamic_casters_draw_every_frame(self):
        from driving_lab.graphics.scene_lighting import Daylight
        daylight = Daylight.__new__(Daylight)
        daylight.gl = Mock()
        daylight.BindFramebuffer = Mock()
        daylight.resolution = 1024
        daylight.static_fbo, daylight.fbo, daylight.depth = map(ctypes.c_uint, [7, 8, 9])
        daylight.shadow_center = None
        track, car, driver = Mock(),Mock(),Mock()
        state = SimpleNamespace(x=0.,z=0.)
        sun = np.array((.1,.8,.5))
        for x in (0., 4., 12.):
            state.x = x
            daylight.shadows(track, car, driver, state, np.eye(4), 0., sun)
        self.assertEqual(track.draw.call_count, 2)
        self.assertEqual(car.draw.call_count, 3)
        self.assertEqual(driver.draw.call_count, 3)
        self.assertEqual(daylight.gl.CopyTexSubImage2D.call_count, 3)


class FrameStepTests(unittest.TestCase):
    def test_older_context_retries_without_leaking_the_first_window(self):
        from driving_lab.ui.native_ui import driving_context
        sdl = Mock()
        sdl.CreateWindow.side_effect = [10, 11]
        sdl.GL_CreateContext.side_effect = [None, 12]
        self.assertEqual(driving_context(sdl, b"Driving Lab", 640, 480, 0), (11, 12))
        sdl.DestroyWindow.assert_called_once_with(10)
        self.assertEqual([c.args for c in sdl.GL_SetAttribute.call_args_list][-4:],
                         [(17, 3), (18, 0), (17, 2), (18, 1)])

    def test_healthy_fifty_ms_frame_consumes_six_fixed_ticks(self):
        from unittest.mock import patch
        from driving_lab.ui.native_ui import FrameSteps
        scheduler = FrameSteps(1/120, 60)
        with patch("driving_lab.ui.native_ui.time.monotonic", return_value=1.):
            self.assertEqual(sum(1 for _ in scheduler.due(.05)), 6)
            self.assertAlmostEqual(scheduler.pending, 0.)

    def test_slow_ticks_return_to_events_and_cap_accumulated_wall_time(self):
        from unittest.mock import patch
        from driving_lab.ui.native_ui import FrameSteps
        scheduler = FrameSteps(.01, 60)
        clock = [1.]
        with patch("driving_lab.ui.native_ui.time.monotonic", side_effect=lambda: clock[0]):
            for _ in range(8):
                ticks = 0
                for _ in scheduler.due(.25):
                    clock[0] += .04
                    ticks += 1
                self.assertEqual(ticks, 1)
                self.assertAlmostEqual(scheduler.pending, .24)


if __name__ == "__main__":
    unittest.main()
