"""Verify routing of simulation signals and native playback lifecycle without a sound card."""
import threading
from tempfile import TemporaryDirectory
import queue
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from driving_lab.audio.driving_audio import DrivingAudio, audio_parameters, playback_settings


def session():
    state = SimpleNamespace(speed_kmh=30., wheel_angular_speed_rad_s=(10., 10., 20., 20.),
                            wheel_normalized_slip=(.1,)*4, wheel_load_n=(500.,)*4,
                            throttle_pct=30., brake_pct=20., gear=1, transmission_gear=2,
                            engine_rpm=3200.)
    car = SimpleNamespace(engine_disconnected=False, wheel_torques=(-2.,)*4)
    vehicle = SimpleNamespace(radii=(.3,)*4, parameters=SimpleNamespace(drive_front_fraction=0.))
    return SimpleNamespace(state=state, car_script=car, vehicle=vehicle, car_dir=Path("example"), dt=.01)


class DrivingAudioTests(unittest.TestCase):
    def test_engine_and_wheel_parameters_use_different_units(self):
        sim = session()
        inputs = audio_parameters(sim)
        self.assertEqual(inputs["rpms"], 3200.)
        self.assertEqual(inputs["gear"], 2)
        self.assertAlmostEqual(inputs["drivetrain_speed"], 21.6)
        self.assertEqual(inputs["throttle"], .3)
        self.assertEqual(inputs["rec brake"], .2)
        del sim.state.engine_rpm
        sim.car_script.engine_disconnected = True
        inputs = audio_parameters(sim)
        self.assertAlmostEqual(inputs["rpms"], 20 * 60 / (2*np.pi))
        self.assertEqual(inputs["electric"], 1.)

    def test_muted_or_no_assets_skip_the_device(self):
        sim = session()
        with patch("driving_lab.audio.driving_audio.AudioDevice") as device, patch("driving_lab.audio.driving_audio.load_bank") as load:
            muted = DrivingAudio(sim, None, 0, "chase")
            muted.tick(sim, {}, "chase")
            muted.close()
            sim.car_dir = None
            empty = DrivingAudio(sim, None, 70, "cockpit")
            empty.close()
            load.assert_not_called()
            device.assert_not_called()

    def test_queue_pause_reset_resume_and_teardown(self):
        received, cleared, restarted = threading.Event(), threading.Event(), threading.Event()
        with patch("driving_lab.audio.driving_audio.AudioDevice") as device_type, patch("driving_lab.audio.driving_audio.CarMedia"), \
             patch("driving_lab.audio.driving_audio.CarMixer") as mixer_type, patch("driving_lab.audio.driving_audio.load_bank"), \
             patch("driving_lab.audio.driving_audio.load_common_bank"):
            dev, mixer = device_type.return_value, mixer_type.return_value
            dev.GetQueuedAudioSize.side_effect = lambda _: 65536 if received.is_set() else 0
            blocks = []
            def receive(block):
                blocks.append(block)
                received.set()
            dev.put.side_effect = receive
            dev.ClearQueuedAudio.side_effect = lambda _: cleared.set()
            mixer.render.side_effect = lambda n, p, inside: np.full((n,2), .25 if inside else .5,np.float32)
            mixer.reset.side_effect = lambda: restarted.set()
            sim = session()
            audio = DrivingAudio(sim, None, 50, "chase")
            try:
                self.assertTrue(received.wait(2))
                self.assertAlmostEqual(float(blocks[0].mean()), .25)
                audio.presentation("chase", True)
                self.assertTrue(cleared.wait(2))
                audio.reset(sim, "cockpit")
                self.assertTrue(restarted.wait(2))
                received.clear()
                self.assertTrue(received.wait(2))
                self.assertAlmostEqual(float(blocks[-1].mean()), .125)
            finally:
                audio.close()
            dev.close.assert_called_once()
            self.assertFalse(audio.thread.is_alive())

    def test_loaded_tyre_slip_and_wheel_coverage(self):
        sim = session()
        sim.state.wheel_surface_sounds = (('grass', 1.), ('', 1.), ('grass', 1.), ('kerb', .8))
        sim.state.wheel_normalized_slip = (3., .1, .4, .01)
        sim.state.wheel_load_n = (0., 500., 500., 500.)
        self.assertEqual(audio_parameters(sim)["skid"], 0.)
        self.assertEqual(audio_parameters(sim)["surfaces"][("grass", 1.)], .25)
        sim.state.wheel_load_n = (500.,)*4
        params = audio_parameters(sim)
        self.assertEqual(params["skid"], 1.)
        self.assertEqual(params["surfaces"], {('grass', 1.): .5, ('kerb', .8): .25})

    def test_user_audio_levels_and_threshold_from_active_profile(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            cfg = root/"cfg"
            cfg.mkdir()
            (cfg/"controls.ini").touch()
            (root/"ac-controls.ini").symlink_to(cfg/"controls.ini")
            (cfg/"audio.ini").write_text("[LEVELS]\nMASTER=.8\nTYRES=0\nWIND=nan\n[SKIDS]\nENTRY_POINT=75\n")
            self.assertEqual(playback_settings(root), ({"MASTER": .8, "TYRES": 0.}, .75))
            (root/"ac-audio.ini").write_text("[LEVELS]\nENGINE=1\n")
            self.assertEqual(playback_settings(root), ({"ENGINE": 1.}, 1.))

    def test_impact_edges_survive_between_audio_blocks_and_rearm_on_separation(self):
        sim = session()
        with patch("driving_lab.audio.driving_audio.AudioDevice"), patch("driving_lab.audio.driving_audio.CarMedia"), \
             patch("driving_lab.audio.driving_audio.load_bank"), patch("driving_lab.audio.driving_audio.load_common_bank"), \
             patch("driving_lab.audio.driving_audio.threading.Thread"):
            audio = DrivingAudio(sim, None, 70, "cockpit")
            audio.media_scripts.update.return_value = []
            sim.state.track_contact, sim.state.collision_speed_mps = True, 10.
            for _ in range(5):
                audio.tick(sim, {}, "cockpit")
            self.assertEqual(audio.commands.get_nowait(), ("impact", 36.))
            with self.assertRaises(queue.Empty):
                audio.commands.get_nowait()
            sim.state.track_contact = False
            for _ in range(10):
                audio.tick(sim, {}, "cockpit")
            sim.state.track_contact = True
            audio.tick(sim, {}, "cockpit")
            self.assertEqual(audio.commands.get_nowait(), ("impact", 36.))
