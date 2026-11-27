"""Verify routing of simulation signals and native playback lifecycle without a sound card."""
import threading
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from driving_audio import DrivingAudio, audio_parameters


def session():
    state = SimpleNamespace(speed_kmh=30., wheel_angular_speed_rad_s=(10., 10., 20., 20.),
                            wheel_slip_angle_rad=(.01,)*4, wheel_slip_ratio=(0.,)*4,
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
        with patch("driving_audio.AudioDevice") as device, patch("driving_audio.load_bank") as load:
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
        with patch("driving_audio.AudioDevice") as device_type, patch("driving_audio.CarMedia"), \
             patch("driving_audio.CarMixer") as mixer_type, patch("driving_audio.load_bank"):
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
