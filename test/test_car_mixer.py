"""Original event selection, sample transport and one-shot lifecycle."""
from pathlib import Path
from types import SimpleNamespace
import tempfile
import unittest
import wave

import numpy as np

from driving_lab.audio.car_mixer import CarMixer, RATE, Voice
from driving_lab.audio.car_media import MediaEvent


def sample(index, **ranges):
    return SimpleNamespace(index=index, ranges=ranges, gain_db=0., pitch_semitones=0., loop=True)


class Bank:
    def __init__(self, events):
        self.events = events
        self.loads = []

    def pcm(self, sample):
        self.loads.append(sample.index)
        t = np.arange(12000, dtype=np.float32)/24000
        return 24000, np.sin(2*np.pi*t*(200*sample.index))[:,None] * .3


def parameters(rpm=900., gas=.2):
    return dict(rpms=rpm, throttle=gas, speed=30., drivetrain_speed=30., skid=0., brake=0.)


class MixerTests(unittest.TestCase):
    def test_disconnected_engine_uses_the_authored_electric_drivetrain(self):
        bank = Bank({"engine_int": [sample(1)], "transmission": [sample(2)]})
        mix = CarMixer(bank)
        block = mix.render(2048, parameters() | {"electric": 1}, True)
        self.assertEqual(bank.loads, [2])
        self.assertGreater(np.max(abs(block)), .01)

    def test_authored_regions_and_camera(self):
        bank = Bank({"engine_int": [sample(1, rpms=(0,1800)), sample(2, rpms=(1801,6000))],
                     "engine_ext": [sample(3, throttle=(0,1))]})
        mix = CarMixer(bank)
        low = mix.render(2048, parameters(), True)
        self.assertEqual(bank.loads, [1])
        self.assertGreater(np.max(abs(low)),.01)
        high = mix.render(2048,parameters(4000),True)
        self.assertEqual(bank.loads,[1,2])
        self.assertEqual(high.shape,(2048,2))
        mix.render(2048,parameters(),False)
        self.assertEqual(bank.loads,[1,2,3])
        mix.render(2048,parameters(),True)
        self.assertEqual(bank.loads,[1,2,3])

    def test_linear_interpolation_and_embedded_loop_points(self):
        src = np.arange(6, dtype=np.float32)[:,None]
        v = Voice(RATE / 2, src, True, gain=1, target=1, loop_start=2, loop_end=5)
        a = np.zeros((7,2),dtype=np.float32)
        b = np.zeros((7,2),dtype=np.float32)
        v.add(a); v.add(b)
        np.testing.assert_allclose(np.concatenate([a,b])[:,0],
                                   [0,.5,1,1.5,2,2.5,3,3.5,4,3,2,2.5,3,3.5])

    def test_authored_automation_supplies_pitch_and_gain(self):
        layer = sample(1, rpms=(0, 4000))
        layer.levels = lambda params: (params["throttle"], 1.5)
        layer.has_pitch_automation = True
        mixer = CarMixer(Bank({"engine_int": [layer]}))
        mixer.render(2048, parameters(600,.6), True)
        voice = next(iter(mixer.voices.values()))
        self.assertAlmostEqual(voice.pitch, 1.5)
        self.assertAlmostEqual(voice.target, .36)
        silent = mixer.render(2048, parameters(600,0.), True)
        self.assertFalse(silent[-100:].any())

    def test_one_shot_not_retriggered_and_ambient_quiet_when_stationary(self):
        gear = sample(1,state=(.5,1))
        bank = Bank({"gear_int":[gear], "wind":[sample(2)], "wheel":[sample(3)]})
        mix = CarMixer(bank)
        still = parameters(0,0) | {"speed":0, "drivetrain_speed":0}
        self.assertFalse(mix.render(1024, still, True).any())
        mix.shift(False, True)
        self.assertFalse(mix.render(1024, still, True).any())
        mix.shift(True, True)
        self.assertGreater(abs(mix.render(26000, still, True)).max(),.01)
        self.assertFalse(mix.render(2048, still, True).any())
        self.assertEqual(bank.loads,[1])

    def test_script_media_decodes_real_file_and_reset_silences(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/"short.wav"
            with wave.open(str(path),"wb") as file:
                file.setparams((1,2,16000,0,"NONE","not compressed"))
                file.writeframes((10000*np.sin(np.arange(2000)*.2)).astype("<i2").tobytes())
            mix = CarMixer(None)
            mix.media([MediaEvent("play",2,path,1.,True)])
            self.assertGreater(np.max(abs(mix.render(2048,{},False))), .03)
            mix.media([MediaEvent("stop",2,None,1.,False)])
            mix.render(2048,{},False)
            self.assertFalse(mix.render(512,{},False).any())
            mix.media([MediaEvent("play",2,path,1.,True)])
            mix.reset()
            self.assertFalse(mix.render(512,{},False).any())

    def test_track_events_use_their_own_bank_and_authored_impact_lanes(self):
        shared = Bank({"collisions/track/hit": [sample(1, impact_speed=(4, 20)),
                                                sample(2, impact_speed=(20, 70))],
                       "surfaces/kerb": [sample(3)]})
        car = Bank({"wheel": [sample(1)]})
        mix = CarMixer(car, shared=shared)
        still = parameters() | dict(speed=0., drivetrain_speed=0.)
        mix.impact(3.9)
        self.assertFalse(mix.render(1024, still, True).any())
        mix.impact(12.)
        self.assertTrue(mix.render(1024, still, True).any())
        mix.impact(60.)
        mix.render(1024, parameters(), True)
        self.assertEqual(shared.loads, [1, 2])
        self.assertEqual(car.loads, [1])
        self.assertEqual(len([k for k in mix.voices if k[0]=="cue"]), 2)
        driving = parameters() | {"surfaces": {("kerb", 1.3): .5}}
        mix.render(1024, driving, True)
        voice = mix.voices[(("surfaces/kerb", 1.3), 0)]
        self.assertAlmostEqual(voice.target, .45)
        self.assertAlmostEqual(voice.pitch, 1.3)
        mix.render(2048, still, True)
        self.assertFalse(any(v is voice for v in mix.voices.values()))

    def test_shared_loop_can_be_overridden_by_vehicle_and_releases(self):
        shared = Bank({"collisions/track/scrape": [sample(2)]})
        car = Bank({"collisions/track/scrape": [sample(1)]})
        mix = CarMixer(car, shared=shared)
        self.assertTrue(mix.render(2048, parameters() | {"scraping": True}, False).any())
        self.assertEqual((car.loads, shared.loads), ([1], []))
        self.assertFalse(mix.render(2048, parameters(), True)[-100:].any())

    def test_chase_uses_driving_camera_squeal_and_external_motor(self):
        bank = Bank({"skid_int": [sample(1)], "skid_ext": [sample(2)], "engine_ext": [sample(3)]})
        mixer = CarMixer(bank)
        mixer.render(1024, parameters() | {"skid": 1.}, False)
        self.assertCountEqual(bank.loads, [1, 3])
