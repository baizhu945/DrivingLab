"""Exercise mod-supplied media callbacks without an audio device or game assets."""
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest

from driving_lab.audio.car_media import CarMedia


class CarMediaTests(unittest.TestCase):
    def setUp(self):
        self.root = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.ext = self.root / "extension"
        self.ext.mkdir()
        self.state = SimpleNamespace(gear=1, brake_pct=0., throttle_pct=0., steering_angle_deg=0.,
                                     speed_kmh=0., time_s=0.)

    def declare(self, files):
        entries = []
        for name, active, src in files:
            entries.append(f"[SCRIPT_...]\nSCRIPT={name}.lua\nACTIVE={active}\n")
            (self.ext / (name+".lua")).write_text(src)
        (self.ext / "ext_config.ini").write_text("".join(entries))
        return CarMedia(self.root)

    def test_lifecycle_and_independent_sources(self):
        (self.ext/"tone.wav").touch()
        (self.ext/"chime.ogg").touch()
        media = self.declare([
            ("ambient", 1, """
                local p=ui.MediaPlayer('tone.wav'):setLooping(true)
                function update(dt)
                   if car.extraC then p:stop() end
                   if car.gas>0.7 then p:setVolume(car.gas):play() end
                end
            """),
            ("chime", 1, """
                local p=ui.MediaPlayer():setSource('chime.ogg')
                function script.update(dt)
                   if car.extraC then p:setVolume(0.6):play() end
                end
            """),
            ("disabled", 0, "ui.MediaPlayer('missing.wav'):play()"),
            ("visual", 1, "error('not an audio script')"),
        ])
        self.assertEqual(media.update(self.state, {}, .01), [])
        event, = media.update(self.state, {"throttle": .8}, .01)
        self.assertEqual((event.action, event.path, event.volume, event.loop),
                         ("play", self.ext/"tone.wav", .8, True))
        stop, cue = media.update(self.state, {"extra_c": True}, .01)
        self.assertEqual((stop.action, stop.player_id), ("stop", event.player_id))
        self.assertNotEqual(cue.player_id, event.player_id)
        self.assertEqual((cue.action, cue.volume, cue.loop), ("play", .6, False))
        self.assertFalse(media.issues)
        self.assertEqual([e.player_id for e in media.close()], [cue.player_id])

    def test_escaping_media_and_nonterminating_script_are_isolated(self):
        (self.ext/"outside.wav").symlink_to(Path(__file__).resolve())
        (self.ext/"ok.wav").touch()
        media = self.declare([
            ("invalid_path", 1, "local p=ui.MediaPlayer('outside.wav'); function update() p:play() end"),
            ("invalid_code", 1, "local p=ui.MediaPlayer(); function update() while true do end end"),
            ("valid", 1, "ui.MediaPlayer('ok.wav'):play()"),
        ])
        events = media.update(self.state, {}, .01)
        self.assertEqual([e.path for e in events], [self.ext/"ok.wav"])
        self.assertEqual(len(media.issues), 2)
        self.assertFalse(media.update(self.state, {}, .01))
