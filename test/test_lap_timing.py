"""Exercise native lap classification without game assets or external apps."""
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

import numpy as np

from driving_lab.tracks.lap_timing import DeclaredPenalties, LapTiming, best_lap_ms, recent_laps
from driving_lab.tracks.track import Track


def pose(t, x, z):
    return SimpleNamespace(time_s=t, x=x, z=z)


class LapTimingTests(unittest.TestCase):
    def setUp(self):
        self.root = Path(self.enterContext(TemporaryDirectory()))
        self.track = Track()
        self.track.gates = [(np.array([0, 0]), np.array([0., 1.]), 5.),
                            (np.array([0, 10]), np.array([0., -1.]), 5.)]
        self.path = self.root / "penalties.ini"

    def make_session(self, config):
        self.path.write_text(config)
        rules = DeclaredPenalties(self.path, self.track)
        return LapTiming(self.track, rules, self.root, "car", "track")

    def test_sector_order_interpolation_penalty_and_persistence(self):
        timer = self.make_session("[Marked zone]\ntrigger=zone\nx=0\nz=6\nradius=.5\nseconds=3.25")
        # First cross starts the clock at t=.5; remaining inside a zone adds nothing.
        lap = [pose(0,0,-1),pose(1,0,1),pose(2,0,6),pose(3,0,6),pose(4,0,12),
               pose(5,4,8),pose(6,4,-2),pose(7,4,2)]
        for a,b in zip(lap,lap[1:]):
            timer.advance(a,b,b.time_s-a.time_s)
        self.assertEqual(timer.completed, 1)
        record, = recent_laps(self.root, "car", "track")
        self.assertEqual((record["raw_ms"], record["penalty_ms"], record["adjusted_ms"]), (6000,3250,9250))
        self.assertEqual(record["incidents"], [{"reason":"Marked zone","seconds":3.25}])
        self.assertEqual(best_lap_ms(self.root,"car","track"),9250)
        self.assertIsNone(best_lap_ms(self.root,"other","track"))
        self.assertEqual(timer.rules.penalty_s, 0)
        self.assertEqual(self.make_session("").best,9250)

    def test_start_on_line_and_incomplete_lap(self):
        timer = self.make_session("")
        a,b,c,d = pose(0,0,0),pose(1,0,2),pose(2,0,-1),pose(3,0,2)
        for p,q in ((a,b),(b,c),(c,d)):
            timer.advance(p,q,1.)
        self.assertEqual(timer.started, 0.)
        self.assertEqual(timer.completed,0)
        self.assertEqual(recent_laps(self.root,"car","track"),[])

    def test_off_track_rule_counts_each_exit_once(self):
        rules = self.make_session("[Track limit]\ntrigger=off_track\nseconds=4").rules
        self.track.segment = 0
        for t,x in enumerate((0,-6,-6,0,-6)):
            rules.update(pose(t,x,0),1.,0.)
        self.assertEqual(rules.penalty_s,8.)
        self.assertEqual(len(rules.incidents),2)

    def test_incident_beyond_finish_is_charged_to_new_lap(self):
        timer = self.make_session("[Zone]\ntrigger=zone\nx=4\nz=.8\nradius=.1\nseconds=2")
        lap = [pose(0,0,-1),pose(1,0,1),pose(2,0,12),pose(3,0,8),pose(4,4,-1),pose(5,4,1)]
        for a,b in zip(lap,lap[1:]):
            timer.advance(a,b,1.)
        self.assertEqual(timer.last["penalty_ms"], 0)
        self.assertEqual(timer.rules.penalty_s, 2)

    def test_invalid_track_rule_excludes_lap_from_best(self):
        timer = self.make_session("[Wrong]\ntrigger=unknown\nseconds=99")
        lap = [pose(0,0,-1),pose(1,0,1),pose(2,0,12),pose(3,0,8),pose(4,0,-2),pose(5,0,2)]
        for a,b in zip(lap,lap[1:]):
            timer.advance(a,b,1.)
        self.assertFalse(timer.last["valid"])
        self.assertIsNone(best_lap_ms(self.root,"car","track"))
