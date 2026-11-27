"""Synthetic track callbacks exercising rule state and the lap boundary."""
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest

from driving_lab.tracks.track_rules import TrackRules
from driving_lab.physics.vehicle import Parameters


class TrackRulesTests(unittest.TestCase):
    def setUp(self):
        root = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.track = root / "course"
        self.ext = self.track / "extension"
        self.ext.mkdir(parents=True)
        self.state = SimpleNamespace(x=0.,z=0.,heading=0.,time_s=0.,speed_kmh=0.,lap=0)

    def load(self, text, *, config="[SCRIPT_0]\nSCRIPT=rules.lua"):
        (self.ext / "ext_config.ini").write_text(config)
        (self.ext / "rules.lua").write_text(text)
        rules = TrackRules(self.track, None, "car", "course", Parameters())
        self.addCleanup(rules.close)
        return rules

    def test_rules_publish_immediate_penalty_and_classification(self):
        (self.ext/"marker.lua").write_text("return 3")
        rules = self.load("""
          local time = require('marker')
          local armed, sum = false, 0
          ac.onCarJumped(0, function() sum=0; ac.store('race.currentPenaltySeconds', sum) end)
          function script.update(dt)
            if armed and car.position.z > 3 and sum == 0 then
              sum=time; ac.store('race.currentPenaltySeconds',sum); ac.log('contact')
            end
          end
          ac.onLapCompleted(0,function(_, ms, valid, _, lap)
            if not armed then armed=true; return end
            sum=sum+2; ac.store('race.currentPenaltySeconds',sum); ac.log('missed boundary')
            ac.store('race.lastRawMs',ms); ac.store('race.lastAdjustedMs',ms+sum*1000)
            ac.store('race.lastValid',0);sum=0;ac.store('race.currentPenaltySeconds',0)
          end)
        """)
        rules.update(self.state,0.,0.)
        rules.arm(self.state)
        self.state.z, self.state.time_s = 4., 1.
        rules.update(self.state,.01,0.)
        self.assertEqual(rules.penalty_s,3)
        self.assertEqual(rules.incidents,[dict(seconds=3.,reason="contact")])
        self.assertEqual(rules.finish_lap(1,10000,self.state),5.)
        self.assertFalse(rules.last_valid)
        self.assertEqual([e["reason"] for e in rules.last_incidents],["contact","missed boundary"])
        self.assertEqual(rules.penalty_s,0)
        self.assertEqual(rules.incidents,[])
        self.assertEqual(rules.issues,[])

    def test_unavailable_api_is_reported_without_stopping_the_drive(self):
        rules = self.load("function script.update(dt) ac.unsupported() end")
        rules.update(self.state,.1,0.)
        self.assertEqual(len(rules.issues),1)
        self.assertIn("rules.lua",rules.issues[0])
        self.assertEqual(rules.finish_lap(1,1000,self.state),0)
        self.assertFalse(rules.last_valid)

    def test_inactive_script_never_runs(self):
        rules = self.load("error('disabled')",config="[SCRIPT_0]\nSCRIPT=rules.lua\nACTIVE=0")
        rules.update(self.state,.1,0.)
        self.assertEqual(rules.finish_lap(1,1000,self.state),0)
        self.assertEqual(rules.issues,[])
        self.assertTrue(rules.last_valid)


if __name__ == "__main__":
    unittest.main()
