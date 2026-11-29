"""Asset-free tests for a locally installed Lua application's lifecycle."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

from driving_lab.plugins.app_runtime import LuaApp
from driving_lab.physics.vehicle import Vehicle


class AppRuntimeTests(unittest.TestCase):
    def setUp(self):
        self.tmp = TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.package = self.root / "instrument"
        self.package.mkdir()
        self.entry = self.package / "instrument.lua"
        self.state = SimpleNamespace(**Vehicle().snapshot())
        self.output = self.root / "documents"
        self.car = self.root / "test_car"
        (self.car / "data").mkdir(parents=True)

    def start(self, source):
        self.entry.write_text(source)
        app = LuaApp(self.entry, self.output, self.car, "Test car", state=self.state)
        self.addCleanup(app.close)
        return app

    def test_shared_events_keep_scalar_sequence_and_nil_payloads(self):
        app = self.start("""
            local sum=0
            ac.onSharedEvent('mode',function(v) assert(type(v)=='number');sum=sum+v end)
            ac.onSharedEvent('loads',function(v) assert(#v==3);sum=sum+v[1]+v[3] end)
            ac.onSharedEvent('empty',function(v) assert(v==nil);sum=sum+1 end)
            function script.windowMain() ui.text(tostring(sum)) end
        """)
        app.update(self.state, .01, {'mode': 4, 'loads': [7, 2, 3], 'empty': None})
        self.assertEqual(app.window("windowMain")[0]["label"], "15")

    def test_event_button_and_release(self):
        (self.package / "formatting.lua").write_text("return function(v) return 'sample '..v end")
        app = self.start("""
            local format = require('formatting')
            local sample, pressed = 0, 0
            ac.onSharedEvent('reading', function(packet) sample=packet.value end)
            function script.windowMain(dt)
              ui.text(format(sample))
              if ui.button('Count') then pressed=pressed+1 end
            end
            ac.onRelease(function()
              local f=assert(io.open('result.json','wb'))
              f:write(JSON.stringify({clicks=pressed,sample=sample, tags={'one','two'},
                                      keyed={['1']='first'}}))
              f:close()
            end)
        """)
        app.update(self.state, .01, {"reading": {"value": 13}})
        rows = app.window("windowMain")
        self.assertEqual(rows[0]["label"], "sample 13")
        app.window("windowMain", action=rows[1]["id"])
        app.close()
        app.close()
        self.assertEqual(json.loads((self.output/"result.json").read_text()),
                         dict(clicks=1, sample=13, tags=["one", "two"], keyed={"1":"first"}))

    def test_installed_sources_and_car_data_are_read_only(self):
        (self.car / "data" / "settings.ini").write_text("[MODEL]")
        neighbor = self.root / "private.txt"
        neighbor.write_text("test sentinel")
        (self.output).mkdir()
        (self.output / "link").symlink_to(neighbor)
        app = self.start("""
            assert(io.load('/cars/test_car/data/settings.ini')=='[MODEL]')
            assert(not io.open('/cars/test_car/data/settings.ini','wb'))
            assert(not io.open('/app/instrument.lua','wb'))
            assert(not io.open('../private.txt','rb'))
            assert(not io.open(ac.getFolder(ac.FolderID.ACDocuments)..'/link','wb'))
            function script.windowMain() ui.text('Ready') end
        """)
        self.assertEqual(app.window("windowMain")[0]["label"], "Ready")
        self.assertEqual(neighbor.read_text(), "test sentinel")

    def test_app_observes_live_per_wheel_tread_and_wear(self):
        app = self.start("""
            local wheel=ac.getCar(0).wheels[1]
            function script.windowMain()
              ui.text(string.format('%.1f %.1f %.1f %.1f %.3f %.2f',
                wheel.tyreInsideTemperature, wheel.tyreMiddleTemperature, wheel.tyreOutsideTemperature,
                wheel.tyreCoreTemperature, wheel.tyreWear, wheel.tyreVirtualKM))
            end
        """)
        for field, value in (("wheel_inside_temperature_c", 45.), ("wheel_middle_temperature_c", 43.),
                             ("wheel_outside_temperature_c", 42.), ("wheel_temperature_c", 40.),
                             ("wheel_wear_fraction", .125), ("wheel_virtual_km", .76)):
            setattr(self.state, field, (0., value, 0., 0.))
        app.update(self.state, .01, {})
        self.assertEqual(app.window("windowMain")[0]["label"], "45.0 43.0 42.0 40.0 0.125 0.76")

    def test_app_observes_physical_weather_at_load_and_update(self):
        self.state.ambient_temperature_c = 32
        self.state.road_temperature_c = 41
        self.state.wind_world_mps = (2., 0.)
        app = self.start("""
            assert(ac.getSim().ambientTemperature==32)
            function script.windowMain()
              local sim, wind = ac.getSim(), ac.getWindVelocity()
              ui.text(string.format('%.1f %.1f %.1f %.1f %.1f',sim.ambientTemperature,
                sim.roadTemperature, sim.windDirectionDeg, wind.z, sim.windVelocityKmh.y))
            end
        """)
        self.state.wind_world_mps = (0., -2.)
        app.update(self.state, .01, {})
        self.assertEqual(app.window("windowMain")[0]["label"], "32.0 41.0 0.0 -2.0 -7.2")

    def test_window_tabs_and_input(self):
        app = self.start("""
            local value='initial'
            function script.windowMain()
              ui.tabBar('pages', 0, function()
                ui.tabItem('Overview',function() ui.text('Live') end)
                ui.tabItem('Settings',function() value=ui.inputText('Name',value) end)
              end)
            end
        """)
        rows = app.window("windowMain")
        settings = next(r for r in rows if r["label"] == "Settings")
        rows = app.window("windowMain", action=settings["id"])
        field = next(r for r in rows if r["kind"] == "input")
        app.window("windowMain", text_values={field["id"]: "new name"})
        field = next(r for r in app.window("windowMain") if r["kind"] == "input")
        self.assertEqual(field["value"], "new name")


if __name__ == "__main__":
    unittest.main()
