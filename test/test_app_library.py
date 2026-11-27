"""Discover synthetic AC app packages without executing bundled code."""
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from driving_lab.plugins.app_library import AppLibrary


class AppLibraryTests(unittest.TestCase):
    def setUp(self):
        self.base = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.lib = AppLibrary(self.base / "library")
        self.assertEqual(self.lib.scan(), [])

    def package(self, directory, manifest, script=None):
        directory.mkdir(parents=True)
        (directory / "manifest.ini").write_text(manifest, encoding="utf-8-sig")
        (directory / (script or directory.name + ".lua")).write_text("error('must not run during discovery')")

    def test_windows_aliases_and_refresh(self):
        package = self.base / "Console"
        self.package(package, """[ABOUT]
NAME = Timing console
[WINDOW_...]
ID = main
NAME = Console
FUNCTION_MAIN = drawConsole
[WINDOW_...]
ID = history
NAME = History
FUNCTION_MAIN = drawHistory
""", "console.LUA")
        link = self.lib.apps_dir / "timing"
        link.symlink_to(package, target_is_directory=True)
        spec, = self.lib.scan()
        self.assertEqual((spec.key, spec.name), ("timing", "Timing console"))
        self.assertEqual(spec.entry, package / "console.LUA")
        self.assertEqual(spec.directory, package)
        self.assertEqual([(w.id,w.function_main) for w in spec.windows],
                         [("main","drawConsole"),("history","drawHistory")])
        (self.lib.apps_dir/"second link").symlink_to(package, target_is_directory=True)
        self.assertEqual(len(self.lib.scan()), 1)
        self.assertEqual(len(self.lib.issues), 1)

    def test_bad_package_isolated_and_legacy_windows_optional(self):
        self.package(self.lib.apps_dir / "Broken", "[ABOUT]", script="helper.lua")
        (self.lib.apps_dir / "missing").symlink_to(self.base / "absent")
        self.package(self.lib.apps_dir / "Background", "[ABOUT]")
        self.package(self.lib.apps_dir / "Dashboard", "[WINDOW_0]")
        background, dashboard = self.lib.scan()
        self.assertEqual(background.windows, ())
        self.assertEqual(dashboard.windows[0].function_main, "windowMain")
        self.assertEqual(len(self.lib.issues), 2)
        (self.lib.apps_dir / "Broken/helper.lua").rename(self.lib.apps_dir / "Broken/Broken.lua")
        self.assertEqual(len(self.lib.scan()), 3)

    def test_entry_cannot_escape_package(self):
        directory = self.lib.apps_dir / "Panel"
        directory.mkdir()
        (directory/"manifest.ini").touch()
        target = self.base / "script.lua"
        target.touch()
        (directory/"Panel.lua").symlink_to(target)
        self.assertEqual(self.lib.scan(), [])
        self.assertEqual(len(self.lib.issues), 1)

    def test_default_is_user_content_library(self):
        with patch.dict("os.environ", {"XDG_DATA_HOME": str(self.base), "LOCALAPPDATA": str(self.base)}):
            lib = AppLibrary()
            folder = "Driving Lab" if os.name == "nt" else "driving-lab"
            self.assertEqual(lib.apps_dir, self.base / folder / "apps/lua")


if __name__ == "__main__":
    unittest.main()
