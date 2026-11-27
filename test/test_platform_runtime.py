import os
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

from driving_lab.inputs.controls import ExternalDriver
from driving_lab.pipe_io import read_pipe
from driving_lab.platform_paths import ac_steam_content, library_root


class PlatformRuntimeTests(unittest.TestCase):
    def test_windows_library_in_per_user_local_data(self):
        with tempfile.TemporaryDirectory() as directory, patch.dict(os.environ, {"LOCALAPPDATA": directory}):
            with patch("driving_lab.platform_paths.sys.platform", "win32"):
                self.assertEqual(library_root(), Path(directory) / "Driving Lab")

    def test_nondefault_steam_library_with_spaces(self):
        with tempfile.TemporaryDirectory() as directory:
            steam, secondary = Path(directory) / "Steam", Path(directory) / "Game Library"
            (steam / "steamapps").mkdir(parents=True)
            encoded = str(secondary).replace("\\", "\\\\")
            (steam / "steamapps/libraryfolders.vdf").write_text(f'"libraryfolders"\n{{\n"1"\n{{\n"path" "{encoded}"\n}}\n}}')
            with patch("driving_lab.platform_paths._steam_roots", return_value=[steam]):
                self.assertEqual(ac_steam_content(), [p / "steamapps/common/assettocorsa/content"
                                                     for p in (steam, secondary)])

    def test_partial_controller_response_in_directory_with_spaces(self):
        with tempfile.TemporaryDirectory(prefix="drive test ") as folder:
            script = Path(folder) / "controller.py"
            script.write_text("import sys\nfor line in sys.stdin:\n"
                              " sys.stdout.write('{');sys.stdout.flush()\n"
                              " sys.stdout.write('\"gear\":2}\\n');sys.stdout.flush()\n")
            parts = [sys.executable, str(script)]
            command = subprocess.list2cmdline(parts) if sys.platform == "win32" else shlex.join(parts)
            driver = ExternalDriver(command)
            self.addCleanup(driver.close)
            self.assertEqual(driver.control(0, {}), {"gear": 2})
            self.assertEqual(driver.control(.01, {}), {"gear": 2})

    def test_pipe_expiry_then_eof(self):
        read_fd, write_fd = os.pipe()
        with os.fdopen(read_fd, "rb", buffering=0) as reader:
            try:
                with self.assertRaises(TimeoutError):
                    read_pipe(reader, 12, time.monotonic() + .02)
                os.write(write_fd, b"ready")
                self.assertEqual(read_pipe(reader, 12, time.monotonic()+1.), b"ready")
            finally:
                os.close(write_fd)
            self.assertEqual(read_pipe(reader, 12, time.monotonic()+1.), b"")
