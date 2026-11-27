"""Lifecycle of external apps in a driving session, independent of car scripts."""
import sys

from driving_lab.plugins.app_library import AppLibrary
from driving_lab.plugins.app_runtime import LuaApp


class SessionApps:
    def __init__(self, root, car_dir, car_name, state):
        self.apps = {}
        self.callbacks = {}
        self.windows = []
        library = AppLibrary(root)
        specs = library.scan()
        self.issues = list(library.issues)
        for spec in specs:
            try:
                self.apps[spec.key] = LuaApp(spec.entry, root / "app-data" / spec.key, car_dir,
                                             car_name, state=state)
            except (ValueError, OSError) as error:
                self._report(spec.key, error)
                continue
            for window in spec.windows:
                key = (spec.key, window.id)
                self.callbacks[key] = window.function_main
                self.windows.append((*key, window.name))

    def _report(self, name, error):
        detail = f"{name} — {error}"
        self.issues.append(detail)
        print(f"driving-lab: {detail}", file=sys.stderr)

    def _close(self, name):
        app = self.apps.pop(name)
        self.windows[:] = [window for window in self.windows if window[0] != name]
        try:
            app.close()
        except (ValueError, OSError) as error:
            self._report(name, error)

    def update(self, state, dt, events, ground):
        for name, app in tuple(self.apps.items()):
            try:
                app.update(state, dt, events, ground)
            except (ValueError, OSError) as error:
                self._report(name, error)
                self._close(name)

    def draw_window(self, name, window_id, dt, action=None, text_values=None):
        try:
            return self.apps[name].window(self.callbacks[name, window_id], dt, action, text_values)
        except (ValueError, OSError) as error:
            self._report(name, error)
            self._close(name)
            return []

    def close(self):
        for name in tuple(self.apps):
            self._close(name)
