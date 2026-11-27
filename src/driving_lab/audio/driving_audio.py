"""Play the selected vehicle's local audio through a queued native SDL device."""
import ctypes as C
import math
from pathlib import Path
import queue
import struct
import sys
import threading

import numpy as np

from driving_lab.audio.bank_audio import load_bank, load_common_bank
from driving_lab.audio.car_media import CarMedia
from driving_lab.audio.car_mixer import CarMixer
from driving_lab.content.csp_config import sections


RATE = 48000
CHANNELS = 2
BLOCK = 1024


class AudioSpec(C.Structure):
    _fields_ = [("freq", C.c_int), ("format", C.c_uint16), ("channels", C.c_uint8),
                ("silence", C.c_uint8), ("samples", C.c_uint16), ("padding", C.c_uint16),
                ("size", C.c_uint32), ("callback", C.c_void_p), ("userdata", C.c_void_p)]


class AudioDevice:
    def __init__(self, sdl):
        self.sdl = sdl
        lib = sdl.lib
        u, i, p = C.c_uint32, C.c_int, C.c_void_p
        for name, signature in {
            "InitSubSystem": (i, u), "QuitSubSystem": (None, u),
            "OpenAudioDevice": (u, C.c_char_p, i, C.POINTER(AudioSpec), C.POINTER(AudioSpec), i),
            "CloseAudioDevice": (None, u), "PauseAudioDevice": (None, u, i),
            "GetQueuedAudioSize": (u, u), "ClearQueuedAudio": (None, u),
            "QueueAudio": (i, u, p, u),
        }.items():
            fn = getattr(lib, "SDL_" + name)
            fn.restype, fn.argtypes = signature[0], signature[1:]
            setattr(self, name, fn)
        if self.InitSubSystem(0x10):
            raise RuntimeError(sdl.error())
        audio_float = 0x8120 if sys.byteorder == "little" else 0x9120
        request = AudioSpec(freq=RATE, format=audio_float, channels=CHANNELS, samples=BLOCK)
        self.id = self.OpenAudioDevice(None, 0, C.byref(request), None, 0)
        if not self.id:
            self.QuitSubSystem(0x10)
            raise RuntimeError(sdl.error())

    def put(self, block):
        block = np.ascontiguousarray(block, dtype=np.float32)
        if self.QueueAudio(self.id, block.ctypes.data, block.nbytes):
            raise RuntimeError(self.sdl.error())

    def close(self):
        self.CloseAudioDevice(self.id)
        self.QuitSubSystem(0x10)


def playback_settings(root):
    settings = {}
    if root is not None:
        root = Path(root)
        cfg = root/"ac-audio.ini"
        from driving_lab.session_conditions import ac_config_file
        try:
            if not cfg.is_file():
                cfg = ac_config_file(root, "audio.ini")
            settings = dict(sections(cfg))
        except OSError:
            pass
    levels = {}
    for key in ("MASTER", "ENGINE", "TYRES", "WIND", "SURFACES"):
        try:
            value = float(settings.get("LEVELS", {})[key])
            if math.isfinite(value):
                levels[key] = min(1., max(0., value))
        except (ValueError, KeyError):
            pass
    try:
        entry = float(settings.get("SKIDS", {}).get("ENTRY_POINT", 100))/100
    except ValueError:
        entry = 1.
    return levels, max(0., min(2., entry)) if math.isfinite(entry) else 1.


def audio_parameters(sim, skid_entry=1.):
    st = sim.state
    radii = sim.vehicle.radii
    spins = st.wheel_angular_speed_rad_s
    front_share = sim.vehicle.parameters.drive_front_fraction
    weights = (front_share/2, front_share/2, (1-front_share)/2, (1-front_share)/2)
    shaft = abs(sum(w * spin for w, spin in zip(weights, spins)))
    wheel_speed = abs(sum(w * spin * radius for w, spin, radius in zip(weights, spins, radii))) * 3.6
    rpm = getattr(st, "engine_rpm", None)
    electric = bool(sim.car_script and sim.car_script.engine_disconnected)
    if rpm is None:
        # With a disconnected virtual engine, wheel angular speed is the known shaft signal.
        # A car-specific motor reduction cannot be inferred from arbitrary Lua channels.
        rpm = shaft * (60 / math.tau)
    slip = max((value for value, load in zip(st.wheel_normalized_slip, st.wheel_load_n)
                if load > 0), default=0.)
    regenerative = (sim.car_script is not None and
                    sum(t * w for t, w in zip(sim.car_script.wheel_torques, spins)) < 0)
    surfaces = {}
    for (name, pitch), load in zip(getattr(st, "wheel_surface_sounds", ()), st.wheel_load_n):
        if name and load > 0:
            surfaces[name, pitch] = surfaces.get((name, pitch), 0.) + .25
    return dict(surfaces=surfaces, air_pressure=1., inflation=1., rpms=rpm, throttle=st.throttle_pct / 100, brake=st.brake_pct / 100,
                speed=st.speed_kmh, drivetrain_speed=wheel_speed, electric=float(electric),
                skid=min(1., max(0., slip-skid_entry)), load=st.throttle_pct / 100,
                gear=getattr(st, "transmission_gear", st.gear)) | {
                    "rec brake": st.brake_pct / 100 if regenerative else 0.}


class DrivingAudio:
    """Physics sends media/gear edges; a worker refills the device independently of drawing."""
    def __init__(self, sim, sdl, volume, camera):
        self.car_dir = sim.car_dir
        self.notice = ""
        self._reported = set()
        self.device = self.thread = self.media_scripts = None
        self.levels, self.skid_entry = playback_settings(getattr(sim, "root", None))
        self.volume = volume / 100 * self.levels.get("MASTER", 1.)
        self.commands = queue.SimpleQueue()
        self.stopping = threading.Event()
        self.wake = threading.Event()
        self.state = (audio_parameters(sim, self.skid_entry), camera == "cockpit", False)
        self.last_gear = self.state[0]["gear"]
        self.contact_hold_s = 0.
        if self.volume == 0 or self.car_dir is None:
            return
        self.media_scripts = CarMedia(self.car_dir)
        for message in self.media_scripts.issues:
            self.report(message)
        try:
            bank = load_bank(self.car_dir)
        except (OSError, ValueError, struct.error) as exc:
            self.report(f"车辆声音库：{exc}")
            bank = None
        try:
            shared = load_common_bank(self.car_dir, getattr(sim, "root", None))
        except (OSError, ValueError, struct.error) as exc:
            self.report(f"赛道声音库：{exc}")
            shared = None
        if bank is None and shared is None and not self.media_scripts.scripts:
            if not self.notice:
                self.report("此车没有可播放的声音资源")
            return
        try:
            self.device = AudioDevice(sdl)
            self.mixer = CarMixer(bank, report=self.report, shared=shared, levels=self.levels)
        except (RuntimeError, OSError, ValueError) as exc:
            self.report(f"无法打开音频设备：{exc}")
            if self.device:
                self.device.close()
                self.device = None
            return
        self.thread = threading.Thread(target=self._play, name="driving-audio", daemon=True)
        self.thread.start()

    def report(self, message):
        message = str(message)
        if message not in self._reported:
            print("driving-lab audio:", message, file=sys.stderr)
            self.notice = message
            self._reported.add(message)

    def tick(self, sim, command, camera):
        if self.thread is None or self.stopping.is_set():
            return
        inside = camera == "cockpit"
        params = audio_parameters(sim, self.skid_entry)
        # Save short impacts on the physics thread; the audio worker need not
        # observe the exact simulation tick. Small contact gaps share one scrape.
        impact_speed = getattr(sim.state, "collision_speed_mps", 0.) * 3.6
        if getattr(sim.state, "track_contact", False):
            if self.contact_hold_s <= 0 and impact_speed > 0:
                self.commands.put(("impact", impact_speed))
            self.contact_hold_s = .06
        else:
            self.contact_hold_s = max(0., self.contact_hold_s - sim.dt)
        params["scraping"] = self.contact_hold_s > 0
        self.state = (params, inside, False)
        if params["gear"] != self.last_gear:
            self.commands.put(("shift", (params["gear"] > self.last_gear, inside)))
            self.last_gear = params["gear"]
        cues = self.media_scripts.update(sim.state, command, sim.dt)
        if cues:
            self.commands.put(("media", cues))
        for issue in self.media_scripts.issues:
            self.report(issue)

    def presentation(self, camera, paused):
        params, old_inside, old_paused = self.state
        inside = camera == "cockpit"
        if (inside, paused) != (old_inside, old_paused):
            self.state = (params, inside, paused)
            self.wake.set()

    def reset(self, sim, camera):
        if self.thread is None or self.stopping.is_set():
            return
        self.media_scripts.close()
        self.media_scripts = CarMedia(self.car_dir)
        self.state = (audio_parameters(sim, self.skid_entry), camera == "cockpit", False)
        self.last_gear = self.state[0]["gear"]
        self.contact_hold_s = 0.
        self.commands.put(("reset", None))
        self.wake.set()

    def _play(self):
        dev = self.device
        playing = False
        try:
            while not self.stopping.is_set():
                params, inside, paused = self.state
                while True:
                    try:
                        kind, value = self.commands.get_nowait()
                    except queue.Empty:
                        break
                    if kind == "reset":
                        self.mixer.reset()
                        dev.ClearQueuedAudio(dev.id)
                    elif kind == "media":
                        self.mixer.media(value)
                    elif kind == "impact":
                        self.mixer.impact(value)
                    else:
                        self.mixer.shift(*value)
                if paused:
                    if playing:
                        dev.PauseAudioDevice(dev.id, 1)
                        dev.ClearQueuedAudio(dev.id)
                        playing = False
                elif dev.GetQueuedAudioSize(dev.id) < 2 * BLOCK * CHANNELS * 4:
                    block = self.mixer.render(BLOCK, params, inside)
                    dev.put(np.clip(block * self.volume, -1., 1.))
                    if not playing:
                        dev.PauseAudioDevice(dev.id, 0)
                        playing = True
                    continue
                self.wake.wait(.008)
                self.wake.clear()
        except (OSError, ValueError, RuntimeError) as exc:
            self.report(f"音频播放停止：{exc}")
            self.stopping.set()
        finally:
            dev.PauseAudioDevice(dev.id, 1)
            dev.ClearQueuedAudio(dev.id)

    def close(self):
        self.stopping.set()
        self.wake.set()
        if self.thread:
            self.thread.join()
        if self.media_scripts:
            self.media_scripts.close()
        if self.device:
            self.device.close()
