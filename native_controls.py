"""SDL2 input, axis bindings and in-window calibration for a driving simulator."""

import ctypes as C
import ctypes.util
import glob
import json
import os
from dataclasses import asdict, dataclass
from pathlib import Path


def load_library(env, names, nix_pattern):
    candidates = [os.environ.get(env)]
    candidates.extend(ctypes.util.find_library(n) for n in names)
    candidates.extend(names)
    candidates.extend(sorted(glob.glob(nix_pattern), reverse=True))
    for name in filter(None, candidates):
        try:
            return C.CDLL(name)
        except OSError:
            continue
    raise RuntimeError(f"Could not load {names[0]}. Set {env} to its library path.")


class GUID(C.Structure):
    _fields_ = [("data", C.c_ubyte * 16)]


class SDL:
    def __init__(self, video):
        self.lib = load_library(
            "DRIVING_LAB_SDL2",
            ["SDL2", "libSDL2-2.0.so.0"],
            "/nix/store/*-sdl2-compat-*/lib/libSDL2-2.0.so.0",
        )
        i, u, p, s = C.c_int, C.c_uint32, C.c_void_p, C.c_char_p
        functions = {
            "Init": (i, u),
            "Quit": (None,),
            "GetError": (s,),
            "SetHint": (i, s, s),
            "NumJoysticks": (i,),
            "JoystickOpen": (p, i),
            "JoystickClose": (None, p),
            "JoystickName": (s, p),
            "JoystickGetGUID": (GUID, p),
            "JoystickGetAxis": (C.c_int16, p, i),
            "JoystickNumAxes": (i, p),
            "JoystickGetButton": (C.c_uint8, p, i),
            "JoystickNumButtons": (i, p),
            "JoystickUpdate": (None,),
            "JoystickInstanceID": (i, p),
            "JoystickGetDeviceInstanceID": (i, i),
            "IsGameController": (i, i),
            "GameControllerOpen": (p, i),
            "GameControllerClose": (None, p),
            "GameControllerGetAxis": (C.c_int16, p, i),
            "GameControllerGetButton": (C.c_uint8, p, i),
            "GetKeyboardState": (p, p),
            "PollEvent": (i, p),
            "PumpEvents": (None,),
            "GL_SetAttribute": (i, i, i),
            "GL_SetSwapInterval": (i, i),
            "CreateWindow": (p, s, i, i, i, i, u),
            "DestroyWindow": (None, p),
            "GL_CreateContext": (p, p),
            "GL_DeleteContext": (None, p),
            "GL_GetDrawableSize": (None, p, p, p),
            "GL_SwapWindow": (None, p),
            "GL_GetProcAddress": (p, s),
            "GetWindowFlags": (u, p),
        }
        for name, (result, *args) in functions.items():
            fn = getattr(self.lib, "SDL_" + name)
            fn.argtypes, fn.restype = args, result
            setattr(self, name, fn)
        self.SetHint(b"SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", b"0")
        if self.Init(0x2000 | 0x4000 | (0x20 if video else 0)):
            raise RuntimeError(self.error())

    def error(self):
        return (self.GetError() or b"Unknown SDL error").decode(errors="replace")


@dataclass
class Device:
    index: int
    name: str
    token: str
    axes: int
    buttons: int
    joystick: int
    controller: int


class Devices:
    def __init__(self, sdl):
        self.sdl = sdl
        self.items = {}
        self.refresh()

    def refresh(self):
        ids = {
            self.sdl.JoystickGetDeviceInstanceID(i): i
            for i in range(max(0, self.sdl.NumJoysticks()))
        }
        for iid in set(self.items) - set(ids):
            self.close_device(self.items.pop(iid))
        for iid, index in ids.items():
            if iid in self.items:
                self.items[iid].index = index
                continue
            joy = self.sdl.JoystickOpen(index)
            if not joy:
                continue
            guid = bytes(self.sdl.JoystickGetGUID(joy).data).hex()
            used = {d.token for d in self.items.values()}
            slot = 1
            while f"{guid}.{slot}" in used:
                slot += 1
            pad = (
                self.sdl.GameControllerOpen(index)
                if self.sdl.IsGameController(index)
                else None
            )
            name = (self.sdl.JoystickName(joy) or b"Joystick").decode(errors="replace")
            self.items[iid] = Device(
                index,
                name,
                f"{guid}.{slot}",
                self.sdl.JoystickNumAxes(joy),
                self.sdl.JoystickNumButtons(joy),
                joy,
                pad,
            )

    def close_device(self, d):
        if d.controller:
            self.sdl.GameControllerClose(d.controller)
        self.sdl.JoystickClose(d.joystick)

    def close(self):
        for device in self.items.values():
            self.close_device(device)
        self.items.clear()

    def lookup(self, selector):
        return next(
            (d for d in self.items.values() if selector in (d.token, str(d.index))),
            None,
        )

    def snapshot(self):
        self.sdl.JoystickUpdate()
        return {
            (d.token, a): self.sdl.JoystickGetAxis(d.joystick, a)
            for d in self.items.values()
            for a in range(d.axes)
        }

    @property
    def pad(self):
        return next((d.controller for d in self.items.values() if d.controller), None)


@dataclass
class Binding:
    device: str
    axis: int
    low: int
    high: int
    deadzone: float = 0.04
    center: float | None = None

    def validate(self, role):
        if role not in ("steer", "throttle", "brake") or self.axis < 0:
            raise ValueError(f"Unknown axis role or invalid axis: {role}")
        if self.low == self.high or not all(
            -32768 <= v <= 32767 for v in (self.low, self.high)
        ):
            raise ValueError(
                "Axis endpoints must be distinct SDL raw values in -32768..32767"
            )
        if not 0 <= self.deadzone < 1:
            raise ValueError("Deadzone must be in [0,1)")
        if self.center is not None and (
            role != "steer"
            or not min(self.low, self.high) < self.center < max(self.low, self.high)
        ):
            raise ValueError(
                "Steering center must be strictly between its two endpoints"
            )
        return self

    def value(self, role, raw):
        if role == "steer":
            middle = (
                self.center if self.center is not None else (self.low + self.high) / 2
            )
            high_side = (raw - middle) * (self.high - middle) >= 0
            v = (raw - middle) / (
                (self.high - middle) if high_side else (middle - self.low)
            )
        else:
            v = (raw - self.low) / (self.high - self.low)
        v = max(-1 if role == "steer" else 0, min(1, v))
        return (
            (1 if v >= 0 else -1) * max(0, abs(v) - self.deadzone) / (1 - self.deadzone)
        )


DEFAULT_BUTTONS = {"enable": 0, "neutral": 1, "forward": 3, "reverse": 4}


def parse_axis(text):
    role, spec = text.split("=", 1)
    fields = spec.split(":")
    if len(fields) not in (4, 5, 6):
        raise ValueError("Use ROLE=DEVICE:AXIS:LOW:HIGH[:DEADZONE[:CENTER]]")
    device, axis, low, high, *extra = fields
    b = Binding(device, int(axis), int(low), int(high), *(float(x) for x in extra))
    return role, b.validate(role)


def parse_button(text):
    role, spec = text.split("=", 1)
    device, button = spec.rsplit(":", 1)
    if role not in DEFAULT_BUTTONS or int(button) < 0:
        raise ValueError(f"Invalid button role or number: {text}")
    return role, (device, int(button))


class Inputs:
    def __init__(self, devices, args):
        self.devices = devices
        self.bindings, self.buttons = {}, {}
        self.profile = Path(args.controls).expanduser()
        if self.profile.exists():
            config = json.loads(self.profile.read_text())
            for role, b in config.get("axes", {}).items():
                self.bindings[role] = Binding(**b).validate(role)
            for role, v in config.get("buttons", {}).items():
                name, binding = parse_button(f"{role}={v[0]}:{v[1]}")
                self.buttons[name] = binding
        self.bindings.update(map(parse_axis, args.axis))
        self.buttons.update(map(parse_button, args.button))
        self.previous_buttons = set()
        self.reset()

    def reset(self):
        self.enabled = True
        self.gear = 0
        self.key_steer = self.key_gas = self.key_brake = 0.0

    def action(self, role):
        if role == "enable":
            self.enabled = not self.enabled
        else:
            self.gear = {"forward": 1, "neutral": 0, "reverse": -1}[role]

    def update_buttons(self, suppress=False):
        active = set()
        pad = self.devices.pad
        sdl = self.devices.sdl
        for role, button_index in DEFAULT_BUTTONS.items():
            if role in self.buttons:
                sel, btn = self.buttons[role]
                d = self.devices.lookup(sel)
                pressed = (
                    d and btn < d.buttons and sdl.JoystickGetButton(d.joystick, btn)
                )
            else:
                pressed = pad and sdl.GameControllerGetButton(pad, button_index)
            if pressed:
                active.add(role)
        if not suppress:
            for role in sorted(active - self.previous_buttons):
                self.action(role)
        self.previous_buttons = active

    def command(self, keys, dt, lock):
        sdl = self.devices.sdl

        def approach(current, target, rate):
            return current + max(-rate * dt, min(rate * dt, target - current))

        target = int(bool(keys[4] or keys[80])) - int(bool(keys[7] or keys[79]))
        self.key_steer = approach(self.key_steer, target, 2.5 if target else 4.5)
        self.key_gas = approach(self.key_gas, float(bool(keys[26] or keys[82])), 4.0)
        self.key_brake = approach(
            self.key_brake, float(bool(keys[22] or keys[81] or keys[44])), 7.0
        )
        hardware = {"steer": 0.0, "throttle": 0.0, "brake": 0.0}
        pad = self.devices.pad
        if pad:
            raw = sdl.GameControllerGetAxis(pad, 0)
            hardware["steer"] = Binding("", 0, 32767, -32768, 0.08, 0).value(
                "steer", raw
            )
            for role, index in [("throttle", 5), ("brake", 4)]:
                hardware[role] = max(0, sdl.GameControllerGetAxis(pad, index) / 32767)
        for role, binding in self.bindings.items():
            dev = self.devices.lookup(binding.device)
            hardware[role] = (
                binding.value(role, sdl.JoystickGetAxis(dev.joystick, binding.axis))
                if dev and binding.axis < dev.axes
                else 0.0
            )
        return {
            "steer_deg": (
                self.key_steer if abs(self.key_steer) > 0.001 else hardware["steer"]
            )
            * lock,
            "throttle": max(self.key_gas, hardware["throttle"]),
            "brake": max(self.key_brake, hardware["brake"]),
            "enabled": self.enabled,
            "gear": self.gear,
        }

    def save(self):
        self.profile.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.profile.with_name(self.profile.name + f".{os.getpid()}.tmp")
        tmp.write_text(
            json.dumps(
                {
                    "axes": {r: asdict(b) for r, b in self.bindings.items()},
                    "buttons": self.buttons,
                },
                indent=2,
            )
            + "\n"
        )
        tmp.replace(self.profile)


class Calibration:
    prompts = (
        "Center the wheel and release both pedals.",
        "Turn fully RIGHT and hold.",
        "Turn fully LEFT and hold.",
        "Press only the THROTTLE fully and hold.",
        "Release throttle, press only the BRAKE fully and hold.",
    )

    def __init__(self, controls):
        self.controls, self.stage = controls, 0
        self.base, self.learned, self.error = {}, {}, ""

    def capture(self):
        values = self.controls.devices.snapshot()
        if not values:
            self.error = "No joystick axes detected. Connect a device and try again."
            return False
        if self.stage == 0:
            self.base = values
        elif self.stage == 2:
            if self.wheel not in values:
                self.error = "Wheel disconnected. Press F2 to cancel."
                return False
            key = self.wheel
            try:
                self.learned["steer"] = Binding(
                    *key, self.right, values[key], 0.035, self.base[key]
                ).validate("steer")
            except ValueError:
                self.error = "Move the same wheel past center, fully LEFT."
                return False
        else:
            omit = {self.wheel} if self.stage > 2 else set()
            if self.stage == 4:
                b = self.learned["throttle"]
                omit.add((b.device, b.axis))
            candidates = [key for key in values if key in self.base and key not in omit]
            key = max(
                candidates, key=lambda k: abs(values[k] - self.base[k]), default=None
            )
            if key is None or abs(values[key] - self.base[key]) < 4000:
                self.error = (
                    "Too little axis travel detected. Hold the requested position."
                )
                return False
            if self.stage == 1:
                self.wheel, self.right = key, values[key]
            else:
                role = "throttle" if self.stage == 3 else "brake"
                self.learned[role] = Binding(*key, self.base[key], values[key], 0.025)
        self.stage += 1
        self.error = ""
        if self.stage == len(self.prompts):
            self.controls.bindings.update(self.learned)
            self.controls.save()
            return True
        return False


def list_devices():
    s = SDL(False)
    devices = None
    try:
        devices = Devices(s)
        if not devices.items:
            print("No SDL joystick devices detected.")
        for d in devices.items.values():
            print(
                f"{d.index}: {d.name} | {d.axes} axes, {d.buttons} buttons | {d.token}"
                + (" | mapped gamepad" if d.controller else "")
            )
    finally:
        if devices:
            devices.close()
        s.Quit()
