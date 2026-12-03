"""SDL2 input, axis bindings and in-window calibration for a driving simulator."""

import ctypes as C
import ctypes.util
import sys
import glob
import json
import math
import os
import tempfile
import struct
from dataclasses import asdict, dataclass, field
from pathlib import Path


def load_library(env, names, nix_pattern):
    def candidates():
        yield os.environ.get(env)
        yield from (ctypes.util.find_library(n) for n in names)
        yield from names
        yield from sorted(glob.glob(nix_pattern), reverse=True)
    for name in filter(None, candidates()):
        try:
            return C.CDLL(name)
        except OSError:
            continue
    raise RuntimeError(f"Could not load {names[0]}. Set {env} to its library path.")


class GUID(C.Structure):
    _fields_ = [("data", C.c_ubyte * 16)]


class ControllerButtonBinding(C.Structure):
    # SDL_GameControllerButtonBind: the payload is a button/axis or a (hat, mask) pair.
    _fields_ = [("kind", C.c_int), ("index", C.c_int), ("mask", C.c_int)]


class SDL:
    def __init__(self, video, background_input=False):
        self.lib = load_library(
            "DRIVING_LAB_SDL2",
            ["SDL2.dll"] if sys.platform == "win32" else ["SDL2", "libSDL2-2.0.so.0"],
            "/nix/store/*-sdl2-compat-*/lib/libSDL2-2.0.so.0",
        )
        i, u, p, s = C.c_int, C.c_uint32, C.c_void_p, C.c_char_p
        functions = {
            "SetMainReady": (None,),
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
            "JoystickNumHats": (i, p),
            "JoystickGetHat": (C.c_uint8, p, i),
            "JoystickUpdate": (None,),
            "JoystickInstanceID": (i, p),
            "JoystickGetDeviceInstanceID": (i, i),
            "IsGameController": (i, i),
            "GameControllerOpen": (p, i),
            "GameControllerClose": (None, p),
            "GameControllerGetAxis": (C.c_int16, p, i),
            "GameControllerGetBindForButton": (ControllerButtonBinding, p, i),
            "GameControllerGetButton": (C.c_uint8, p, i),
            "GetKeyFromName": (C.c_int32, s),
            "GetScancodeFromKey": (i, C.c_int32),
            "GetScancodeFromName": (i, s),
            "GetKeyboardState": (p, p),
            "PollEvent": (i, p),
            "PumpEvents": (None,),
            "GL_SetAttribute": (i, i, i),
            "GL_SetSwapInterval": (i, i),
            "CreateWindow": (p, s, i, i, i, i, u),
            "SetWindowIcon": (None, p, p),
            "CreateRGBSurfaceFrom": (p, p, i, i, i, i, u, u, u, u),
            "FreeSurface": (None, p),
            "DestroyWindow": (None, p),
            "GL_CreateContext": (p, p),
            "GL_DeleteContext": (None, p),
            "GL_GetDrawableSize": (None, p, p, p),
            "GL_SwapWindow": (None, p),
            "GL_GetProcAddress": (p, s),
            "GetWindowFlags": (u, p),
            "GetWindowSize": (None, p, p, p),
            "StartTextInput": (None,),
            "StopTextInput": (None,),
            "GetClipboardText": (p,),
            "free": (None, p),
        }
        for name, (result, *args) in functions.items():
            fn = getattr(self.lib, "SDL_" + name)
            fn.argtypes, fn.restype = args, result
            setattr(self, name, fn)
        self.SetMainReady()
        self.SetHint(b"SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", b"1" if background_input else b"0")
        if self.Init(0x2000 | 0x4000 | (0x20 if video else 0)):
            raise RuntimeError(self.error())

    def clipboard_text(self):
        pointer = self.GetClipboardText()
        if not pointer:
            return ""
        try:
            return C.string_at(pointer).decode("utf-8", errors="replace")
        finally:
            self.free(pointer)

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
    hats: list[int] = field(default_factory=list)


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
                [self.sdl.JoystickGetHat(joy, h) for h in range(self.sdl.JoystickNumHats(joy))],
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

    def button_edges(self, kind, raw):
        """Translate a raw SDL joystick event into physical button/POV transitions."""
        if kind not in (JOY_BUTTON_DOWN, JOY_BUTTON_UP, JOY_HAT):
            return ()
        instance, number, value = struct.unpack_from("=iBB", raw, 8)
        device = self.items.get(instance)
        if device is None:
            return ()
        if kind != JOY_HAT:
            return ((device, number, kind == JOY_BUTTON_DOWN),)
        if number >= len(device.hats):
            return ()
        old = device.hats[number]
        device.hats[number] = value
        if old == value:
            return ()
        edges = []
        if old in HAT_NAMES:
            edges.append((device, hat_control(number, old), False))
        if value in HAT_NAMES:
            edges.append((device, hat_control(number, value), True))
        return edges

    def held_buttons(self):
        """Physical snapshot used when starting capture and for devices without edge events."""
        result = set()
        for device in self.items.values():
            result.update((device.token, n) for n in range(device.buttons)
                          if self.sdl.JoystickGetButton(device.joystick, n))
            for n in range(len(device.hats)):
                direction = self.sdl.JoystickGetHat(device.joystick, n)
                if direction in HAT_NAMES:
                    result.add((device.token, hat_control(n, direction)))
        return result

    def button_down(self, device, control):
        if isinstance(control, int):
            return control < device.buttons and bool(self.sdl.JoystickGetButton(device.joystick, control))
        index, direction = hat_parts(control)
        return index < len(device.hats) and self.sdl.JoystickGetHat(device.joystick, index) == direction

    def default_pad_button(self, role, pad_map=None):
        mapping = DEFAULT_BUTTONS if pad_map is None else pad_map
        if role in mapping:
            dev = next((d for d in self.items.values() if d.controller), None)
            if dev:
                binding = self.sdl.GameControllerGetBindForButton(dev.controller, mapping[role])
                if binding.kind == 1:  # SDL_CONTROLLER_BINDTYPE_BUTTON
                    return dev.token, binding.index
                if binding.kind == 3 and binding.mask in HAT_NAMES:  # SDL_CONTROLLER_BINDTYPE_HAT
                    return dev.token, hat_control(binding.index, binding.mask)
        return None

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
    # Wheel angle at each sampled point, measured from the centre. A missing
    # reference preserves proportional steering for old profiles and gamepads.
    reference_degrees: float | None = None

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
        if self.reference_degrees is not None and (
            role != "steer" or not isinstance(self.reference_degrees, (float, int))
            or not math.isfinite(self.reference_degrees) or self.reference_degrees <= 0
        ):
            raise ValueError("Steering reference must be a positive, finite angle in degrees")
        return self

    def _steer_fraction(self, raw):
        middle = self.center if self.center is not None else (self.low + self.high) / 2
        left = (raw - middle) * (self.high - middle) >= 0
        return (raw - middle) / ((self.high - middle) if left else (middle - self.low))

    def steer_degrees(self, raw, car_lock):
        if self.reference_degrees is None:
            return self.value("steer", raw) * car_lock
        # Extrapolate beyond the sampled angle, independently on each side.
        # A centre dead band suppresses jitter without rescaling the rest of the travel.
        fraction = self._steer_fraction(raw)
        if abs(fraction) <= self.deadzone:
            return 0.
        return max(-car_lock, min(car_lock, fraction * self.reference_degrees))

    def value(self, role, raw):
        if role == "steer":
            v = self._steer_fraction(raw)
        else:
            v = (raw - self.low) / (self.high - self.low)
        v = max(-1 if role == "steer" else 0, min(1, v))
        return (
            (1 if v >= 0 else -1) * max(0, abs(v) - self.deadzone) / (1 - self.deadzone)
        )


# Values are SDL key names; profiles stay readable and can hold multiple aliases.
DEFAULT_KEYS = {
    "left": ("A", "Left"), "right": ("D", "Right"),
    "throttle": ("W", "Up"), "brake": ("S", "Down", "Space"),
    "enable": ("E",), "forward": ("F",), "neutral": ("N",), "reverse": ("B",),
    "shift_up": (), "shift_down": (),
    "extra_a": ("Y",), "extra_c": ("C",), "extra_d": ("V",),
    "camera": ("F1", "Tab"), "pause": ("P",), "reset": ("R",),
    "apps": ("F3",), "help": ("H",),
}
EXTRA_ACTIONS = ("extra_a", "extra_c", "extra_d")
DEFAULT_BUTTONS = {"enable": 0, "neutral": 1, "forward": 3, "reverse": 4}
DRIVE_ACTIONS = (*DEFAULT_BUTTONS, *EXTRA_ACTIONS, "shift_up", "shift_down")
DEVICE_ACTIONS = tuple(DEFAULT_KEYS)
JOY_HAT, JOY_BUTTON_DOWN, JOY_BUTTON_UP = 0x602, 0x603, 0x604
PAD_BUTTON_DOWN, PAD_BUTTON_UP = 0x651, 0x652
BUTTON_EVENTS = (JOY_HAT, JOY_BUTTON_DOWN, JOY_BUTTON_UP, PAD_BUTTON_DOWN, PAD_BUTTON_UP)
HAT_NAMES = {1: "↑", 3: "↗", 2: "→", 6: "↘", 4: "↓", 12: "↙", 8: "←", 9: "↖"}


def hat_control(index, direction):
    return f"hat{index}.{direction}"


def hat_parts(control):
    prefix, dot, direction = control.partition(".")
    if not (dot and prefix.startswith("hat") and prefix[3:].isascii() and prefix[3:].isdigit()
            and direction.isascii() and direction.isdigit() and int(direction) in HAT_NAMES):
        raise ValueError(f"无效的方向帽绑定：{control}")
    return int(prefix[3:]), int(direction)


def control_label(control):
    if isinstance(control, int):
        return f"按钮 {control + 1}"
    index, direction = hat_parts(control)
    return f"方向帽 {index + 1} {HAT_NAMES[direction]}"

RESERVED_KEYS = {"Escape", "F2"}

# SDL modifier masks and their left/right physical scancodes. Lock states never
# change a binding. Keep a modifier usable as a single key for pedal mappings.
KEY_MODIFIERS = {
    "Ctrl": (0x00c0, 224, 228), "Alt": (0x0300, 226, 230),
    "Shift": (0x0003, 225, 229), "GUI": (0x0c00, 227, 231),
}
MODIFIER_PREFIX = {name.casefold(): group for name, (group, _, _) in KEY_MODIFIERS.items()}
MODIFIER_KEY = {code: group for group, left, right in KEY_MODIFIERS.values() for code in (left, right)}


def split_key_name(name):
    """Split modifier prefixes while keeping SDL names such as 'Keypad +' intact."""
    key = name.strip()
    mask = 0
    while "+" in key:
        prefix, _, rest = key.partition("+")
        group = MODIFIER_PREFIX.get(prefix.strip().casefold())
        if group is None:
            break
        if mask & group:
            raise ValueError(f"重复的修饰键：{name}")
        mask |= group
        key = rest.strip()
    if not key or key.casefold() in ("escape", "f2"):
        raise ValueError(f"缺少主键或使用了保留按键：{name}")
    return key, mask


def canonical_key_name(name):
    key, mask = split_key_name(name)
    return "+".join([m for m, (bits, _, _) in KEY_MODIFIERS.items() if mask & bits] + [key])


def read_profile(path):
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
    except FileNotFoundError:
        return {}
    if not isinstance(data, dict):
        raise ValueError("控制配置必须是 JSON 对象")
    return data


def update_profile(path, sections):
    """Merge changed sections under a lock; readers see either complete generation."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.with_name(path.name + ".lock").open("a+b") as lock:
        if sys.platform == "win32":
            import msvcrt
            lock.seek(0)
            # Locking past EOF is supported. Closing this handle releases the byte.
            msvcrt.locking(lock.fileno(), msvcrt.LK_LOCK, 1)
        else:
            import fcntl
            fcntl.flock(lock, fcntl.LOCK_EX)
        data = read_profile(path)
        data.update(sections)
        if "keys" in sections:
            data["keys_version"] = 2
        with tempfile.TemporaryDirectory(dir=path.parent) as directory:
            tmp = Path(directory) / "controls.json"
            tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
            tmp.replace(path)


def linked_defaults(profile):
    from driving_lab.inputs.ac_bindings import read_ac_defaults
    from driving_lab.session_conditions import ac_config_file
    root = Path(profile).expanduser().parent
    source = root / "ac-controls.ini"
    if not source.is_file() and sys.platform == "win32":
        source = ac_config_file(root, "controls.ini")
    return read_ac_defaults(source) if source.is_file() else {}


def pad_bindings(defaults):
    imported = defaults.get("pad_buttons", {})
    taken = set(imported.values())
    result = {role: button for role, button in DEFAULT_BUTTONS.items()
              if role not in imported and button not in taken}
    result.update({role: button for role, button in imported.items()
                   if role in DEVICE_ACTIONS and button is not None})
    return result


def keyboard_bindings(config, defaults=None):
    overrides = config.get("keys", {})
    if not isinstance(overrides, dict):
        raise ValueError("keys 应为动作到按键列表的映射")
    # Preserve any chosen shortcut from profiles written before the apps panel.
    if "apps" not in overrides and "record" in overrides:
        overrides = dict(overrides, apps=overrides["record"])
    result = {}
    used = set()
    imported = (defaults or {}).get("keys", {})
    legacy = not defaults and config.get("keys_version", 1) == 1
    # An explicit local override takes priority over the linked AC defaults,
    # including when AC later assigns a local shortcut to a different role.
    priority = lambda role: 0 if role in overrides else 1 if role in imported else 2
    for role in sorted(DEFAULT_KEYS, key=priority):
        fallback = imported.get(role, DEFAULT_KEYS[role])
        if role == "camera" and legacy:
            fallback = ("Tab",)
        keys = overrides.get(role, list(fallback))
        if not isinstance(keys, list) or any(not isinstance(k, str) or not k for k in keys):
            raise ValueError(f"无效的按键列表：{role}")
        keys = [canonical_key_name(k) for k in keys]
        if defaults and role not in overrides:
            keys = [k for k in keys if k.casefold() not in used]
        canonical = {k.casefold() for k in keys}
        if len(canonical) != len(keys) or used & canonical or canonical & {"escape", "f2"}:
            raise ValueError(f"重复绑定或保留按键：{role}")
        used.update(canonical)
        result[role] = list(keys)
    # Older editors saved the entire keymap, including the original Tab default.
    # Keep both that shortcut and any explicit assignment of F1 to another action.
    if legacy and result["camera"] == ["Tab"] and "f1" not in used:
        result["camera"].insert(0, "F1")
    return result


def parse_axis(text):
    role, spec = text.split("=", 1)
    fields = spec.split(":")
    if len(fields) not in (4, 5, 6, 7):
        raise ValueError("Use ROLE=DEVICE:AXIS:LOW:HIGH[:DEADZONE[:CENTER[:REFERENCE_DEG]]]")
    device, axis, low, high, *extra = fields
    b = Binding(device, int(axis), int(low), int(high), *(float(x) for x in extra))
    return role, b.validate(role)


def parse_button(text):
    role, spec = text.split("=", 1)
    device, button = spec.rsplit(":", 1)
    if role not in DEVICE_ACTIONS or not device:
        raise ValueError(f"Invalid button role or device: {text}")
    if button.startswith("hat"):
        control = hat_control(*hat_parts(button))
    else:
        control = int(button)
        if control < 0:
            raise ValueError(f"Invalid button number: {text}")
    return role, (device, control)



def button_bindings(config):
    raw = config.get("buttons", {})
    if not isinstance(raw, dict):
        raise ValueError("buttons 应为驾驶动作到外设输入的映射")
    result = {}
    for role, entry in raw.items():
        if role not in DEVICE_ACTIONS:
            raise ValueError(f"未知的驾驶操作：{role}")
        if entry is None:
            result[role] = None
        elif isinstance(entry, (tuple, list)) and len(entry) == 2:
            _, result[role] = parse_button(f"{role}={entry[0]}:{entry[1]}")
        else:
            raise ValueError(f"无效的外设按钮绑定：{role}")
    return result


class Inputs:
    def __init__(self, devices, args):
        self.devices = devices
        self.bindings, self.buttons = {}, {}
        self.profile = Path(args.controls).expanduser()
        config = read_profile(self.profile)
        self.defaults = linked_defaults(self.profile)
        self.pad_map = pad_bindings(self.defaults)
        self.key_names = keyboard_bindings(config, self.defaults)
        self.max_forward_gears = 1
        self.key_codes = {}
        self.key_actions = {}
        self.chord_actions = {}
        self.chord_bases = set()
        for role, names in self.key_names.items():
            codes = []
            for name in names:
                base, modifiers = split_key_name(name)
                encoded = base.encode("utf-8")
                symbol = devices.sdl.GetKeyFromName(encoded)
                # A display-less SDL session may lack a keyboard layout.
                code = devices.sdl.GetScancodeFromKey(symbol) or devices.sdl.GetScancodeFromName(encoded)
                if not 0 < code < 512 or (code, modifiers) in self.chord_actions or code in (41, 59):
                    raise ValueError(f"未知或重复的按键：{name}")
                self.chord_actions[code, modifiers] = role
                if modifiers:
                    self.chord_bases.add(code)
                else:
                    self.key_actions[code] = role
                codes.append((code, modifiers))
            self.key_codes[role] = codes
        for role, b in config.get("axes", {}).items():
            self.bindings[role] = Binding(**b).validate(role)
        self.buttons = button_bindings(config)
        self.bindings.update(map(parse_axis, args.axis))
        self.buttons.update(map(parse_button, args.button))
        self.cli_buttons = dict(map(parse_button, args.button))
        self.previous_buttons = set()
        self.reset()

    def reset(self):
        self.enabled = True
        self.gear = 0
        self.manual_gear = None
        self.extras = dict.fromkeys(EXTRA_ACTIONS, False)
        self.key_steer = self.key_gas = self.key_brake = 0.0

    def action(self, role):
        if role == "enable":
            self.enabled = not self.enabled
        elif role in self.extras:
            self.extras[role] = not self.extras[role]
        elif role in ("shift_up", "shift_down"):
            current = self.gear if self.manual_gear is None else self.manual_gear
            step = 1 if role == "shift_up" else -1
            self.manual_gear = min(self.max_forward_gears, max(-1, current + step))
            self.gear = min(1, self.manual_gear)
        else:
            self.manual_gear = None
            self.gear = {"forward": 1, "neutral": 0, "reverse": -1}[role]

    def button_event(self, kind, raw):
        """Consume queued press/release pairs in SDL order, including short encoder pulses."""
        transitions = []
        if kind in (PAD_BUTTON_DOWN, PAD_BUTTON_UP):
            instance, button = struct.unpack_from("=iB", raw, 8)
            device = self.devices.items.get(instance)
            if device and device.controller and device.controller == self.devices.pad:
                transitions.extend((role, kind == PAD_BUTTON_DOWN) for role, n in self.pad_map.items()
                                   if role not in self.buttons and n == button)
        else:
            for device, control, down in self.devices.button_edges(kind, raw):
                for role, binding in self.buttons.items():
                    if binding and binding[0] in (device.token, str(device.index)) and binding[1] == control:
                        transitions.append((role, down))
        presses = []
        for role, down in transitions:
            if down:
                if role not in self.previous_buttons:
                    presses.append(role)
                self.previous_buttons.add(role)
            else:
                self.previous_buttons.discard(role)
        return presses

    def poll_button_presses(self):
        active = set()
        pad = self.devices.pad
        for role in DEVICE_ACTIONS:
            if role in self.buttons:
                binding = self.buttons[role]
                if binding:
                    device = self.devices.lookup(binding[0])
                    if device and self.devices.button_down(device, binding[1]):
                        active.add(role)
            elif role in self.pad_map and pad and self.devices.sdl.GameControllerGetButton(pad, self.pad_map[role]):
                active.add(role)
        pressed = active - self.previous_buttons
        self.previous_buttons = active
        return pressed

    def update_buttons(self, suppress=False):
        pressed = self.poll_button_presses()
        if not suppress:
            for role in sorted(pressed.intersection(DRIVE_ACTIONS)):
                self.action(role)
        return pressed

    def key_action(self, code, sdl_modifiers):
        mask = sum(bits for bits, left, right in KEY_MODIFIERS.values()
                   if sdl_modifiers & bits and code not in (left, right))
        return self.chord_actions.get((code, mask))

    def command(self, keys, dt, lock):
        sdl = self.devices.sdl

        def approach(current, target, rate):
            return current + max(-rate * dt, min(rate * dt, target - current))

        modifiers = sum(bits for bits, left, right in KEY_MODIFIERS.values() if keys[left] or keys[right])

        def pressed(role):
            if role in self.previous_buttons:
                return True
            for code, required in self.key_codes[role]:
                if not keys[code]:
                    continue
                # Keep a held pedal or steering key active while a different
                # key performs a chord. Shared base keys still match exactly.
                if code not in self.chord_bases or (modifiers & ~MODIFIER_KEY.get(code, 0)) == required:
                    return True
            return False

        target = int(pressed("left")) - int(pressed("right"))
        self.key_steer = approach(self.key_steer, target, 2.5 if target else 4.5)
        self.key_gas = approach(self.key_gas, float(pressed("throttle")), 4.0)
        self.key_brake = approach(
            self.key_brake, float(pressed("brake")), 7.0
        )
        hardware = {"steer": 0.0, "throttle": 0.0, "brake": 0.0}
        pad = self.devices.pad
        if pad:
            raw = sdl.GameControllerGetAxis(pad, 0)
            hardware["steer"] = Binding("", 0, 32767, -32768, 0.08, 0).steer_degrees(raw, lock)
            for role, index in [("throttle", 5), ("brake", 4)]:
                hardware[role] = max(0, sdl.GameControllerGetAxis(pad, index) / 32767)
        for role, binding in self.bindings.items():
            dev = self.devices.lookup(binding.device)
            hardware[role] = 0.
            if dev and binding.axis < dev.axes:
                raw = sdl.JoystickGetAxis(dev.joystick, binding.axis)
                hardware[role] = binding.steer_degrees(raw, lock) if role == "steer" else binding.value(role, raw)
        return {
            **self.extras,
            "steer_deg": self.key_steer * lock if abs(self.key_steer) > 0.001 else hardware["steer"],
            "throttle": max(self.key_gas, hardware["throttle"]),
            "brake": max(self.key_brake, hardware["brake"]),
            "enabled": self.enabled,
            "gear": self.gear,
            "manual_gear": self.manual_gear,
        }

    def save(self):
        updates = {"axes": {role: asdict(b) for role, b in self.bindings.items()}}
        if self.cli_buttons:
            updates["buttons"] = self.buttons
        update_profile(self.profile, updates)


class Calibration:
    def __init__(self, controls, reference_degrees=90., full_travel=False, include_pedals=True):
        self.controls, self.stage = controls, 0
        self.base, self.learned, self.error = {}, {}, ""
        self.reference_degrees = reference_degrees
        turn = "fully" if full_travel or reference_degrees is None else f"{reference_degrees:g} degrees"
        self.prompts = (
            "Center the wheel and release both pedals.",
            f"From center, turn {turn} RIGHT and hold.",
            f"From center, turn {turn} LEFT and hold.",
        )
        if include_pedals:
            self.prompts += ("Press only the THROTTLE fully and hold.", "Release throttle, press only the BRAKE fully and hold.")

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
            if abs(values[key] - self.base[key]) < 256:
                self.error = "Too little LEFT steering travel detected."
                return False
            try:
                self.learned["steer"] = Binding(
                    *key, self.right, values[key], 0. if self.reference_degrees is not None else .035,
                    self.base[key], self.reference_degrees
                ).validate("steer")
            except ValueError:
                self.error = "Move the same wheel past center to the requested LEFT position."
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
            minimum_travel = 256 if self.stage == 1 else 4000
            if key is None or abs(values[key] - self.base[key]) < minimum_travel:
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
                f"{d.index}: {d.name} | {d.axes} axes, {d.buttons} buttons, {len(d.hats)} hats | {d.token}"
                + (" | mapped gamepad" if d.controller else "")
            )
    finally:
        if devices:
            devices.close()
        s.Quit()
