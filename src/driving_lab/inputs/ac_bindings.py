"""Translate the player's active AC controls.ini into Driving Lab defaults."""
from pathlib import Path

from driving_lab.content.csp_config import sections


# AC stores Windows virtual-key codes, even when it runs under Proton.
VK_NAMES = {
    0x08: "Backspace", 0x09: "Tab", 0x0D: "Return", 0x13: "Pause",
    0x14: "CapsLock", 0x1B: "Escape", 0x20: "Space", 0x21: "PageUp",
    0x22: "PageDown", 0x23: "End", 0x24: "Home", 0x25: "Left",
    0x26: "Up", 0x27: "Right", 0x28: "Down", 0x2C: "PrintScreen",
    0x2D: "Insert", 0x2E: "Delete",
    0x6A: "Keypad *", 0x6B: "Keypad +", 0x6D: "Keypad -",
    0x6E: "Keypad .", 0x6F: "Keypad /", 0x90: "Numlock", 0x91: "ScrollLock",
    0xBA: ";", 0xBB: "=", 0xBC: ",", 0xBD: "-", 0xBE: ".", 0xBF: "/",
    0xC0: "`", 0xDB: "[", 0xDC: "\\", 0xDD: "]", 0xDE: "'",
    **{code: chr(code) for code in (*range(0x30, 0x3A), *range(0x41, 0x5B))},
    **{0x60 + n: f"Keypad {n}" for n in range(10)},
    **{0x70 + n: f"F{n + 1}" for n in range(24)},
}
MODIFIERS = {
    "Ctrl": {0x11, 0xA2, 0xA3}, "Alt": {0x12, 0xA4, 0xA5},
    "Shift": {0x10, 0xA0, 0xA1}, "GUI": {0x5B, 0x5C},
}
# Standard SDL_GameControllerButton indices; physical joystick indices vary by device.
XINPUT_BUTTONS = {
    "A": 0, "B": 1, "X": 2, "Y": 3, "BACK": 4, "GUIDE": 5, "START": 6,
    "LEFT_THUMB": 7, "RIGHT_THUMB": 8, "LSHOULDER": 9, "RSHOULDER": 10,
    "DPAD_UP": 11, "DPAD_DOWN": 12, "DPAD_LEFT": 13, "DPAD_RIGHT": 14,
}


def _integer(value):
    value = value.strip()
    return int(value, 16 if value.lower().startswith("0x") else 10)


def _shortcut(fields, key="KEY", system=False):
    """Return an SDL key/chord, or None for an unassigned or unknown binding."""
    try:
        name = VK_NAMES.get(_integer(fields.get(key, "-1")))
        modifiers = {_integer(v) for v in fields.get("KEY_MODIFICATOR", "").split(",") if v.strip()}
    except ValueError:
        return None
    modifiers -= {-1, 0}
    if system:
        # Native system entries implicitly require Ctrl; CSP actions encode their modifiers.
        modifiers.add(0x11)
    if not name or modifiers.difference(*MODIFIERS.values()):
        return None
    prefix = [label for label, codes in MODIFIERS.items() if modifiers & codes]
    return "+".join([*prefix, name])


def read_ac_defaults(path):
    """Read current keyboard keys and X360 logical buttons, leaving device axes untouched."""
    path = Path(path)
    if not path.is_file():
        raise FileNotFoundError(path)
    ini = dict(sections(path))
    method = ini.get("HEADER", {}).get("INPUT_METHOD", "").upper()
    if method not in ("KEYBOARD", "X360", "WHEEL"):
        raise ValueError("controls.ini has no recognized INPUT_METHOD")

    # These are Driving Lab controls without a matching AC key; do not let a
    # fallback such as A for steering intercept an imported car switch.
    keys = {role: [] for role in ("forward", "reverse", "enable", "help", "neutral", "pause")}
    keyboard = ini.get("KEYBOARD", {})
    for role, field in (("left", "LEFT"), ("right", "RIGHT"), ("throttle", "GAS"), ("brake", "BRAKE")):
        if field in keyboard:
            value = _shortcut(keyboard, field)
            keys[role] = [value] if value else []

    actions = {
        "shift_up": ("GEARUP", "__EXT_GEAR_UP"), "shift_down": ("GEARDN", "__EXT_GEAR_DOWN"),
        "neutral": ("__EXT_GEAR_NEUTRAL",), "camera": ("ACTION_CHANGE_CAMERA",),
        "extra_a": ("__EXT_LIGHT_A",), "extra_c": ("__EXT_LIGHT_C",), "extra_d": ("__EXT_LIGHT_D",),
        "reset": ("RESET_RACE",), "apps": ("HIDE_APPS",), "pause": ("__EXT_SIM_PAUSE",),
    }
    buttons = {}
    for role, entries in actions.items():
        values = []
        for section in entries:
            fields = ini.get(section, {})
            value = _shortcut(fields, system=section in ("RESET_RACE", "HIDE_APPS"))
            if value and value not in values:
                values.append(value)
            if method == "X360" and "XBOXBUTTON" in fields:
                button = XINPUT_BUTTONS.get(fields["XBOXBUTTON"].upper())
                if role not in buttons or button is not None:
                    buttons[role] = button
        if values or any("KEY" in ini.get(s, {}) for s in entries):
            keys[role] = values
    # F1 cycles driving cameras independently of any configurable alternate key.
    keys["camera"] = list(dict.fromkeys(["F1", *keys.get("camera", [])]))
    if method == "X360":
        for role in ("forward", "neutral", "reverse", "enable", "extra_a", "extra_c", "extra_d"):
            buttons.setdefault(role, None)
    return {"keys": keys, "pad_buttons": buttons}
