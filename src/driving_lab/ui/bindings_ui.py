"""Edit the controls profile shared by the launcher and SDL driving session."""

from dataclasses import asdict
from pathlib import Path
from types import SimpleNamespace
import tkinter as tk
from tkinter import ttk
from driving_lab.inputs.native_controls import canonical_key_name

from driving_lab.inputs.native_controls import (Calibration, DEFAULT_KEYS, DEVICE_ACTIONS,
                             Devices, RESERVED_KEYS, SDL, keyboard_bindings, read_profile,
                             update_profile, linked_defaults, pad_bindings)


LABELS = {
    "shift_up": "升挡", "shift_down": "降挡",
    "left": "左转", "right": "右转", "throttle": "油门", "brake": "制动",
    "enable": "驱动使能", "forward": "前进挡", "neutral": "空挡", "reverse": "倒挡",
    "extra_a": "模组开关 A", "extra_c": "模组开关 C", "extra_d": "模组开关 D",
    "camera": "切换驾驶视角", "pause": "暂停 / 继续", "reset": "重置车辆",
    "apps": "显示 / 隐藏插件", "help": "驾驶帮助",
}
PAD_NAMES = ("A / ×", "B / ○", "X / □", "Y / △", "Back / Create", "Guide", "Start / Options",
             "LS", "RS", "LB", "RB", "D-pad ↑", "D-pad ↓", "D-pad ←", "D-pad →")
TK_KEYS = {
    "space": "Space", "Return": "Return", "BackSpace": "Backspace", "Delete": "Delete",
    "Prior": "PageUp", "Next": "PageDown", "Shift_L": "Left Shift", "Shift_R": "Right Shift",
    "Control_L": "Left Ctrl", "Control_R": "Right Ctrl", "Alt_L": "Left Alt", "Alt_R": "Right Alt",
    "KP_Enter": "Keypad Enter", "KP_Add": "Keypad +", "KP_Subtract": "Keypad -",
    "KP_Multiply": "Keypad *", "KP_Divide": "Keypad /", "KP_Decimal": "Keypad .",
    "Super_L": "Left GUI", "Super_R": "Right GUI",
    **{f"KP_{n}": f"Keypad {n}" for n in range(10)},
}
NAMED_KEYS = {"Up", "Down", "Left", "Right", "Home", "End", "Insert", "Tab", "Escape",
              *(f"F{n}" for n in range(1, 25))}
TK_MODIFIER_KEYS = {"Control_L", "Control_R", "Alt_L", "Alt_R", "Shift_L", "Shift_R",
                    "Super_L", "Super_R"}


def captured_name(event):
    name = event.keysym
    if name in TK_KEYS:
        key = TK_KEYS[name]
    elif name in NAMED_KEYS:
        key = name
    elif len(name) == 1 and name.isascii() and name.isalnum():
        key = name.upper()
    elif len(event.char) == 1 and event.char in "-=,.;/[]\\'`":
        key = event.char
    else:
        return None
    if name in TK_MODIFIER_KEYS:
        return key
    state = getattr(event, "state", 0)
    modifiers = [label for label, bit in (("Ctrl", 4), ("Alt", 8), ("Shift", 1), ("GUI", 64)) if state & bit]
    return "+".join([*modifiers, key])


def bind_key(keys, role, name):
    if not name or name in RESERVED_KEYS:
        raise ValueError("Esc 和 F2 为保留按键，请选择其他键。")
    name = canonical_key_name(name)
    for other, names in keys.items():
        if other != role and any(canonical_key_name(k).casefold() == name.casefold() for k in names):
            raise ValueError(f"{name} 已用于「{LABELS[other]}」，请先清除原绑定。")
    keys[role] = [name]


def build_bindings_page(parent, controls_path):
    page = ttk.Frame(parent, padding=12)
    page.pack(fill="both", expand=True)
    path = Path(controls_path).expanduser()
    status = tk.StringVar(master=page)
    try:
        profile = read_profile(path)
        source = linked_defaults(path)
        keys = keyboard_bindings(profile, source)
        pad_map = pad_bindings(source)
        buttons = dict(profile.get("buttons", {}))
        axes = dict(profile.get("axes", {}))
    except (ValueError, OSError, TypeError) as error:
        ttk.Label(page, text=f"控制配置读取失败：{error}", wraplength=540).pack(anchor="w")
        return page
    dirty = set()
    page.columnconfigure(0, weight=1)
    page.rowconfigure(0, weight=1)
    table = ttk.Treeview(page, columns=("key", "button"), selectmode="browse", height=8)
    table.heading("#0", text="驾驶操作", anchor="w")
    table.heading("key", text="键盘", anchor="w")
    table.heading("button", text="手柄 / 方向盘按键", anchor="w")
    table.column("#0", width=135)
    table.column("key", width=135)
    table.column("button", width=155)
    table.grid(row=0, column=0, sticky="nsew")
    scroll = ttk.Scrollbar(page, orient="vertical", command=table.yview)
    scroll.grid(row=0, column=1, sticky="ns")
    table.configure(yscrollcommand=scroll.set)
    action_bar = ttk.Frame(page)
    action_bar.grid(row=1, column=0, columnspan=2, sticky="ew", pady=(8, 4))
    axis_info = tk.StringVar(master=page)
    axis_bar = ttk.Frame(page)
    axis_bar.grid(row=2, column=0, columnspan=2, sticky="ew", pady=4)
    ttk.Label(axis_bar, textvariable=axis_info).pack(side="left", padx=(0, 8))
    footer = ttk.Frame(page)
    footer.grid(row=3, column=0, columnspan=2, sticky="ew", pady=(6, 0))
    ttk.Label(footer, textvariable=status, wraplength=400).pack(side="left", fill="x", expand=True)

    def redraw():
        for role in DEFAULT_KEYS:
            device = "—"
            if role in DEVICE_ACTIONS:
                binding = buttons.get(role)
                if binding:
                    device = f"按钮 {binding[1]} · {binding[0][-6:]}"
                elif role not in buttons and role in pad_map:
                    device = f"标准手柄 {PAD_NAMES[pad_map[role]]}"
                else:
                    device = "未绑定"
            elif role in ("left", "right", "throttle", "brake") and not axes:
                device = {"left": "左摇杆", "right": "左摇杆", "throttle": "RT / R2", "brake": "LT / L2"}[role]
            values = (" / ".join(keys[role]) or "未绑定", device)
            if table.exists(role):
                table.item(role, values=values)
            else:
                table.insert("", "end", iid=role, text=LABELS[role], values=values)
        axis_info.set("方向盘与踏板  ·  " + ("已校准 " + str(len(axes)) + " 轴" if axes else "标准手柄映射"))

    def selected():
        selection = table.selection()
        return selection[0] if selection else None

    def changed(section):
        dirty.add(section)
        redraw()
        status.set("更改待保存。")

    def capture_dialog(title):
        dialog = tk.Toplevel(page)
        dialog.title(title)
        dialog.transient(page.winfo_toplevel())
        dialog.resizable(False, False)
        body = ttk.Frame(dialog, padding=16)
        body.pack(fill="both", expand=True)
        message = tk.StringVar(master=body)
        ttk.Label(body, textvariable=message, wraplength=420).pack(anchor="w", pady=(0, 10))
        ttk.Button(body, text="取消", command=dialog.destroy).pack(side="right")
        dialog.bind("<Escape>", lambda event: dialog.destroy())
        dialog.grab_set()
        dialog.focus_set()
        return dialog, body, message

    def capture_key(event=None):
        role = selected()
        if role is None:
            return
        dialog, _, message = capture_dialog(LABELS[role] + " · 键盘")
        message.set("按下用于「" + LABELS[role] + "」的键或组合键。")
        pending = None

        def capture(event):
            if event.keysym == "Escape":
                dialog.destroy()
                return "break"
            name = captured_name(event)
            if not name:
                message.set("无法识别这个键，请按单个字母、数字、方向键或功能键。")
                return "break"
            try:
                bind_key(keys, role, name)
            except ValueError as error:
                message.set(str(error))
                return "break"
            changed("keys")
            dialog.destroy()
            return "break"

        def pressed(event):
            nonlocal pending
            if event.keysym in TK_MODIFIER_KEYS:
                pending = event.keysym
                message.set("继续按主键组成快捷键，或单独松开以绑定修饰键。")
                return "break"
            pending = None
            return capture(event)

        def released(event):
            if pending == event.keysym:
                return capture(event)

        dialog.bind("<KeyPress>", pressed)
        dialog.bind("<KeyRelease>", released)

    def hardware_dialog(calibrate):
        role = selected()
        if not calibrate and role not in DEVICE_ACTIONS:
            status.set("此操作支持键盘绑定。")
            return
        try:
            sdl = SDL(False, background_input=True)
        except RuntimeError as error:
            status.set(str(error))
            return
        devices = Devices(sdl)
        dialog, body, message = capture_dialog("方向盘与踏板校准" if calibrate else LABELS[role] + " · 外设")
        def close_devices(event):
            if event.widget is dialog:
                devices.close()
                sdl.Quit()
        dialog.bind("<Destroy>", close_devices)
        if calibrate:
            draft = SimpleNamespace(devices=devices, bindings={}, save=lambda: None)
            wizard = Calibration(draft)
            prompts = ("方向盘回正并松开踏板。", "将方向盘向右打满并保持。",
                       "将方向盘向左打满并保持。", "踩满油门，保持制动松开。",
                       "松开油门，踩满制动。")
            message.set("1 / 5   " + prompts[0])
            def sample():
                sdl.PumpEvents()
                devices.refresh()
                if wizard.capture():
                    axes.update({key: asdict(value) for key, value in draft.bindings.items()})
                    changed("axes")
                    dialog.destroy()
                else:
                    message.set(f"{wizard.stage + 1} / 5   {prompts[wizard.stage]}\n{wizard.error}")
            ttk.Button(body, text="采集当前位置", command=sample).pack(side="left")
            return

        message.set("请按下方向盘或手柄上的一个按钮。")
        def snapshot():
            sdl.PumpEvents()
            devices.refresh()
            sdl.JoystickUpdate()
            return {(dev.token, i) for dev in devices.items.values() for i in range(dev.buttons)
                    if sdl.JoystickGetButton(dev.joystick, i)}
        previous = snapshot()

        def poll():
            nonlocal previous
            now = snapshot()
            new = sorted(now - previous)
            previous = now
            if len(new) == 1:
                token, button = new[0]
                duplicate = None
                for other in DEVICE_ACTIONS:
                    binding = (buttons[other] if other in buttons
                               else devices.default_pad_button(other, pad_map))
                    if other != role and binding and tuple(binding) == new[0]:
                        duplicate = other
                        break
                if duplicate:
                    message.set(f"该按钮已用于「{LABELS[duplicate]}」，请换一个，或先清除原绑定。")
                else:
                    buttons[role] = [token, button]
                    changed("buttons")
                    dialog.destroy()
                    return
            dialog.after(45, poll)
        dialog.after(45, poll)

    def clear(section):
        role = selected()
        if role is None:
            return
        if section == "keys":
            keys[role] = []
        elif role in DEVICE_ACTIONS:
            buttons[role] = None
        else:
            return
        changed(section)

    def defaults():
        nonlocal source, pad_map
        source = linked_defaults(path)
        keys.update(keyboard_bindings({}, source))
        pad_map = pad_bindings(source)
        buttons.clear()
        axes.clear()
        dirty.update(("keys", "buttons"))
        changed("axes")

    def save():
        base_keys = keyboard_bindings({}, source)
        stored_keys = {k: v for k, v in keys.items() if v != base_keys[k]} if source else keys
        sections = {"keys": stored_keys, "axes": axes, "buttons": buttons}
        try:
            if dirty:
                update_profile(path, {section: sections[section] for section in dirty})
        except (OSError, ValueError) as error:
            status.set(f"保存失败：{error}")
            return
        dirty.clear()
        status.set("已保存，下次进入驾驶窗口时生效。")

    for label, callback in (
        ("绑定键盘", capture_key), ("清除键盘", lambda: clear("keys")),
        ("绑定外设按钮", lambda: hardware_dialog(False)), ("清除外设按钮", lambda: clear("buttons")),
    ):
        ttk.Button(action_bar, text=label, command=callback).pack(side="left", padx=(0, 4))
    ttk.Button(axis_bar, text="校准轴", command=lambda: hardware_dialog(True)).pack(side="left")
    ttk.Button(footer, text="保存", command=save).pack(side="right")
    ttk.Button(footer, text="恢复默认", command=defaults).pack(side="right", padx=4)
    table.bind("<Double-Button-1>", capture_key)
    redraw()
    if source:
        status.set("默认键位来自本机神力科莎的控制配置。")
    table.selection_set("left")
    return page
