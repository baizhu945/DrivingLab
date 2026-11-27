"""Edit the controls profile shared by the launcher and SDL driving session."""

import ctypes as C
import struct
from dataclasses import asdict
import math
from pathlib import Path
from types import SimpleNamespace
import tkinter as tk
from tkinter import ttk
from driving_lab.inputs.native_controls import (button_bindings, canonical_key_name, control_label, hat_control, HAT_NAMES)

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


def axis_calibration(dialog, body, message, devices, axes, changed):
    """Capture raw points with either known physical degrees or gamepad travel."""
    options = ttk.Frame(body)
    options.pack(anchor="w", fill="x", pady=(0, 10))
    methods = ("实测左右转角", "输入驱动总行程", "手柄摇杆")
    method = ttk.Combobox(options, values=methods, state="readonly", width=18)
    method.grid(row=0, column=1, sticky="w")
    method.current(0)
    ttk.Label(options, text="校准方式").grid(row=0, column=0, sticky="w", padx=(0, 8))
    angle_label = ttk.Label(options)
    angle_label.grid(row=1, column=0, sticky="w", padx=(0, 8))
    degrees = tk.StringVar(master=options)
    entry = ttk.Entry(options, textvariable=degrees, width=12)
    entry.grid(row=1, column=1, sticky="w")
    pedals = tk.BooleanVar(master=options, value=not all(k in axes for k in ("throttle", "brake")))
    pedal_option = ttk.Checkbutton(options, text="同时校准油门和制动", variable=pedals)
    pedal_option.grid(row=2, column=0, columnspan=2, sticky="w")
    instructions = (
        "选择一个能准确转到的单侧角度，例如四分之一圈为 90°。",
        "填写基座驱动当前启用的左右总行程（度）。例如左右各 450°，填写 900。",
        "摇杆打满时，车辆转向达到该车的单侧限位。",
    )
    def choose_method(event=None):
        index = method.current()
        angle_label.configure(text=("单侧参考角（度）", "基座总行程（度）", "")[index])
        degrees.set(("90", "", "")[index])
        entry.configure(state="disabled" if index == 2 else "normal")
        message.set(instructions[index] + "\n先将方向盘或摇杆回正，松开踏板。")
    method.bind("<<ComboboxSelected>>", choose_method)
    choose_method()

    draft = SimpleNamespace(devices=devices, bindings={}, save=lambda: None)
    wizard = None
    prompts = ()
    def sample():
        nonlocal wizard, prompts
        if wizard is None or wizard.stage == 0:
            index = method.current()
            try:
                reference = None
                if index != 2:
                    reference = float(degrees.get()) / (2 if index == 1 else 1)
                    if not math.isfinite(reference) or reference <= 0:
                        raise ValueError
            except ValueError:
                message.set("请输入大于零的有效角度。")
                return
            wizard = Calibration(draft, reference, full_travel=index != 0, include_pedals=pedals.get())
            turn = "打满" if index != 0 else f"转 {reference:g}°"
            prompts = ("回正并松开踏板。", f"从正中向右{turn}并保持。", f"从正中向左{turn}并保持。",
                       "踩满油门，保持制动松开。", "松开油门，踩满制动。")
        devices.sdl.PumpEvents()
        devices.refresh()
        if wizard.capture():
            axes.update({key: asdict(value) for key, value in draft.bindings.items()})
            changed("axes")
            dialog.destroy()
        else:
            if wizard.stage:
                options.pack_forget()
            message.set(f"{wizard.stage + 1} / {len(wizard.prompts)}   {prompts[wizard.stage]}\n{wizard.error}")
    ttk.Button(body, text="采集当前位置", command=sample).pack(side="left")


def capture_button(dialog, body, message, devices, role, buttons, pad_map, on_bind):
    """Learn raw edges from every wheel and switch panel; allow direct selection by number."""
    sdl = devices.sdl
    form = ttk.Frame(body)
    form.pack(fill="x", pady=(0, 8))
    ttk.Label(form, text="输入设备").grid(row=0, column=0, sticky="w")
    devices_box = ttk.Combobox(form, state="readonly", width=42)
    devices_box.grid(row=0, column=1, padx=(6, 0), pady=2)
    ttk.Label(form, text="手动选择").grid(row=1, column=0, sticky="w")
    controls_box = ttk.Combobox(form, state="readonly", width=42)
    controls_box.grid(row=1, column=1, padx=(6, 0), pady=2)
    tokens, controls = [], []
    pending = None

    def accept(token, control, move=False):
        nonlocal pending
        device = devices.lookup(token)
        if device is None:
            message.set("设备已断开，请重新连接。")
            return
        conflicts = []
        for other in DEVICE_ACTIONS:
            binding = buttons[other] if other in buttons else devices.default_pad_button(other, pad_map)
            if (other != role and binding and binding[1] == control
                    and devices.lookup(binding[0]) is device):
                conflicts.append(other)
        if conflicts and not move:
            pending = (token, control)
            names = "、".join(LABELS[k] for k in conflicts)
            message.set(f"{device.name} 的{control_label(control)}已用于「{names}」。")
            replace_button.grid()
            return
        for other in conflicts:
            buttons[other] = None
        buttons[role] = [device.token, control]
        on_bind(device.name, control)
        dialog.destroy()

    def choose_device(event=None):
        controls.clear()
        selector = devices_box.current()
        device = devices.lookup(tokens[selector]) if selector >= 0 else None
        if device:
            controls.extend(range(device.buttons))
            controls.extend(hat_control(h, direction) for h in range(len(device.hats)) for direction in HAT_NAMES)
        controls_box.configure(values=tuple(map(control_label, controls)))
        controls_box.set("")
        if controls:
            controls_box.current(0)

    def choose_button():
        index, number = devices_box.current(), controls_box.current()
        if index >= 0 and number >= 0:
            accept(tokens[index], controls[number])

    def refresh_devices():
        catalog = list(devices.items.values())
        selected_token = tokens[devices_box.current()] if devices_box.current() >= 0 else None
        tokens[:] = [d.token for d in catalog]
        devices_box.configure(values=[f"{d.index}: {d.name}  ·  {d.buttons} 键 / {len(d.hats)} 方向帽"
                                      for d in catalog])
        devices_box.set("")
        if tokens:
            devices_box.current(tokens.index(selected_token) if selected_token in tokens else 0)
        choose_device()
        if not catalog:
            message.set("等待连接输入设备…")
        elif not any(d.buttons or d.hats for d in catalog):
            message.set("所连接的设备仅报告轴。若基座发出键盘快捷键，请使用「绑定键盘」。")
        else:
            message.set("按下基座或手柄按钮、转动编码器或拨动方向帽，也可在下方手动选择。")

    devices_box.bind("<<ComboboxSelected>>", choose_device)
    ttk.Button(form, text="使用所选输入", command=choose_button).grid(row=2, column=1, sticky="w")
    replace_button = ttk.Button(form, text="改绑到此操作", command=lambda: accept(*pending, move=True))
    replace_button.grid(row=3, column=1, sticky="w")
    replace_button.grid_remove()
    event = C.create_string_buffer(64)
    # Ignore already held switches and stale events from opening the device.
    while sdl.PollEvent(event):
        kind, = struct.unpack_from("=I", event.raw)
        devices.button_edges(kind, event.raw)
    devices.refresh()
    refresh_devices()
    previous = devices.held_buttons()

    def poll():
        nonlocal previous
        candidates = []
        while sdl.PollEvent(event):
            kind, = struct.unpack_from("=I", event.raw)
            if kind in (0x605, 0x606):  # SDL_JOYDEVICEADDED / REMOVED
                devices.refresh()
                refresh_devices()
            for device, control, down in devices.button_edges(kind, event.raw):
                source = (device.token, control)
                if down:
                    if source not in previous:
                        candidates.append(source)
                    previous.add(source)
                else:
                    previous.discard(source)
        now = devices.held_buttons()
        candidates.extend(now - previous)
        previous = now
        if candidates:
            accept(*candidates[0])
        if dialog.winfo_exists():
            dialog.after(20, poll)
    dialog.after(20, poll)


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
        buttons = button_bindings(profile)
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
            binding = buttons.get(role)
            if binding:
                device = f"{control_label(binding[1])} · {binding[0][-6:]}"
            elif role not in buttons and role in pad_map:
                device = f"标准手柄 {PAD_NAMES[pad_map[role]]}"
            elif role in ("left", "right", "throttle", "brake"):
                axis_role = "steer" if role in ("left", "right") else role
                device = ("已校准轴" if axis_role in axes else
                          {"left": "左摇杆", "right": "左摇杆", "throttle": "RT / R2", "brake": "LT / L2"}[role])
            else:
                device = "未绑定"
            values = (" / ".join(keys[role]) or "未绑定", device)
            if table.exists(role):
                table.item(role, values=values)
            else:
                table.insert("", "end", iid=role, text=LABELS[role], values=values)
        steer = axes.get("steer")
        if not steer:
            summary = "标准手柄映射"
        elif steer.get("reference_degrees") is not None:
            summary = f"方向盘按实际角度 · 单侧采样 {steer['reference_degrees']:g}°"
        else:
            summary = "方向按车辆量程缩放 · 基座可重新校准为实际角度"
        axis_info.set(summary)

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
        content = ttk.Frame(body)
        content.pack(fill="x")
        ttk.Button(body, text="取消", command=dialog.destroy).pack(side="right")
        dialog.bind("<Escape>", lambda event: dialog.destroy())
        dialog.grab_set()
        dialog.focus_set()
        return dialog, content, message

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
            status.set("请选择要绑定的驾驶操作。")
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
            axis_calibration(dialog, body, message, devices, axes, changed)
            return

        def bound(device_name, control):
            changed("buttons")
            status.set(f"「{LABELS[role]}」已绑定 {device_name} · {control_label(control)}，请保存。")
        capture_button(dialog, body, message, devices, role, buttons, pad_map, bound)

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
