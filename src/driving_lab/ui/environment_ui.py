"""Environment controls for the pre-drive launcher."""

from dataclasses import replace
import math
import tkinter as tk
from tkinter import ttk

from driving_lab.session_conditions import ENVIRONMENT_LIMITS, EnvironmentSettings


FIELD_OPTIONS = (
    ("ambient_c", "气温", "°C", 1.),
    ("road_c", "路面温度", "°C", 1.),
    ("wind_speed_kmh", "风速", "km/h", 1.),
    ("wind_direction_deg", "风向", "°", 5.),
)


class EnvironmentPage:
    def __init__(self, page, settings):
        initial = EnvironmentSettings.from_selection(settings)
        self.last_valid = initial
        self.mode = tk.StringVar(master=page, value=initial.mode)
        self.auto_road = tk.BooleanVar(master=page, value=initial.road_c is None)
        self.summary = tk.StringVar(master=page)
        self.feedback = tk.StringVar(master=page)
        self.inputs = {}
        self.readouts = {}
        self.editors = {}

        choices = ttk.Frame(page)
        choices.pack(anchor="w", pady=(0, 8))
        for value, title in (("ideal", "理想"), ("custom", "自定义"), ("import", "沿用匹配的 AC 会话")):
            ttk.Radiobutton(choices, text=title, variable=self.mode, value=value).pack(side="left", padx=(0, 14))

        form = ttk.Frame(page, padding=(12, 7), style="Card.TFrame")
        form.pack(fill="x")
        for row, (key, label, unit, step) in enumerate(FIELD_OPTIONS):
            low, high = ENVIRONMENT_LIMITS[key]
            value = getattr(initial, key)
            self.inputs[key] = tk.StringVar(master=page, value="" if value is None else f"{value:g}")
            self.readouts[key] = tk.StringVar(master=page)
            ttk.Label(form, text=label, style="Card.TLabel").grid(row=row, column=0, sticky="w", padx=(0, 16), pady=2)
            self.editors[key] = ttk.Spinbox(form, from_=low, to=high, increment=step, width=9,
                                            textvariable=self.inputs[key], wrap=key == "wind_direction_deg")
            self.editors[key].grid(row=row, column=1, sticky="w", pady=2)
            ttk.Label(form, text=unit, style="Card.TLabel").grid(row=row, column=2, sticky="w", padx=(7, 13))
        self.road_toggle = ttk.Checkbutton(form, text="自动估算", variable=self.auto_road, style="Card.TCheckbutton")
        self.road_toggle.grid(row=1, column=3, sticky="w")
        self.wind_hint = ttk.Label(form, text="风速按 AC 面板填写。物理风速按实测换算。风向 0°→−Z，90°→+X。",
                                   style="Card.TLabel", wraplength=440)
        self.wind_hint.grid(row=4, column=0, columnspan=4, sticky="w", pady=(6, 0))
        self.feedback_label = ttk.Label(page, textvariable=self.feedback, wraplength=480)
        self.feedback_label.pack(anchor="w", pady=(5, 0))

        self.mode.trace_add("write", self.refresh)
        self.auto_road.trace_add("write", self.road_mode_changed)
        for value in self.inputs.values():
            value.trace_add("write", self.refresh)
        self.refresh()

    def road_mode_changed(self, *_):
        if not self.auto_road.get() and not self.inputs["road_c"].get():
            self.inputs["road_c"].set(self.readouts["road_c"].get() or f"{self.last_valid.road_temperature_c:g}")
        self.refresh()

    def selection(self):
        mode = self.mode.get()
        if mode != "custom":
            return replace(self.last_valid, mode=mode)
        values = {}
        for key, label, unit, _ in FIELD_OPTIONS:
            if key == "road_c" and self.auto_road.get():
                values[key] = None
                continue
            low, high = ENVIRONMENT_LIMITS[key]
            try:
                value = float(self.inputs[key].get())
            except ValueError:
                value = math.nan
            if not low <= value <= high:
                raise ValueError(f"{label}请输入 {low:g} 至 {high:g} {unit} 之间的数值。")
            values[key] = value
        self.last_valid = EnvironmentSettings(mode=mode, **values)
        return self.last_valid

    def refresh(self, *_):
        mode = self.mode.get()
        custom = mode == "custom"
        for widget in (self.road_toggle, self.wind_hint):
            if custom:
                widget.grid()
            else:
                widget.grid_remove()
        try:
            settings = self.selection()
        except ValueError as error:
            settings = None
            self.feedback_label.configure(foreground="#f3b8b8")
            self.feedback.set(str(error))
            self.summary.set("环境设置 · 检查输入")
        else:
            self.feedback_label.configure(foreground="")
            if mode == "import":
                self.feedback.set("读取匹配的 AC 会话。没有匹配会话时使用理想条件。")
                self.summary.set("环境设置 · 沿用 AC")
            elif mode == "ideal":
                settings = EnvironmentSettings(mode="ideal")
                self.feedback.set("")
                self.summary.set(f"环境 · 理想 {settings.ambient_c:g} °C / 0 km/h")
            else:
                self.feedback.set("")
                self.summary.set(f"环境 · {settings.ambient_c:g} °C / {settings.wind_speed_kmh:g} km/h")

        for key, *_ in FIELD_OPTIONS:
            enabled = custom and (key != "road_c" or not self.auto_road.get())
            readout = ""
            if mode == "import":
                readout = "—"
            elif settings is not None:
                value = settings.road_temperature_c if key == "road_c" else getattr(settings, key)
                readout = f"{value:g}"
            self.readouts[key].set(readout)
            state = "normal" if enabled else "disabled"
            editor = self.editors[key]
            if str(editor.cget("state")) != state:
                editor.configure(state=state, textvariable=self.inputs[key] if enabled else self.readouts[key])
