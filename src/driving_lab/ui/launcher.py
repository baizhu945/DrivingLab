"""Race-session launcher, asset previews and driver settings."""

from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import tkinter as tk
from tkinter import font, ttk

from PIL import Image, ImageTk

from driving_lab import APP_ICON
from driving_lab.ui.launcher_preview import library_preview
from driving_lab.tracks.track import start_locations


BASE, CARD, FIELD = "#181a1e", "#23262b", "#1c1e22"
TEXT, SOFT, EDGE = "#f1f2f4", "#b1b6be", "#3d4149"
RED, ACTIVE = "#bb333a", "#d34148"
SPAWN_NAMES = {"grid": "发车线  ·  Starting line", "pits": "维修区  ·  Pits",
               "hotlap": "飞驰圈起点  ·  Hotlap start"}


SHADOW_LABELS = {"high": "高", "low": "低", "off": "关闭"}
RENDER_SCALES = (100, 75, 50)


def selection_graphics(settings):
    shadows = settings.get("shadows")
    scale = settings.get("render_scale")
    return (shadows if shadows in tuple(SHADOW_LABELS) else "high",
            scale if scale in RENDER_SCALES else 100)


def read_selection(path):
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}
    return data if isinstance(data, dict) else {}


def selection_volume(settings):
    try:
        return min(100, max(0, int(settings.get("volume", 70))))
    except (TypeError, ValueError, OverflowError):
        return 70


def write_selection(path, selection):
    try:
        with tempfile.TemporaryDirectory(dir=path.parent) as staging:
            temporary = Path(staging) / path.name
            temporary.write_text(json.dumps(selection), encoding="utf-8")
            temporary.replace(path)
    except OSError as error:
        print(f"driving-lab: 无法保存上次选择：{error}", file=sys.stderr)


def race_theme(window):
    style = ttk.Style(window)
    style.theme_use("clam")
    window.configure(background=BASE)
    style.configure(".", background=BASE, foreground=TEXT, bordercolor=EDGE,
                    darkcolor=EDGE, lightcolor=EDGE, troughcolor=FIELD,
                    fieldbackground=FIELD, selectbackground=RED, selectforeground="white")
    style.configure("TLabel", background=BASE)
    style.configure("Card.TFrame", background=CARD)
    style.configure("Card.TLabel", background=CARD, foreground=TEXT)
    style.configure("Card.TCheckbutton", background=CARD)
    style.configure("TButton", background="#353941", padding=(10, 5), borderwidth=0)
    style.map("TButton", background=[("active", "#494e58")], foreground=[("disabled", "#858993")])
    style.configure("Compact.TButton", padding=(8, 3))
    style.configure("Launch.TButton", background=RED, foreground="white", padding=(22, 8))
    style.map("Launch.TButton", background=[("disabled", "#4c3940"), ("active", ACTIVE)])
    style.configure("TNotebook", tabmargins=(0, 0, 0, 0), borderwidth=0)
    style.configure("TNotebook.Tab", padding=(17, 7), background="#2b2e34")
    style.map("TNotebook.Tab", background=[("selected", RED), ("active", EDGE)])
    for name in ("TEntry", "TCombobox", "TSpinbox"):
        style.configure(name, fieldbackground=FIELD, foreground=TEXT, arrowcolor=TEXT)
        style.map(name, fieldbackground=[("disabled", CARD), ("readonly", FIELD)],
                  foreground=[("disabled", SOFT), ("readonly", TEXT)],
                  arrowcolor=[("disabled", SOFT)])
    style.configure("Treeview", background=FIELD, fieldbackground=FIELD,
                    stripedbackground=CARD, foreground=TEXT)
    style.map("Treeview", background=[("disabled", CARD), ("selected", RED)],
              foreground=[("disabled", SOFT), ("selected", "white")])
    style.configure("Treeview.Heading", background=CARD, foreground=TEXT)
    style.map("Treeview.Heading", background=[("active", EDGE)], foreground=[("disabled", SOFT)])
    for name, value in (("background", FIELD), ("foreground", TEXT),
                        ("selectBackground", RED), ("selectForeground", "white")):
        window.option_add(f"*TCombobox*Listbox.{name}", value)


class LibraryList:
    def __init__(self, parent, column, title, open_folder, on_select):
        self.title = title
        panel = ttk.Frame(parent, padding=10, style="Card.TFrame")
        panel.grid(row=0, column=column, sticky="nsew", padx=(0, 5) if column == 0 else (5, 0))
        panel.columnconfigure(0, weight=1)
        panel.rowconfigure(1, weight=2)
        panel.rowconfigure(2, weight=3)
        self.heading = ttk.Label(panel, text=title, style="Card.TLabel")
        self.heading.grid(row=0, column=0, sticky="w")
        ttk.Button(panel, text="打开文件夹", command=open_folder).grid(row=0, column=1, sticky="e")
        self.canvas = tk.Canvas(panel, bg=FIELD, width=1, height=142, highlightthickness=0)
        self.canvas.grid(row=1, column=0, columnspan=2, sticky="nsew", pady=(8, 6))
        self.image = self.photo = None
        self.message = ""
        self.canvas.bind("<Configure>", self.paint)
        row = ttk.Frame(panel, style="Card.TFrame")
        row.grid(row=2, column=0, columnspan=2, sticky="nsew")
        self.listbox = tk.Listbox(
            row, selectmode=tk.BROWSE, exportselection=False, activestyle="none",
            width=17, height=5, borderwidth=0, highlightthickness=1,
            highlightbackground=EDGE, highlightcolor=RED, background=FIELD,
            foreground=TEXT, selectbackground="#783239", selectforeground="white",
            font="TkDefaultFont",
        )
        self.listbox.pack(side="left", fill="both", expand=True)
        self.listbox.bind("<<ListboxSelect>>", lambda event: on_select())
        scroll = ttk.Scrollbar(row, orient="vertical", command=self.listbox.yview)
        scroll.pack(side="right", fill="y")
        self.listbox.configure(yscrollcommand=scroll.set)
        self.items = []

    def show_preview(self, image=None, message=""):
        self.image, self.message = image, message
        self.paint()

    def paint(self, event=None):
        w, h = self.canvas.winfo_width(), self.canvas.winfo_height()
        self.canvas.delete("all")
        self.photo = None
        if self.image is None:
            self.canvas.create_text(w/2, h/2, text=self.message, fill=SOFT, font="TkDefaultFont")
        elif min(w, h) > 1:
            scale = min(w / self.image.width, h / self.image.height)
            size = (max(1, round(self.image.width * scale)), max(1, round(self.image.height * scale)))
            resized = self.image.resize(size, Image.Resampling.BILINEAR)
            self.photo = ImageTk.PhotoImage(resized, master=self.canvas)
            self.canvas.create_image(w/2, h/2, image=self.photo)

    def selection(self):
        indices = self.listbox.curselection()
        return self.items[indices[0]] if indices else None

    def set_items(self, items, preferred):
        self.items = list(items)
        self.heading.configure(text=f"{self.title}   /   {len(self.items)}")
        self.listbox.delete(0, "end")
        index = next((i for i, item in enumerate(self.items) if item.key), 0)
        for i, item in enumerate(self.items):
            self.listbox.insert("end", item.label)
            if item.key == preferred:
                index = i
        if self.items:
            self.listbox.selection_set(index)
            self.listbox.activate(index)
            self.listbox.see(index)


def choose_content(library, start, preferred=None, *, session_start=None, controls_path=None, environment_locked=False):
    """Return the newly loaded simulation, or None after closing the launcher."""
    from driving_lab.ui.bindings_ui import build_bindings_page
    from driving_lab.ui.environment_ui import EnvironmentPage
    from driving_lab.ui.garage_setup import build_setup_page
    from driving_lab.ui.session_pages import AppsPage, LapsPage

    try:
        window = tk.Tk(className="DrivingLab")
    except tk.TclError as error:
        raise RuntimeError(f"无法打开图形选择窗口：{error}") from error
    window.iconphoto(True, tk.PhotoImage(master=window, file=str(APP_ICON)).subsample(4))
    window.title("Driving Lab · 赛前准备")
    screen_w, screen_h = window.winfo_screenwidth(), window.winfo_screenheight()
    window.minsize(min(600, screen_w), min(440, screen_h))
    window.geometry(f"{min(980, screen_w - 20)}x{min(690, screen_h - 50)}")
    race_theme(window)
    body = ttk.Frame(window, padding=(16, 12))
    body.pack(fill="both", expand=True)
    body.columnconfigure(0, weight=1)
    body.rowconfigure(1, weight=1)
    masthead = ttk.Frame(body)
    masthead.grid(row=0, column=0, sticky="ew", pady=(0, 10))
    title_font = font.Font(font="TkDefaultFont")
    title_font.configure(size=17, weight="bold")
    tk.Frame(masthead, width=4, background=RED).pack(side="left", fill="y", padx=(0, 9))
    ttk.Label(masthead, text="Driving Lab", font=title_font).pack(side="left")
    book = ttk.Notebook(body)
    book.grid(row=1, column=0, sticky="nsew")
    session = ttk.Frame(book, padding=(0, 10, 0, 0))
    book.add(session, text="驾驶")
    environment = None
    if session_start and not environment_locked:
        environment = ttk.Frame(book, padding=12)
        book.add(environment, text="环境")
    controls = ttk.Frame(book, padding=8)
    setup = ttk.Frame(book, padding=8)
    plugins = ttk.Frame(book, padding=12)
    history = ttk.Frame(book, padding=12)
    for page, title in ((controls, "按键绑定"), (setup, "车辆调校"), (plugins, "插件"), (history, "圈速记录")):
        book.add(page, text=title)
    setup_page = build_setup_page(setup, library)
    controls_ready = False
    profile_path = Path(controls_path or library.root / "controls.json")
    driving_hint = tk.StringVar()

    def show_driving_keys():
        from driving_lab.inputs.native_controls import keyboard_bindings, linked_defaults, read_profile
        try:
            keys = keyboard_bindings(read_profile(profile_path), linked_defaults(profile_path))
        except (ValueError, OSError) as error:
            driving_hint.set(f"无法读取驾驶键位：{error}")
            return
        arrows = {"Up": "↑", "Down": "↓", "Left": "←", "Right": "→"}
        def first(names):
            return arrows.get(names[0], names[0]) if names else "未绑定"
        drive = first(keys["shift_up"] or keys["forward"])
        brake, gas = first(keys["brake"]), first(keys["throttle"])
        hint = f"起步    挂前进挡 {drive}    ·    油门 {gas}    ·    制动 {brake}"
        car = cars.selection()
        if car and car.mesh and (car.mesh.parent / "data/script.lua").is_file():
            hint += f"\n若车辆要求 R2D：按住制动 {brake}，点按 Extra A（{first(keys['extra_a'])}）后再加速。"
        driving_hint.set(hint)

    def show_page(event=None):
        nonlocal controls_ready
        if book.select() == str(controls) and not controls_ready:
            build_bindings_page(controls, controls_path or library.root / "controls.json")
            controls_ready = True
        elif book.select() == str(plugins):
            apps_page.refresh()
        elif book.select() == str(history):
            laps_page.refresh()
        elif book.select() == str(session):
            show_driving_keys()

    book.bind("<<NotebookTabChanged>>", show_page)
    session.columnconfigure((0, 1), weight=1, uniform="model")
    session.rowconfigure(0, weight=1)
    status = tk.StringVar()
    prefs_path = library.root / "selection.json"
    initial = read_selection(prefs_path)
    if preferred:
        initial.update(preferred)
    environment_page = EnvironmentPage(environment, initial.get("environment")) if environment is not None else None
    saved_volume = selection_volume(initial)
    volume = tk.DoubleVar(value=saved_volume)
    saved_shadows, saved_scale = selection_graphics(initial)
    last_spawn = initial.get("spawn", "grid")
    result = None

    def notice(message):
        message = " ".join(message.split())
        status.set(message if len(message) <= 145 else message[:144] + "…")

    def open_folder(directory):
        try:
            directory.mkdir(parents=True, exist_ok=True)
            if sys.platform == "win32":
                os.startfile(directory.absolute())
                return
            process = subprocess.Popen(["xdg-open", str(directory.absolute())])
        except OSError as error:
            notice(f"无法打开文件夹：{error}")
            return

        def poll():
            code = process.poll()
            if code is None:
                window.after(500, poll)
            elif code:
                notice(f"请用文件管理器打开 {directory}")
        window.after(200, poll)

    cars = LibraryList(session, 0, "车辆", lambda: open_folder(library.cars_dir), lambda: selected("car"))
    tracks = LibraryList(session, 1, "赛道", lambda: open_folder(library.tracks_dir), lambda: selected("track"))
    panels = {"car": cars, "track": tracks}
    apps_page = AppsPage(plugins, library, open_folder)
    laps_page = LapsPage(history, library, lambda: (cars.selection(), tracks.selection()))
    options = ttk.Frame(session, padding=(0, 10, 0, 0))
    options.grid(row=1, column=0, columnspan=2, sticky="ew")
    ttk.Label(options, text="起始位置").pack(side="left", padx=(0, 10))
    spawn = ttk.Combobox(options, state="readonly", width=24)
    spawn.pack(side="left")
    ttk.Label(options, text="车辆音量").pack(side="left", padx=(18, 6))
    volume_label = ttk.Label(options, text=f"{saved_volume}%", width=5)
    ttk.Scale(options, from_=0, to=100, length=108, variable=volume,
              command=lambda v: volume_label.configure(text=f"{round(float(v))}%")).pack(side="left")
    volume_label.pack(side="left", padx=(4, 0))
    graphics = ttk.Frame(session)
    graphics.grid(row=2, column=0, columnspan=2, sticky="ew")
    ttk.Label(graphics, text="3D 渲染比例").pack(side="left", padx=(0, 8))
    scale_box = ttk.Combobox(graphics, state="readonly", width=7, values=[f"{n}%" for n in RENDER_SCALES])
    scale_box.current(RENDER_SCALES.index(saved_scale))
    scale_box.pack(side="left")
    ttk.Label(graphics, text="动态阴影").pack(side="left", padx=(18, 8))
    shadow_box = ttk.Combobox(graphics, state="readonly", width=7, values=list(SHADOW_LABELS.values()))
    shadow_box.current(tuple(SHADOW_LABELS).index(saved_shadows))
    shadow_box.pack(side="left")
    if environment_page is not None:
        ttk.Button(graphics, textvariable=environment_page.summary, style="Compact.TButton",
                   command=lambda: book.select(environment)).pack(side="right", padx=(8, 0))
    elif environment_locked:
        ttk.Label(graphics, text="环境 · 命令行指定").pack(side="right", padx=(8, 0))
    ttk.Label(session, textvariable=driving_hint, justify="left", wraplength=680).grid(
        row=3, column=0, columnspan=2, sticky="w", pady=(6, 0))
    available_spawns = []

    def changed_spawn(event):
        nonlocal last_spawn
        if spawn.current() >= 0:
            last_spawn = available_spawns[spawn.current()]

    spawn.bind("<<ComboboxSelected>>", changed_spawn)
    status_label = ttk.Label(body, textvariable=status, foreground="#f3b8b8", wraplength=650)
    status_label.grid(row=2, column=0, sticky="ew", pady=(4, 0))
    status_label.bind("<Configure>", lambda e: status_label.configure(wraplength=max(160, e.width - 2)))
    actions = ttk.Frame(body)
    actions.grid(row=3, column=0, sticky="ew", pady=(6, 0))
    actions.columnconfigure(2, weight=1)
    pool = ThreadPoolExecutor(max_workers=3, thread_name_prefix="model-preview")
    jobs = {}
    current = {}
    poll_after = None

    def schedule(name, function, *args):
        old = jobs.pop(name, None)
        if old:
            old.cancel()
        jobs[name] = pool.submit(function, *args)

    def selected(kind, force=False):
        item = panels[kind].selection()
        if item is None or (not force and item == current.get(kind)):
            return
        current[kind] = item
        notice("")
        panels[kind].show_preview(message="载入预览…")
        schedule(kind, library_preview, kind, item, library)
        if kind == "track":
            available_spawns.clear()
            spawn.configure(values=(), state="disabled")
            spawn.set("正在读取起点…")
            launch_button.state(["disabled"])
            schedule("locations", start_locations, item.track_dir)
        else:
            setup_page.select_car(item)
            show_driving_keys()

    def poll_jobs():
        nonlocal poll_after
        for name, future in list(jobs.items()):
            if not future.done():
                continue
            jobs.pop(name)
            try:
                value = future.result()
            except MemoryError:
                raise
            except Exception as error:
                # Other image decoders and malformed third-party files may raise
                # their own exception types. Keep the rest of the garage usable.
                value = None
                if name == "locations":
                    notice(f"无法读取赛道起点：{error}")
            if name == "locations":
                available_spawns[:] = [key for key in SPAWN_NAMES if key in (value or {})]
                if available_spawns:
                    spawn.configure(values=[SPAWN_NAMES[k] for k in available_spawns], state="readonly")
                    spawn.current(available_spawns.index(last_spawn) if last_spawn in available_spawns else 0)
                    launch_button.state(["!disabled"])
                else:
                    spawn.set("没有可用起点")
            else:
                panels[name].show_preview(value, "暂无模组预览")
        poll_after = window.after(60, poll_jobs)

    def current_keys():
        return {kind: panel.selection().key for kind, panel in panels.items()
                if len(panel.items) > 1 and panel.selection() is not None}

    def refresh(event=None):
        keys = current_keys() if cars.items or tracks.items else initial
        try:
            car_items, track_items = library.scan()
        except OSError as error:
            notice(f"无法读取模型库：{error}")
            return
        for kind, items in (("car", car_items), ("track", track_items)):
            panels[kind].set_items(items, keys.get(kind))
            selected(kind, force=True)
        if library.issues:
            issues_button.configure(text=f"查看扫描提示（{len(library.issues)}）")
            issues_button.grid()
        else:
            issues_button.grid_remove()

    def show_issues():
        dialog = tk.Toplevel(window)
        dialog.title("模型库扫描提示")
        dialog.transient(window)
        frame = ttk.Frame(dialog, padding=12)
        frame.pack(fill="both", expand=True)
        details = tk.Text(frame, wrap="word", width=62, height=13, font="TkDefaultFont",
                          background=FIELD, foreground=TEXT, borderwidth=0)
        scroll = ttk.Scrollbar(frame, command=details.yview)
        details.configure(yscrollcommand=scroll.set)
        scroll.pack(side="right", fill="y")
        details.pack(fill="both", expand=True)
        details.insert("end", "\n\n".join(library.issues))
        details.configure(state="disabled")
        dialog.bind("<Escape>", lambda event: dialog.destroy())

    def launch(event=None):
        nonlocal result
        car, track = cars.selection(), tracks.selection()
        index = spawn.current()
        if car is None or track is None or index < 0 or index >= len(available_spawns):
            notice("请选择车辆、赛道和有效的起始位置。")
            return
        where = available_spawns[index]
        weather = None
        if environment_page is not None:
            try:
                weather = environment_page.selection()
            except ValueError:
                book.select(environment)
                return
        status.set("正在载入驾驶会话…")
        window.configure(cursor="watch")
        window.update_idletasks()
        try:
            if session_start:
                result = session_start(car, track, where, setup_page.vehicle_config(), weather)
            else:
                result = start(car, track)
        except MemoryError:
            raise
        except Exception as error:
            notice(f"加载失败，请检查模型或重新选择。{error}")
            return
        finally:
            window.configure(cursor="")
        shadows = tuple(SHADOW_LABELS)[shadow_box.current()]
        scale = RENDER_SCALES[scale_box.current()]
        level = round(volume.get())
        if hasattr(result, "args"):
            result.args.volume = level
            result.args.shadows = shadows
            result.args.render_scale = scale
        selection = dict(current_keys(), spawn=where, volume=level, shadows=shadows, render_scale=scale)
        if weather is not None:
            selection["environment"] = weather.to_selection()
        elif "environment" in initial:
            selection["environment"] = initial["environment"]
        write_selection(prefs_path, selection)
        window.destroy()

    def refresh_current(event=None):
        if book.select() == str(plugins):
            apps_page.refresh()
        elif book.select() == str(history):
            laps_page.refresh()
        else:
            refresh()

    ttk.Button(actions, text="刷新列表", command=refresh_current).grid(row=0, column=0)
    issues_button = ttk.Button(actions, command=show_issues)
    issues_button.grid(row=0, column=1, padx=6)
    issues_button.grid_remove()
    launch_button = ttk.Button(actions, text="开始驾驶", style="Launch.TButton", command=launch)
    launch_button.grid(row=0, column=3)
    for panel in panels.values():
        panel.listbox.bind("<Return>", launch)
    launch_button.bind("<Return>", launch)
    window.bind("<F5>", refresh_current)
    window.bind("<Escape>", lambda event: window.destroy())
    try:
        refresh()
        poll_jobs()
        cars.listbox.focus_set()
        window.mainloop()
    finally:
        if poll_after is not None:
            window.after_cancel(poll_after)
        pool.shutdown(wait=False, cancel_futures=True)
    return result
