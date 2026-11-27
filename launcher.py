"""Native launcher for a writable Driving Lab content library."""

import json
from pathlib import Path
import subprocess
import sys
import tempfile
import tkinter as tk
from tkinter import font, ttk


def read_selection(path):
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}
    return data if isinstance(data, dict) else {}


def write_selection(path, selection):
    try:
        with tempfile.TemporaryDirectory(dir=path.parent) as staging:
            temporary = Path(staging) / path.name
            temporary.write_text(json.dumps(selection), encoding="utf-8")
            temporary.replace(path)
    except OSError as error:
        print(f"driving-lab: 无法保存上次选择：{error}", file=sys.stderr)


class LibraryList:
    def __init__(self, parent, column, title, open_folder):
        panel = ttk.Frame(parent, padding=12, style="Card.TFrame")
        panel.grid(row=0, column=column, sticky="nsew", padx=(0, 6) if column == 0 else (6, 0))
        panel.columnconfigure(0, weight=1)
        panel.rowconfigure(1, weight=1)
        ttk.Label(panel, text=title, style="Card.TLabel").grid(row=0, column=0, sticky="w")
        ttk.Button(panel, text="打开文件夹", command=open_folder).grid(row=0, column=1, columnspan=2, sticky="e")
        self.listbox = tk.Listbox(
            panel, selectmode=tk.BROWSE, exportselection=False, activestyle="dotbox",
            width=22, height=8, borderwidth=0, highlightthickness=1,
            highlightbackground="#d3dcd6", highlightcolor="#286349",
            background="#ffffff", foreground="#182d24", selectbackground="#d9eadd",
            selectforeground="#153e2b", font="TkDefaultFont",
        )
        self.listbox.grid(row=1, column=0, columnspan=2, pady=(10, 0), sticky="nsew")
        scrollbar = ttk.Scrollbar(panel, orient="vertical", command=self.listbox.yview)
        scrollbar.grid(row=1, column=2, pady=(10, 0), sticky="ns")
        self.listbox.configure(yscrollcommand=scrollbar.set)
        self.items = []

    def selection(self):
        indices = self.listbox.curselection()
        return self.items[indices[0]] if indices else None

    def set_items(self, items, preferred):
        self.items = list(items)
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


def choose_content(library, start, preferred=None):
    """Return start(selected_car, selected_track) on success, or None on cancel."""
    try:
        window = tk.Tk(className="DrivingLab")
    except tk.TclError as error:
        raise RuntimeError(f"无法打开图形选择窗口：{error}") from error
    window.title("Driving Lab · 选择车辆与赛道")
    window.minsize(560, 360)
    window.geometry("720x440")
    style = ttk.Style(window)
    style.theme_use("clam")
    title_font = font.Font(font="TkDefaultFont")
    title_font.configure(size=17, weight="bold")
    style.configure("TFrame", background="#f2f5f1")
    style.configure("TLabel", background="#f2f5f1", foreground="#20352b")
    style.configure("Card.TFrame", background="white")
    style.configure("Card.TLabel", background="white", foreground="#20352b")
    style.configure("TButton", padding=(10, 5))
    style.configure("Launch.TButton", background="#285c45", foreground="white", padding=(17, 7))
    style.map("Launch.TButton", background=[("active", "#1b4834")])
    body = ttk.Frame(window, padding=(18, 16))
    body.pack(fill="both", expand=True)
    body.columnconfigure(0, weight=1)
    body.rowconfigure(2, weight=1)
    ttk.Label(body, text="选择车辆与赛道", font=title_font).grid(row=0, column=0, sticky="w")
    ttk.Label(body, text="将解压后的模型放入对应文件夹，然后刷新列表。").grid(
        row=1, column=0, sticky="w", pady=(3, 12)
    )
    lists = ttk.Frame(body)
    lists.grid(row=2, column=0, sticky="nsew")
    lists.columnconfigure((0, 1), weight=1, uniform="model")
    lists.rowconfigure(0, weight=1)
    status = tk.StringVar()

    def notice(message):
        message = " ".join(message.split())
        status.set(message if len(message) <= 160 else message[:159] + "…")

    def open_folder(directory):
        try:
            directory.mkdir(parents=True, exist_ok=True)
            process = subprocess.Popen(["xdg-open", str(directory.absolute())])
        except OSError as error:
            notice(f"无法打开文件夹：{error}")
            return

        def poll():
            code = process.poll()
            if code is None:
                window.after(500, poll)
            elif code != 0:
                notice(f"请用文件管理器打开 {directory}")

        window.after(200, poll)

    cars = LibraryList(lists, 0, "车辆", lambda: open_folder(library.cars_dir))
    tracks = LibraryList(lists, 1, "赛道", lambda: open_folder(library.tracks_dir))
    panels = {"car": cars, "track": tracks}
    prefs_path = library.root / "selection.json"
    initial = read_selection(prefs_path)
    if preferred:
        initial.update(preferred)
    result = None

    def current_keys():
        # An automatic choice of the sole built-in item should not override
        # the first model that the user adds to an empty library.
        return {
            kind: panel.selection().key for kind, panel in panels.items()
            if len(panel.items) > 1 and panel.selection() is not None
        }

    def refresh(event=None):
        keys = current_keys() if cars.items or tracks.items else initial
        try:
            car_items, track_items = library.scan()
        except OSError as error:
            notice(f"无法读取模型库：{error}")
            return
        cars.set_items(car_items, keys.get("car"))
        tracks.set_items(track_items, keys.get("track"))
        status.set("")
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
        details = tk.Text(frame, wrap="word", width=62, height=13, font="TkDefaultFont")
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
        if car is None or track is None:
            status.set("请选择一辆车和一条赛道。")
            return
        status.set("正在加载所选模型…")
        window.configure(cursor="watch")
        window.update_idletasks()
        try:
            result = start(car, track)
        except MemoryError:
            raise
        except Exception as error:
            notice(f"加载失败，请检查模型或重新选择。{error}")
            return
        finally:
            window.configure(cursor="")
        write_selection(prefs_path, current_keys())
        window.destroy()

    status_label = ttk.Label(body, textvariable=status, foreground="#91412c", wraplength=655)
    status_label.grid(row=3, column=0, sticky="ew", pady=(6, 0))
    status_label.bind("<Configure>", lambda event: status_label.configure(wraplength=max(160, event.width - 2)))
    actions = ttk.Frame(body)
    actions.grid(row=4, column=0, sticky="ew", pady=(8, 0))
    actions.columnconfigure(2, weight=1)
    ttk.Button(actions, text="刷新列表", command=refresh).grid(row=0, column=0)
    issues_button = ttk.Button(actions, command=show_issues)
    issues_button.grid(row=0, column=1, padx=6)
    issues_button.grid_remove()
    launch_button = ttk.Button(actions, text="开始驾驶", style="Launch.TButton", command=launch)
    launch_button.grid(row=0, column=3)
    for panel in panels.values():
        panel.listbox.bind("<Return>", launch)
    launch_button.bind("<Return>", launch)
    window.bind("<F5>", refresh)
    window.bind("<Escape>", lambda event: window.destroy())
    refresh()
    cars.listbox.focus_set()
    window.mainloop()
    return result
