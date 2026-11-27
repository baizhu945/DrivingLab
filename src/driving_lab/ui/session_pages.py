"""Garage pages for local Lua apps and saved lap times."""

from datetime import datetime
import sqlite3
from tkinter import ttk

from driving_lab.plugins.app_library import AppLibrary


def result_table(parent, columns, *, height=8):
    frame = ttk.Frame(parent)
    frame.pack(fill="both", expand=True)
    frame.rowconfigure(0, weight=1)
    frame.columnconfigure(0, weight=1)
    table = ttk.Treeview(frame, columns=[c[0] for c in columns], show="headings",
                         height=height, selectmode="browse")
    for key, title, width in columns:
        table.heading(key, text=title, anchor="w")
        table.column(key, width=width, minwidth=min(width, 50), anchor="w")
    scroll = ttk.Scrollbar(frame, command=table.yview)
    horizontal = ttk.Scrollbar(frame, orient="horizontal", command=table.xview)
    table.configure(yscrollcommand=scroll.set, xscrollcommand=horizontal.set)
    table.grid(row=0, column=0, sticky="nsew")
    scroll.grid(row=0, column=1, sticky="ns")
    horizontal.grid(row=1, column=0, sticky="ew")
    return table


class AppsPage:
    def __init__(self, page, library, open_folder):
        self.library = AppLibrary(library.root)
        self.data_dir = library.root / "app-data"
        self.open_folder = open_folder
        self.packages = {}
        actions = ttk.Frame(page)
        actions.pack(fill="x", pady=(0, 8))
        ttk.Button(actions, text="打开插件目录",
                   command=lambda: open_folder(self.library.apps_dir)).pack(side="left")
        ttk.Button(actions, text="打开输出目录", command=self.show_output).pack(side="left", padx=6)
        self.status = ttk.Label(page, wraplength=540)
        self.status.pack(fill="x", pady=(0, 8))
        self.table = result_table(page, (("name", "插件", 170), ("package", "目录", 160),
                                        ("windows", "窗口 / 扫描提示", 330)))

    def show_output(self):
        selection = self.table.selection()
        app = self.packages.get(selection[0]) if selection else None
        self.open_folder(self.data_dir / app.key if app else self.data_dir)

    def refresh(self):
        selection = self.table.selection()
        previous = self.packages.get(selection[0]) if selection else None
        apps = self.library.scan()
        self.table.delete(*self.table.get_children())
        self.packages.clear()
        for app in apps:
            names = "、".join(w.name for w in app.windows) or "后台插件"
            iid = self.table.insert("", "end", values=(app.name, app.key, names))
            self.packages[iid] = app
            if previous and app.key == previous.key:
                self.table.selection_set(iid)
        for issue in self.library.issues:
            self.table.insert("", "end", values=("无法加载", "", issue))
        self.status.configure(text=(f"已识别 {len(apps)} 个插件。开始驾驶后可打开插件面板。"
                                    if apps else "将解压后的插件文件夹放入插件目录，再点「刷新列表」。"))


def lap_time(ms):
    if ms is None:
        return "—"
    minutes, ms = divmod(round(ms), 60000)
    seconds, ms = divmod(ms, 1000)
    return f"{minutes}:{seconds:02d}.{ms:03d}"


class LapsPage:
    def __init__(self, page, library, selections):
        self.root = library.root
        self.selections = selections
        self.records = {}
        self.summary = ttk.Label(page, wraplength=550)
        self.summary.pack(fill="x", pady=(0, 8))
        self.table = result_table(page, (("when", "完成时间", 145), ("lap", "圈次", 42),
                                        ("raw", "原始圈时", 86), ("penalty", "罚时", 66),
                                        ("adjusted", "最终圈时", 86), ("valid", "有效性", 52)))
        ttk.Label(page, text="所选圈的判罚").pack(anchor="w", pady=(10, 5))
        self.details = result_table(page, (("seconds", "罚时", 65), ("reason", "原因", 420)), height=3)
        self.table.bind("<<TreeviewSelect>>", self.show_lap)

    def show_lap(self, event=None):
        self.details.delete(*self.details.get_children())
        selection = self.table.selection()
        if not selection:
            return
        record = self.records.get(selection[0])
        if record is None:
            return
        for incident in record["incidents"]:
            seconds = incident["seconds"]
            self.details.insert("", "end", values=(f"+{seconds:g} s", incident["reason"]))
        if not record["incidents"]:
            self.details.insert("", "end", values=("—", "无判罚记录"))

    def refresh(self):
        from driving_lab.tracks.lap_timing import best_lap_ms, recent_laps

        car, track = self.selections()
        self.table.delete(*self.table.get_children())
        self.details.delete(*self.details.get_children())
        self.records.clear()
        if car is None or track is None:
            self.summary.configure(text="先在驾驶页选择车辆和赛道。")
            return
        try:
            rows = recent_laps(self.root, car.key, track.key)
            best = best_lap_ms(self.root, car.key, track.key)
        except (sqlite3.Error, OSError, ValueError) as error:
            self.summary.configure(text=f"无法读取圈速记录：{error}")
            return
        text = f"{car.label}  ·  {track.label}"
        if rows:
            text += f"    最佳有效圈 {lap_time(best)}    最近 {len(rows)} 圈"
        else:
            text += "    暂无已完成圈"
        self.summary.configure(text=text)
        for row in rows:
            when = datetime.fromtimestamp(row["ended_at"]).strftime("%Y-%m-%d %H:%M:%S")
            values = (when, row["number"], lap_time(row["raw_ms"]),
                      f'+{row["penalty_ms"] / 1000:g} s', lap_time(row["adjusted_ms"]),
                      "有效" if row["valid"] else "无效")
            iid = self.table.insert("", "end", values=values)
            self.records[iid] = row
        if self.records:
            self.table.selection_set(next(iter(self.records)))
            self.show_lap()
