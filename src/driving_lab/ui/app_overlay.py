"""Draw and interact with the visible Lua app window in the driving HUD."""
import struct
import textwrap

from PIL import Image, ImageDraw

from driving_lab.graphics.native_view import label


PANEL = (26, 28, 32, 247)
BUTTON = (57, 60, 68, 255)
ACCENT = (158, 41, 45, 255)
FG = (237, 237, 240)


class AppOverlay:
    def __init__(self, clipboard=None):
        self.clipboard = clipboard
        self.visible = False
        self.index = 0
        self.scroll = self.max_scroll = 0
        self.bounds = (0, 0, 0, 0)
        self.hits = []
        self.mouse = (0, 0)
        self.action = None
        self.changes = {}
        self.field = None
        self.buffer = self.original = ""
        self.caret = 0
        self.selected_all = False

    @property
    def editing(self):
        return self.visible and self.field is not None

    def toggle(self):
        self.visible = not self.visible
        self.field = None
        self.hits.clear()
        self.action = None
        self.changes.clear()

    def _finish_input(self, cancel=False):
        if self.field:
            self.changes[self.field] = self.original if cancel else self.buffer
        self.field = None
        self.selected_all = False

    def _insert(self, text):
        if self.selected_all:
            self.buffer, self.caret, self.selected_all = "", 0, False
        text = text.replace("\n", "").replace("\r", "")
        text = text[:max(0, 8192 - len(self.buffer))]
        self.buffer = self.buffer[:self.caret] + text + self.buffer[self.caret:]
        self.caret += len(text)
        self.changes[self.field] = self.buffer

    @staticmethod
    def _contains(rect, point):
        x, y = point
        return rect[0] <= x < rect[2] and rect[1] <= y < rect[3]

    def event(self, kind, raw, window_size, drawable_size):
        if not self.visible:
            return False
        if kind in (0x400, 0x401, 0x402):  # mouse motion, button down/up
            x, y = struct.unpack_from("=ii", raw, 20)
            self.mouse = (x * drawable_size[0] / max(1, window_size[0]),
                          y * drawable_size[1] / max(1, window_size[1]))
            inside = self._contains(self.bounds, self.mouse)
            if kind != 0x401 or raw[16] != 1:
                return inside
            self._finish_input()
            for rect, role, value, content in self.hits:
                if not self._contains(rect, self.mouse):
                    continue
                if role == "close":
                    self.toggle()
                elif role in ("prev", "next"):
                    self.index += 1 if role == "next" else -1
                    self.action, self.scroll = None, 0
                    self.changes.clear()
                elif role == "input":
                    self.field, self.buffer, self.original = value, content, content
                    self.caret = len(content)
                else:
                    self.action = value
                    if role == "tab":
                        self.scroll = 0
                break
            return inside
        if kind == 0x403 and self._contains(self.bounds, self.mouse):
            delta, direction = struct.unpack_from("=iI", raw, 20)
            if direction == 1:
                delta = -delta
            self.scroll = max(0, min(self.max_scroll, self.scroll - 42 * delta))
            return True
        if kind == 0x303 and self.editing:  # SDL_TEXTINPUT
            self._insert(raw[12:44].split(b"\0", 1)[0].decode("utf-8", errors="replace"))
            return True
        if kind != 0x300:
            return self.editing and kind in (0x301, 0x302)
        scan = struct.unpack_from("=i", raw, 16)[0]
        if scan == 41:  # Escape
            if self.editing:
                self._finish_input(cancel=True)
            else:
                self.toggle()
            return True
        if not self.editing:
            return False
        ctrl = bool(struct.unpack_from("=H", raw, 24)[0] & 0xC0)
        if scan in (40, 88):
            self._finish_input()
        elif ctrl and scan == 4:
            self.selected_all = True
        elif ctrl and scan == 25 and self.clipboard:
            self._insert(self.clipboard() or "")
        elif scan in (42, 76):  # Backspace and Delete
            if self.selected_all:
                self._insert("")
            elif scan == 42 and self.caret:
                self.caret -= 1
                self.buffer = self.buffer[:self.caret] + self.buffer[self.caret+1:]
            elif scan == 76:
                self.buffer = self.buffer[:self.caret] + self.buffer[self.caret+1:]
            self.changes[self.field] = self.buffer
        elif scan in (74, 77, 79, 80):  # Home, End, Right, Left
            self.caret = {74: 0, 77: len(self.buffer), 79: min(len(self.buffer), self.caret+1),
                          80: max(0, self.caret-1)}[scan]
            self.selected_all = False
        return True

    def draw(self, view, apps, dt):
        if not self.visible:
            return
        dw, dh = view.size
        width = min(442, dw - 16)
        x, y = dw - width - 8, 10
        top, available = 45, dh - y - 10
        windows = apps.windows
        self.hits.clear()
        if windows:
            self.index %= len(windows)
            key, win, title = windows[self.index]
            rows = apps.draw_window(key, win, dt, action=self.action, text_values=self.changes)
        else:
            title = "Lua 插件"
            rows = [dict(kind="text", label="当前没有已加载的插件窗口。")]
        self.action, self.changes = None, {}
        rows = list(rows) + [dict(kind="wrapped", label=e) for e in apps.issues]
        # Lay out each tab bar before its active page.
        tabs = {}
        for r in rows:
            if r["kind"] == "tab":
                tabs.setdefault(r.get("group", ""), []).append(r)
        blocks = []
        pos = 4
        for r in rows:
            kind = r["kind"]
            if kind == "tab":
                group = tabs.pop(r.get("group", ""), [])
                if group:
                    # Wrap long tab bars into as many rows as the panel needs.
                    for start in range(0, len(group), 4):
                        blocks.append((pos, 29, "tabs", group[start:start+4]))
                        pos += 33
            elif kind in ("button", "input"):
                height = 52 if kind == "input" else 30
                blocks.append((pos, height, kind, r))
                pos += height + 4
            else:
                limit = max(18, (width - 32) // 8)
                lines = []
                for line in str(r["label"])[:8192].splitlines() or [""]:
                    lines.extend(textwrap.wrap(line, width=limit) or [""])
                for line in lines:
                    height = 26 if kind == "header" else 21
                    blocks.append((pos, height, kind, line))
                    pos += height
        height = min(available, max(98, pos + top + 8))
        self.max_scroll = max(0, pos + 8 - (height - top))
        self.scroll = min(self.scroll, self.max_scroll)
        self.bounds = (x, y, x + width, y + height)
        panel = Image.new("RGBA", (width, height), PANEL)
        draw = ImageDraw.Draw(panel)
        draw.rectangle((0, 0, 4, 36), fill=ACCENT)
        label(draw, 14, 11, str(title)[:38], 16, color=FG, bold=True)
        def hit(x1, y1, x2, y2, role, key="", val=""):
            self.hits.append(((x+x1, y+y1, x+x2, y+y2), role, key, val))
        close_x = width - 42
        draw.rectangle((close_x, 4, width-5, 33), fill=BUTTON)
        label(draw, close_x+11, 10, "×", 16)
        hit(close_x, 4, width-4, 34, "close")
        if len(windows) > 1:
            for offset, text, role in ((110, "‹", "prev"), (77, "›", "next")):
                left = width-offset
                draw.rectangle((left, 4, left+28, 33), fill=BUTTON)
                label(draw, left+9, 8, text, 18)
                hit(left, 4, left+29, 34, role)
        body = Image.new("RGBA", (width, height-top), PANEL)
        ink = ImageDraw.Draw(body)
        for start, line_h, kind, item in blocks:
            yy = start - self.scroll
            if yy+line_h <= 0 or yy >= body.height:
                continue
            if kind == "tabs":
                size = (width - 24) // len(item)
                for i, r in enumerate(item):
                    left = 10+i*size
                    ink.rectangle((left, yy, left+size-3, yy+27), fill=ACCENT if r["active"] else BUTTON)
                    label(ink, left+7, yy+7, r["label"][:max(3, (size-10)//7)], 13)
                    hit(left, top+max(0,yy), left+size-2, min(height,top+yy+28), "tab", r["id"])
            elif kind in ("button", "input"):
                input_row = kind == "input"
                line_top = yy + 20 * input_row
                if input_row:
                    label(ink, 12, yy+1, item["label"], 12)
                editing = input_row and item["id"] == self.field
                ink.rectangle((10, line_top, width-13, yy+line_h-1),
                              fill=BUTTON if input_row else ACCENT,
                              outline=(230, 166, 169) if editing else BUTTON)
                text = item.get("value", "") if input_row else item["label"]
                if editing:
                    text = self.buffer[:self.caret] + "│" + self.buffer[self.caret:]
                limit = max(12, (width-36)//8)
                label(ink, 18, line_top+7, text[-limit:] if input_row else text[:limit], 14, bold=not input_row)
                hit(10, top+max(0,line_top), width-12, min(height,top+yy+line_h), kind, item["id"], text if not editing else self.buffer)
            else:
                label(ink, 12, yy+3, item, 16 if kind=="header" else 13, bold=kind=="header")
        if self.max_scroll:
            length = max(14, body.height * body.height // (body.height+self.max_scroll))
            offset = (body.height-length)*self.scroll//self.max_scroll
            ink.rectangle((width-5,offset,width-3,offset+length), fill=(141,144,153))
        panel.paste(body, (0,top))
        view.panel(panel, x, y)
