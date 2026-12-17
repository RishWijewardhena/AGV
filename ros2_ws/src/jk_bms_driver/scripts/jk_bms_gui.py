"""JK BMS live window - opens when you run bms_monitor.py (see that file for how).

Pure tkinter (comes with Python), no extra installs. Works on Windows and on the Raspberry Pi
(on the Pi: sudo apt install python3-tk once).

jk_bms_driver.jk_bms.BmsWorker talks Bluetooth in a background thread and hands each reading
to the window through a queue; the window stops it, so it disconnects, when it closes. The
window redraws only when a reading arrives (once a second); moving the mouse over a chart
redraws only the crosshair.
"""
import bisect
import csv
import math
import queue
import sys
import time
import tkinter as tk
import tkinter.font as tkfont
from collections import deque
from tkinter import filedialog

from jk_bms_driver import jk_bms as jk

HISTORY_S = 3600

# ---------------------------------------------------------------- colours (same as the dashboard)
BG, CARD, LINE, LINE2, GRID, AXIS = "#0a0d11", "#0f141b", "#1e2630", "#2c3645", "#1a222c", "#3a4553"
TEXT, TEXT2, MUTED = "#e6edf3", "#c9d3de", "#8b97a6"
ACCENT = "#22c55e"
SERIES = ["#338ced", "#e76624", "#00a888", "#d28e05", "#e24d8b", "#0aac23"]   # validated on dark cards
GOOD, WARN, CRIT = "#0aac23", "#fbb315", "#dc3c3d"
CHG_TXT, DSG_TXT = "#53c556", "#f0a45c"


def blend(c1, c2, t):
    """Mix two #rrggbb colours (t=0 -> c1, t=1 -> c2). Tk has no transparency."""
    a = [int(c1[i:i + 2], 16) for i in (1, 3, 5)]
    b = [int(c2[i:i + 2], 16) for i in (1, 3, 5)]
    return "#" + "".join(f"{round(x + (y - x) * t):02x}" for x, y in zip(a, b))


def nice_ticks(lo, hi, n=4):
    if hi - lo < 1e-9:
        lo, hi = lo - 1, hi + 1
    raw = (hi - lo) / n
    mag = 10 ** math.floor(math.log10(raw))
    step = next(m * mag for m in (1, 2, 2.5, 5, 10) if m * mag >= raw)
    t0, t1 = math.floor(lo / step) * step, math.ceil(hi / step) * step
    ticks, v = [], t0
    while v <= t1 + step / 2:
        ticks.append(round(v, 10))
        v += step
    return ticks, t0, t1, step


def decimals_for(step):
    return max(0, -math.floor(math.log10(step) + 1e-9))


def fmt(v, d):
    return "--" if v is None else f"{v:.{d}f}"


def thin(pts, n):
    """At most 2n points: the lowest and highest of n equal slices, so short spikes stay visible."""
    if len(pts) <= 2 * n:
        return pts
    out, size = [], len(pts) / n
    for i in range(n):
        part = pts[int(i * size):int((i + 1) * size)]
        out += sorted({min(part, key=lambda p: p[1]), max(part, key=lambda p: p[1])})
    return out


# ================================================================ CSV recording
class CsvLog:
    """Writes the readings already in memory, then appends every new one as it arrives.

    Each new row is flushed to disk, so a long test keeps everything even if the program stops.
    """

    def __init__(self, path, rows):
        self.file = open(path, "w", newline="")
        self.out = csv.writer(self.file)
        self.temp_names = list(rows[-1]["temps"])
        ncell = max(len(r["cells"]) for r in rows)
        self.out.writerow(["time", "voltage_V", "current_A", "power_W", "soc_pct", "remaining_Ah", "spread_mV",
                           "chg_mosfet", "dsg_mosfet", "balancer", "problem_code"]
                          + [f"{n}_C" for n in self.temp_names] + [f"cell{i + 1}_V" for i in range(ncell)])
        self.out.writerows(self.row(r) for r in rows)
        self.file.flush()
        self.rows = len(rows)

    def row(self, r):
        return ([time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(r["t"])), f"{r['voltage']:.3f}",
                 f"{r['current']:.3f}", f"{r['power']:.2f}", r["soc"], f"{r['remaining_ah']:.3f}",
                 f"{r['delta_v'] * 1000:.0f}", int(r["chg_mosfet"]), int(r["dsg_mosfet"]), r["balancer"],
                 r["problem_code"]] + [r["temps"].get(n, "") for n in self.temp_names] + r["cells"])

    def add(self, r):
        self.out.writerow(self.row(r))
        self.file.flush()
        self.rows += 1

    def close(self):
        self.file.close()


# ================================================================ window parts
class Card(tk.Canvas):
    """Rounded dark card drawn on a canvas. Subclasses paint their content in paint(w, h)."""

    def __init__(self, parent, app, title="", **kw):
        super().__init__(parent, bg=BG, highlightthickness=0, bd=0, **kw)
        self.app, self.title = app, title
        self.bind("<Configure>", lambda _e: self.redraw())

    def s(self, v):
        return v * self.app.sc

    def rrect(self, x0, y0, x1, y1, r, **kw):
        pts = [x0 + r, y0, x1 - r, y0, x1, y0, x1, y0 + r, x1, y1 - r, x1, y1,
               x1 - r, y1, x0 + r, y1, x0, y1, x0, y1 - r, x0, y0 + r, x0, y0]
        return self.create_polygon(pts, smooth=True, **kw)

    def redraw(self):
        w, h = self.winfo_width(), self.winfo_height()
        if w < 20 or h < 20:
            return
        self.delete("all")
        self.rrect(1, 1, w - 1, h - 1, self.s(14), fill=CARD, outline=LINE)
        if self.title:                       # "Name  (unit)": name in capitals, unit as written
            name, _, unit = self.title.partition("  (")
            t = self.create_text(self.s(18), self.s(20), text=name.upper(), anchor="w", fill=MUTED, font=self.app.f_label)
            if unit:
                self.create_text(self.bbox(t)[2] + self.s(8), self.s(20), text="(" + unit, anchor="w",
                                 fill=MUTED, font=self.app.f_small)
        self.paint(w, h)

    def paint(self, w, h):
        pass


class SocCard(Card):
    def paint(self, w, h):
        a, d = self.app, self.app.last
        cx, cy = w / 2, h / 2 + self.s(12)
        rad = min(w / 2, h / 2) - self.s(30)
        th = self.s(12)
        box = (cx - rad, cy - rad, cx + rad, cy + rad)
        self.create_oval(*box, outline=LINE, width=th)
        if d and d["soc"] > 0:
            color = CRIT if d["soc"] <= 15 else WARN if d["soc"] <= 30 else ACCENT
            self.create_arc(*box, start=90, extent=-min(d["soc"], 99.9) / 100 * 360, style="arc", outline=color, width=th)
        self.create_text(cx, cy - self.s(8), text=f"{d['soc']}%" if d else "--", fill=TEXT, font=a.f_hero)
        d = d or {}
        self.create_text(cx, cy + self.s(24), fill=TEXT2, font=a.f_tick,
                         text=f"{fmt(d.get('remaining_ah'), 2)} / {fmt(d.get('capacity_ah'), 0)} Ah")


class Tile(Card):
    def __init__(self, parent, app, title, value_fn, unit, note_fn):
        super().__init__(parent, app, title)
        self.value_fn, self.unit, self.note_fn = value_fn, unit, note_fn

    def paint(self, w, h):
        a, d = self.app, self.app.last
        x, y = self.s(18), self.s(50)
        t = self.create_text(x, y, text="--" if d is None else self.value_fn(d), anchor="w", fill=TEXT, font=a.f_big)
        self.create_text(self.bbox(t)[2] + self.s(6), y + self.s(5), text=self.unit, anchor="w", fill=MUTED, font=a.f_unit)
        if d is not None:
            note, color = self.note_fn(d)
            self.create_text(x, self.s(76), text=note, anchor="w", fill=color, font=a.f_small)


class Flag(Card):
    ICON = {"good": ("✓", GOOD), "crit": ("✕", CRIT), "warn": ("⇄", WARN), "off": ("–", MUTED)}

    def __init__(self, parent, app, title, state_fn):
        super().__init__(parent, app, "")
        self.label, self.state_fn = title, state_fn

    def paint(self, w, h):
        a = self.app
        tone, text = ("off", "--") if a.last is None else self.state_fn(a.last)
        sym, col = self.ICON[tone]
        b = self.s(34)
        x0, y0 = self.s(16), (h - b) / 2
        self.rrect(x0, y0, x0 + b, y0 + b, self.s(9), fill=blend(CARD, col, .14), outline=blend(CARD, col, .55))
        self.create_text(x0 + b / 2, y0 + b / 2, text=sym, fill=col, font=a.f_icon)
        self.create_text(x0 + b + self.s(12), h / 2 - self.s(10), text=self.label.upper(), anchor="w", fill=MUTED, font=a.f_label)
        self.create_text(x0 + b + self.s(12), h / 2 + self.s(10), text=text, anchor="w", fill=TEXT, font=a.f_bold)


class CellsCard(Card):
    def paint(self, w, h):
        a, d = self.app, self.app.last
        self.create_text(self.s(18) + a.f_label.measure(self.title.upper()) + self.s(12), self.s(20), anchor="w", fill=MUTED,
                         font=a.f_small, text="bars = each cell's difference from the average, in mV")
        cells = (d or {}).get("cells") or []
        if not cells:
            self.create_text(w / 2, h / 2, text="Waiting for data...", fill=MUTED, font=a.f_small)
            return
        avg = sum(cells) / len(cells)
        devs = [(v - avg) * 1000 for v in cells]
        lim = max([5.0] + [abs(x) for x in devs]) * 1.15
        ticks, lo, hi, step = nice_ticks(-lim, lim, 4)
        l, r, top, b = self.s(54), self.s(18), self.s(76), self.s(34)
        Y = lambda v: top + (1 - (v - lo) / (hi - lo)) * (h - top - b)
        for v in ticks:
            self.create_line(l, Y(v), w - r, Y(v), fill=AXIS if v == 0 else GRID)
            self.create_text(l - self.s(8), Y(v), text=f"{'+' if v > 0 else ''}{v:.{decimals_for(step)}f}",
                             anchor="e", fill=MUTED, font=a.f_tick)
        n = len(cells)
        slot = (w - l - r) / n
        bw = min(self.s(64), slot * .6)
        i_max, i_min = cells.index(max(cells)), cells.index(min(cells))
        for i, (v, dv) in enumerate(zip(cells, devs)):
            cx = l + slot * (i + .5)
            col = SERIES[0] if dv >= 0 else SERIES[1]
            y0, y1 = Y(0), Y(dv)
            if abs(y1 - y0) < self.s(3):
                y1 = y0 - self.s(3) if dv >= 0 else y0 + self.s(3)
            self.rrect(cx - bw / 2, min(y0, y1), cx + bw / 2, max(y0, y1), self.s(3), fill=col, outline="")
            self.create_text(cx, self.s(46), text=f"{v:.3f} V", fill=TEXT, font=a.f_mono_b)
            if i_max != i_min and i in (i_max, i_min):
                self.create_text(cx, self.s(62), text="HIGHEST" if i == i_max else "LOWEST", fill=MUTED, font=a.f_tiny)
            self.create_text(cx, h - self.s(16), text=f"Cell {i + 1}", fill=TEXT2, font=a.f_small)


class SummaryCard(Card):
    def paint(self, w, h):
        a, d = self.app, self.app.last or {}
        cells = d.get("cells") or []
        rows = [("Cells", str(len(cells)) if cells else "--")]
        if cells:
            rows += [("Highest", f"{max(cells):.3f} V  (cell {cells.index(max(cells)) + 1})"),
                     ("Lowest", f"{min(cells):.3f} V  (cell {cells.index(min(cells)) + 1})"),
                     ("Average", f"{sum(cells) / len(cells):.3f} V")]
        rows += [("Spread (max - min)", f"{fmt(d.get('delta_v', 0) * 1000, 0)} mV" if d else "--"),
                 ("Balance current", f"{fmt(d.get('balance_current'), 3)} A"),
                 ("Health / cycles", f"{d.get('soh', '--')} %  /  {d.get('cycles', '--')}")]
        y, gap = self.s(52), (h - self.s(64)) / max(len(rows), 1)
        for k, v in rows:
            self.create_text(self.s(18), y, text=k, anchor="w", fill=MUTED, font=a.f_small)
            self.create_text(w - self.s(18), y, text=v, anchor="e", fill=TEXT, font=a.f_mono)
            self.create_line(self.s(18), y + gap / 2, w - self.s(18), y + gap / 2, fill=LINE)
            y += gap


class LineChart(Card):
    """One y axis, crosshair synced across all charts, value box under the mouse.

    The lines are drawn once per reading. The crosshair is a separate layer (tag "hover"),
    so moving the mouse redraws only that.
    """

    def __init__(self, parent, app, title, unit, series_fn, dec, zero=False, min_span=None, fixed=None, legend=False):
        super().__init__(parent, app, title)
        self.unit, self.series_fn, self.dec = unit, series_fn, dec
        self.zero, self.min_span, self.fixed, self.legend = zero, min_span, fixed, legend
        self.geom = None                                       # (left, right, top, bottom, lo, hi) of the plot
        self.bind("<Motion>", self.on_move)
        self.bind("<Leave>", lambda _e: self.app.set_hover(None))

    def X(self, t):
        l, x1 = self.geom[:2]
        return l + (t - self.app.t0) / (self.app.t1 - self.app.t0) * (x1 - l)

    def Y(self, v):
        _, _, top, bottom, lo, hi = self.geom
        return top + (hi - v) / (hi - lo) * (bottom - top)

    def on_move(self, e):
        if self.geom:
            l, x1 = self.geom[:2]
            x = min(max(e.x, l), x1)
            self.app.set_hover((self.app.t0 + (x - l) / (x1 - l) * (self.app.t1 - self.app.t0), self, e.x, e.y))

    def paint(self, w, h):
        a = self.app
        series = self.series_fn(a.rows)
        # header: latest value or legend
        if self.legend:
            x = w - self.s(18)
            for name, col, _ in reversed(series):
                t = self.create_text(x, self.s(20), text=name, anchor="e", fill=MUTED, font=a.f_small)
                x = self.bbox(t)[0] - self.s(6)
                self.create_line(x - self.s(14), self.s(20), x, self.s(20), fill=col, width=self.s(2.5))
                x -= self.s(26)
        elif series and series[0][2]:
            self.create_text(w - self.s(18), self.s(20), anchor="e", fill=TEXT, font=a.f_mono_b,
                             text=f"{series[0][2][-1][1]:.{self.dec}f} {self.unit}")
        vals = [v for _, _, pts in series for _, v in pts]
        self.geom = None
        if not vals:
            self.create_text(w / 2, h / 2, text="Waiting for data...", fill=MUTED, font=a.f_small)
            return
        lo, hi = min(vals), max(vals)
        if self.zero:
            lo, hi = min(lo, 0), max(hi, 0)
        if self.min_span and hi - lo < self.min_span:
            if self.zero and lo == 0:                          # never-negative data grows upwards from 0
                hi = self.min_span
            else:
                m = (hi + lo) / 2
                lo, hi = m - self.min_span / 2, m + self.min_span / 2
        l, r, top, b = self.s(60), self.s(18), self.s(42), self.s(30)
        n = max(2, min(5, int((h - top - b) / self.s(24))))      # fewer axis numbers on short charts
        if self.fixed:
            ticks, lo, hi, step = nice_ticks(*self.fixed, n)
        else:
            pad = (hi - lo) * .08 or .5
            lo_p = lo if (self.zero and lo >= 0) else lo - pad     # never invent negatives for 0-based data
            ticks, lo, hi, step = nice_ticks(lo_p, hi + pad, n)
        self.geom = (l, w - r, top, h - b, lo, hi)
        for v in ticks:
            self.create_line(l, self.Y(v), w - r, self.Y(v), fill=AXIS if (v == 0 and self.zero) else GRID)
            self.create_text(l - self.s(8), self.Y(v), text=f"{v:.{decimals_for(step)}f}", anchor="e", fill=MUTED, font=a.f_tick)
        span = a.t1 - a.t0
        tstep = next((s for s in (10, 15, 30, 60, 120, 300, 600, 900, 1800) if span / s <= 6), 1800)
        t = math.ceil(a.t0 / tstep) * tstep
        while t <= a.t1:
            self.create_text(self.X(t), h - self.s(14), fill=MUTED, font=a.f_tick,
                             text=time.strftime("%H:%M:%S" if tstep < 60 else "%H:%M", time.localtime(t)))
            t += tstep
        self.create_line(l, h - b, w - r, h - b, fill=AXIS)
        for _name, col, pts in series:
            pts = thin(pts, max(2, int(w - l - r)))
            if len(pts) >= 2:
                self.create_line(*[c for t_, v in pts for c in (self.X(t_), self.Y(v))], fill=col, width=self.s(2))
            if pts:                                            # latest reading
                ex, ey, er = self.X(pts[-1][0]), self.Y(pts[-1][1]), self.s(3.5)
                self.create_oval(ex - er, ey - er, ex + er, ey + er, fill=col, outline=CARD)
        self.draw_hover()

    def draw_hover(self):
        self.delete("hover")
        a = self.app
        if not (a.hover and self.geom and a.rows):
            return
        i = bisect.bisect_left(a.times, a.hover[0])
        row = min(a.rows[max(i - 1, 0):i + 1], key=lambda rr: abs(rr["t"] - a.hover[0]))
        x, top, bottom = self.X(row["t"]), self.geom[2], self.geom[3]
        self.create_line(x, top, x, bottom, fill=MUTED, dash=(3, 3), tags="hover")
        lines, dr = [], self.s(4.5)
        for name, col, pts in self.series_fn([row]):
            if pts:
                v = pts[0][1]
                self.create_oval(x - dr, self.Y(v) - dr, x + dr, self.Y(v) + dr, fill=col, outline=CARD, width=2, tags="hover")
                lines.append((col, f"{v:.{self.dec}f} {self.unit}", name))
        if a.hover[1] is self and lines:                       # value box only on the chart under the mouse
            self.tooltip(a.hover[2], a.hover[3], time.strftime("%H:%M:%S", time.localtime(row["t"])), lines)

    def tooltip(self, mx, my, title, lines):
        a, w, h = self.app, self.winfo_width(), self.winfo_height()
        bw = self.s(30) + max(a.f_mono_b.measure(v) + a.f_small.measure(n) for _, v, n in lines) + self.s(20)
        bh = self.s(30) + len(lines) * self.s(20)
        x = mx + self.s(14) if mx + self.s(14) + bw < w else mx - self.s(14) - bw
        y = min(max(my - bh / 2, 4), h - bh - 4)
        self.rrect(x, y, x + bw, y + bh, self.s(9), fill="#0b0f14", outline=LINE2, tags="hover")
        self.create_text(x + self.s(12), y + self.s(14), text=title, anchor="w", fill=MUTED, font=a.f_tick, tags="hover")
        yy = y + self.s(34)
        for col, v, n in lines:
            self.create_line(x + self.s(12), yy, x + self.s(24), yy, fill=col, width=self.s(2.5), tags="hover")
            t = self.create_text(x + self.s(30), yy, text=v, anchor="w", fill=TEXT, font=a.f_mono_b, tags="hover")
            self.create_text(self.bbox(t)[2] + self.s(8), yy, text=n, anchor="w", fill=MUTED, font=a.f_small, tags="hover")
            yy += self.s(20)


class Header(Card):
    def redraw(self):
        w, h = self.winfo_width(), self.winfo_height()
        if w < 20:
            return
        a = self.app
        self.delete("all")
        self.create_rectangle(0, 0, w, h, fill="#0d1117", outline="")
        self.create_line(0, h - 1, w, h - 1, fill=LINE)
        x, cy = self.s(22), h / 2
        self.create_text(x, cy - self.s(8), text="Battery Monitor", anchor="w", fill=TEXT, font=a.f_bold)
        self.create_text(x, cy + self.s(10), text="JK BMS  ·  LIVE", anchor="w", fill=MUTED, font=a.f_tiny)
        x += self.s(150)
        info = a.info or {}
        for k, v in (("BMS", info.get("model")), ("Pack", info.get("name")), ("FW", info.get("sw_version")),
                     ("HW", info.get("hw_version")), ("S/N", info.get("serial")), ("BT", info.get("address"))):
            if not v:
                continue
            tw = a.f_tick.measure(k) + a.f_tick.measure(v) + self.s(26)
            self.rrect(x, cy - self.s(12), x + tw, cy + self.s(12), self.s(11), fill=CARD, outline=LINE2)
            t = self.create_text(x + self.s(10), cy, text=k, anchor="w", fill=MUTED, font=a.f_tick)
            self.create_text(self.bbox(t)[2] + self.s(6), cy, text=v, anchor="w", fill=TEXT2, font=a.f_tick)
            x += tw + self.s(8)
        # status pill (right)
        state, text = a.status
        col = {"live": GOOD, "offline": CRIT}.get(state, WARN)
        px1 = w - self.s(22)
        px0 = px1 - a.f_small.measure(text) - self.s(40)
        self.rrect(px0, cy - self.s(15), px1, cy + self.s(15), self.s(14), fill=CARD, outline=LINE2)
        dx, dr = px0 + self.s(16), self.s(4.5)
        self.create_oval(dx - dr, cy - dr, dx + dr, cy + dr, fill=col, outline="")
        self.create_text(dx + self.s(12), cy, text=text, anchor="w", fill=TEXT, font=a.f_small)
        if a.last:
            age = time.time() - a.last["t"]
            self.create_text(px0 - self.s(14), cy, anchor="e", font=a.f_tick, fill=WARN if age > 5 else MUTED,
                             text="updated just now" if age < 3 else f"last update {int(age)} s ago")


class Toolbar(Card):
    RANGES = [("1 min", 60), ("5 min", 300), ("15 min", 900), ("1 hour", 3600)]

    def __init__(self, parent, app, **kw):
        super().__init__(parent, app, "", **kw)
        self.hits = []
        self.bind("<Button-1>", self.click)
        self.bind("<Motion>", lambda e: self.config(cursor="hand2" if self.hit(e) else ""))

    def hit(self, e):
        return next((act for (x0, y0, x1, y1, act) in self.hits if x0 <= e.x <= x1 and y0 <= e.y <= y1), None)

    def click(self, e):
        act = self.hit(e)
        if act == "csv":
            self.app.toggle_record()
        elif act:
            self.app.set_range(act)

    def redraw(self):
        w, h = self.winfo_width(), self.winfo_height()
        if w < 20:
            return
        a = self.app
        self.delete("all")
        self.hits = []
        x, y0, y1 = 0, h / 2 - self.s(16), h / 2 + self.s(16)
        bws = [a.f_small.measure(lbl) + self.s(28) for lbl, _ in self.RANGES]
        self.rrect(0, y0, sum(bws), y1, self.s(10), fill=CARD, outline=LINE2)
        for (lbl, secs), bw in zip(self.RANGES, bws):
            sel = secs == a.range_s
            if sel:
                self.rrect(x + 2, y0 + 2, x + bw - 2, y1 - 2, self.s(8), fill=ACCENT, outline="")
            self.create_text(x + bw / 2, h / 2, text=lbl, fill="#04120a" if sel else MUTED,
                             font=a.f_bold_s if sel else a.f_small)
            self.hits.append((x, y0, x + bw, y1, secs))
            x += bw
        self.create_text(x + self.s(14), h / 2, anchor="w", fill=MUTED, font=a.f_tick,
                         text=f"{len(a.rows)} readings shown" if a.rows else "")
        lbl, col = (f"■  Stop recording  ({a.log.rows} rows)", CRIT) if a.log else ("Record to CSV", TEXT2)
        bw = a.f_small.measure(lbl) + self.s(28)
        self.rrect(w - bw, y0, w - 1, y1, self.s(10), fill=CARD, outline=LINE2)
        self.create_text(w - bw / 2, h / 2, text=lbl, fill=col, font=a.f_small)
        self.hits.append((w - bw, y0, w, y1, "csv"))


# ================================================================ main window
class App:
    def __init__(self, root, worker):
        self.root, self.worker, self.q = root, worker, worker.q
        self.sc = root.winfo_fpixels("1i") / 96
        self.history = deque(maxlen=int(HISTORY_S / jk.READ_EVERY_S) + 10)
        self.last, self.info, self.log = None, None, None
        self.status = ("starting", "Starting...")
        self.range_s, self.hover = 300, None
        self.temp_names = []
        self.update_view()
        self.fonts()
        self.build()
        root.protocol("WM_DELETE_WINDOW", self.close)
        root.after(100, self.poll)
        root.after(1000, self.tick)

    def fonts(self):
        fams = set(tkfont.families(self.root))
        sans = next((f for f in ("Segoe UI", "Inter", "DejaVu Sans", "Helvetica") if f in fams), "TkDefaultFont")
        semi = "Segoe UI Semibold" if "Segoe UI Semibold" in fams else sans
        mono = next((f for f in ("Cascadia Mono", "Consolas", "DejaVu Sans Mono", "Courier New") if f in fams), "TkFixedFont")
        F = tkfont.Font
        self.f_hero = F(family=semi, size=26, weight="bold")
        self.f_big = F(family=semi, size=21, weight="bold")
        self.f_unit = F(family=sans, size=12)
        self.f_bold = F(family=semi, size=11, weight="bold")
        self.f_bold_s = F(family=semi, size=9, weight="bold")
        self.f_small = F(family=sans, size=9)
        self.f_label = F(family=sans, size=8, weight="bold")
        self.f_tiny = F(family=sans, size=7, weight="bold")
        self.f_icon = F(family=sans, size=12, weight="bold")
        self.f_tick = F(family=mono, size=8)
        self.f_mono = F(family=mono, size=10)
        self.f_mono_b = F(family=mono, size=10, weight="bold")

    def build(self):
        r, s = self.root, lambda v: int(v * self.sc)
        r.configure(bg=BG)
        r.columnconfigure(0, weight=1)
        self.header = Header(r, self, height=s(54))
        self.header.grid(row=0, column=0, sticky="ew")
        body = tk.Frame(r, bg=BG)
        body.grid(row=1, column=0, sticky="nsew", padx=s(16), pady=(s(12), s(14)))
        r.rowconfigure(1, weight=1)
        body.columnconfigure(0, weight=1)
        pad = s(6)

        hero = tk.Frame(body, bg=BG)
        hero.grid(row=0, column=0, sticky="ew")
        hero.columnconfigure(1, weight=1)
        self.soc = SocCard(hero, self, "State of charge", width=s(240), height=s(176))
        self.soc.grid(row=0, column=0, rowspan=2, sticky="nsew", padx=(0, pad))
        tiles = tk.Frame(hero, bg=BG)
        tiles.grid(row=0, column=1, sticky="nsew")
        flags = tk.Frame(hero, bg=BG)
        flags.grid(row=1, column=1, sticky="nsew", pady=(pad * 2, 0))
        for f in (tiles, flags):
            for c in range(4):
                f.columnconfigure(c, weight=1, uniform="t")

        def flow(d):
            if d["current"] > 0.05:
                return "▲ Charging", CHG_TXT
            if d["current"] < -0.05:
                return "▼ Discharging", DSG_TXT
            return "● Idle", MUTED

        def hottest(d):
            return max(d["temps"].values(), default=None)

        self.tiles = [
            Tile(tiles, self, "Pack voltage", lambda d: f"{d['voltage']:.2f}", "V",
                 lambda d: (f"{len(d['cells'])} cells · avg {d['voltage'] / max(len(d['cells']), 1):.3f} V/cell", MUTED)),
            Tile(tiles, self, "Current", lambda d: f"{d['current']:.2f}", "A", flow),
            Tile(tiles, self, "Power", lambda d: f"{abs(d['power']):.1f}", "W",
                 lambda d: ("into the battery" if d["current"] > .05 else "out of the battery" if d["current"] < -.05 else "no load", MUTED)),
            Tile(tiles, self, "Highest temperature", lambda d: fmt(hottest(d), 1), "°C",
                 lambda d: ("  ·  ".join(f"{n} {t:.1f}" for n, t in d["temps"].items()), MUTED)),
        ]
        for i, t in enumerate(self.tiles):
            t.configure(height=s(104))
            t.grid(row=0, column=i, sticky="nsew", padx=(0 if i == 0 else pad, 0))
        self.flags = [
            Flag(flags, self, "Charge MOSFET", lambda d: ("good", "ON") if d["chg_mosfet"] else ("crit", "OFF")),
            Flag(flags, self, "Discharge MOSFET", lambda d: ("good", "ON") if d["dsg_mosfet"] else ("crit", "OFF")),
            Flag(flags, self, "Balancer", lambda d: ("warn", f"Balancing {abs(d['balance_current']):.3f} A") if d["balancer"] else ("off", "Idle")),
            Flag(flags, self, "BMS alarms", lambda d: ("crit", f"Code 0x{d['problem_code']:04X}") if d["problem_code"] else ("good", "No alarms")),
        ]
        for i, f in enumerate(self.flags):
            f.configure(height=s(60))
            f.grid(row=0, column=i, sticky="nsew", padx=(0 if i == 0 else pad, 0))

        mid = tk.Frame(body, bg=BG)
        mid.grid(row=1, column=0, sticky="ew", pady=(pad * 2, 0))
        mid.columnconfigure(0, weight=1)
        self.cells = CellsCard(mid, self, "Cell voltages", height=s(196))
        self.cells.grid(row=0, column=0, sticky="nsew", padx=(0, pad))
        self.summary = SummaryCard(mid, self, "Cell summary", width=s(320), height=s(196))
        self.summary.grid(row=0, column=1, sticky="nsew")

        self.toolbar = Toolbar(body, self, height=s(40))
        self.toolbar.grid(row=2, column=0, sticky="ew", pady=(pad * 2, pad))

        grid = tk.Frame(body, bg=BG)
        grid.grid(row=3, column=0, sticky="nsew")
        body.rowconfigure(3, weight=1)
        for c in range(3):
            grid.columnconfigure(c, weight=1, uniform="c")
        for rr in range(2):
            grid.rowconfigure(rr, weight=1, uniform="r")

        def one(key, scale=1.0, name=""):
            return lambda rows: [(name, SERIES[0], [(x["t"], x[key] * scale) for x in rows])]

        def temps(rows):
            return [(n, SERIES[i % len(SERIES)], [(x["t"], x["temps"][n]) for x in rows if n in x["temps"]])
                    for i, n in enumerate(self.temp_names)]

        self.charts = [
            LineChart(grid, self, "Pack voltage  (V)", "V", one("voltage", name="voltage"), 3, min_span=0.2),
            LineChart(grid, self, "Current  (A, + charge / - discharge)", "A", one("current", name="current"), 3, zero=True, min_span=1),
            LineChart(grid, self, "Power  (W)", "W", one("power", name="power"), 1, zero=True, min_span=20),
            LineChart(grid, self, "State of charge  (%)", "%", one("soc", name="SOC"), 0, fixed=(0, 100)),
            LineChart(grid, self, "Temperatures  (°C)", "°C", temps, 1, min_span=1, legend=True),
            LineChart(grid, self, "Cell spread  (mV)", "mV", one("delta_v", 1000, "spread"), 0, zero=True, min_span=5),
        ]
        for i, c in enumerate(self.charts):
            c.configure(height=s(110))
            c.grid(row=i // 3, column=i % 3, sticky="nsew", padx=(0 if i % 3 == 0 else pad, 0), pady=(0 if i < 3 else pad * 2, 0))

    # ---------- data
    def update_view(self):
        """The readings inside the chosen time range, worked out once per reading for all charts."""
        end = self.history[-1]["t"] if self.history else time.time()
        self.t0, self.t1 = end - self.range_s, end
        self.rows = [r for r in self.history if r["t"] >= self.t0]
        self.times = [r["t"] for r in self.rows]

    def poll(self):
        got = False
        while True:
            try:
                kind, data = self.q.get_nowait()
            except queue.Empty:
                break
            if kind == "status":
                self.status = data
                print(f"[{data[0]}] {data[1]}")
            elif kind == "info":
                self.info = data
            elif kind == "reading":
                d = dict(data, t=time.time(), power=data["voltage"] * data["current"], temps=dict(data["temps"]))
                self.history.append(d)
                self.last, self.temp_names = d, list(d["temps"])
                if self.log:
                    self.log.add(d)
            got = True
        if got:
            self.update_view()
            self.redraw_all()
        self.root.after(100, self.poll)

    def tick(self):
        """Once a second, so "last update N s ago" keeps counting when the BMS goes quiet."""
        self.header.redraw()
        self.root.after(1000, self.tick)

    def set_range(self, secs):
        self.range_s = secs
        self.update_view()
        self.redraw_all()

    def set_hover(self, hover):
        self.hover = hover
        for c in self.charts:
            c.draw_hover()

    def redraw_all(self):
        for c in [self.header, self.soc, self.cells, self.summary, self.toolbar, *self.tiles, *self.flags, *self.charts]:
            c.redraw()

    def toggle_record(self):
        if self.log:
            self.log.close()
            self.log = None
        elif self.history:
            path = filedialog.asksaveasfilename(defaultextension=".csv", initialfile=time.strftime("bms_%Y%m%d_%H%M%S.csv"),
                                                filetypes=[("CSV", "*.csv")])
            if path:
                self.log = CsvLog(path, list(self.history))
        self.toolbar.redraw()

    def close(self):
        if self.log:
            self.log.close()
        self.worker.stop()
        self.worker.join(timeout=jk.DISCONNECT_WAIT_S)   # let it disconnect, or BlueZ may keep the BMS connected
        self.root.destroy()


def run(address=None, demo=False):
    if sys.platform == "win32":                 # sharp text on high-DPI Windows screens
        try:
            import ctypes
            ctypes.windll.shcore.SetProcessDpiAwareness(1)
        except Exception:
            pass
    worker = jk.BmsWorker(queue.Queue(), address, demo)
    worker.start()
    root = tk.Tk()
    root.title("Battery Monitor - JK BMS" + (" (demo data)" if demo else ""))
    root.minsize(1100, 760)
    try:
        root.state("zoomed")                    # Windows: start maximised
    except tk.TclError:
        root.attributes("-zoomed", True)        # Linux / Raspberry Pi
    App(root, worker)
    root.mainloop()
