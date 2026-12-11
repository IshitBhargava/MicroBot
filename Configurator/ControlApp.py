#!/usr/bin/env python3
"""Ground control station for the RP2040 / RP2350 mecanum maze robot (USB serial).

Install:  pip install pyqt5 pyqtgraph pyserial numpy
Run:      python maze_gcs.py

Tabs: Dashboard | Graphs | Odometry | Maze | Drive | Tuning | Calibration. Console + command line at the bottom.
Keys: Esc = E-STOP, Ctrl+D = dark / light, F5 = request map, Ctrl+L = command line, F1 = command list,
      Ctrl+S = save telemetry CSV.

BOOTSEL on the robot: 1st press = orientation (roll / pitch), 2nd = map choice (nose down = saved), 3rd = start.
Before the start it answers only map, smap, goal.
"""
import csv
import html
import json
import math
import os
import re
import sys
import time
from collections import deque

import numpy as np
import serial
import serial.tools.list_ports
from PyQt5 import QtCore, QtGui, QtWidgets
import pyqtgraph as pg

Qt = QtCore.Qt
APP_DIR = os.path.dirname(os.path.abspath(__file__))
BAUDS = ["9600", "19200", "38400", "57600", "115200", "230400", "460800", "921600", "2000000"]
RPM_MAX = 520.0
SERIES_CAP = 72000                      # samples kept per channel (telemetry is 5 Hz: 4 hours)
DEFAULT_MOVE_COLS = ["sx", "sy", "dir", "n", "gate", "free", "A0", "B0", "kA", "kB", "e0", "T", "s",
                     "F", "B", "L", "R", "err", "corr", "ms", "result", "nDone", "x", "y"]
DX, DY = (0, 1, 0, -1), (1, 0, -1, 0)   # N E S W
DBIT = (2, 4, 8, 16)
DNAME = "NESW"

# ============================================================ firmware messages
RE_MAP_HDR = re.compile(r"^MAP (\d+)x(\d+), robot \((-?\d+),(-?\d+)\), start \((-?\d+),(-?\d+)\)")
RE_MAP_ROW = re.compile(r"^\s*(\d+):((?:\s*\d+)+)\s*$")
RE_COL_IDX = re.compile(r"^(?:\d+\s+)*\d+$")
RE_GOAL = re.compile(r"goal \((-?\d+),(-?\d+)\)")
RE_START = re.compile(r"^START cell \((-?\d+),(-?\d+)\)")
RE_SOLVE_START = re.compile(r"^SOLVE start at \((-?\d+),(-?\d+)\)")
RE_SOLVE_END = re.compile(r"^SOLVE (.+?) at \((-?\d+),(-?\d+)\): (\d+) commands, ([\d.]+) s")
RE_MAP_SAVED = re.compile(r"^MAP saved: (\d+) cells")
RE_HURRY = re.compile(r"^HURRY (\d+):")
RE_REPOS = re.compile(r"^(?:FIX: position corrected .*-> |RECOVER: .*taking cell )\((-?\d+),(-?\d+)\)")
RE_HOLD = re.compile(r"^hold (-?[\d.]+) deg")
RE_MV = re.compile(r"^mv kp=([\d.]+) vmax=([\d.]+) vcreep=([\d.]+) acc=([\d.]+) vmaxEW=([\d.]+) dec=([\d.]+) lag=([\d.]+)")
RE_KS = re.compile(r"^ks ([NESW]) ([\d.]+) \| learned n (\d+) \(\+(\d+) rejected\) spread ([\d.]+)% conf ([\d.]+)")
RE_KS_POS = re.compile(r"^pos \+-(\d+) mm \(E/W\) / (\d+) mm \(N/S\)")
RE_PID = re.compile(r"^yaw rate loop kp=([\d.]+) ki=([\d.]+) kd=([\d.]+) \| heading loop kp=([\d.]+) ki=([\d.]+) kd=([\d.]+)")
RE_PITCH = re.compile(r"^(?:pitch|PITCH loaded:|PITCH saved:|PITCH) ([\d.]+) mm(?: \(([^)|]*)\))?")
RE_PITCH0 = re.compile(r"^PITCH: nothing saved, starting at ([\d.]+) mm")
RE_WF = re.compile(r"^wall follow (ON|off) \((left|right) hand\)")
RE_FIX = re.compile(r"^re-fix after SUSPECT moves (on|off)")
RE_CLOCK = re.compile(r"^clock (on|off): ")
RE_TCAL_PT = re.compile(r"^TCAL ([FBLR]) point (\d+): raw ([\d.]+) -> true ([\d.]+) mm")
RE_TCAL_FIT = re.compile(r"^TCAL ([FBLR]) fit \(active now\): gain ([\d.]+)\s+off (-?[\d.]+)")
RE_TCAL_RES = re.compile(r"^raw ([\d.]+)\s+true ([\d.]+)\s+->\s+(-?[\d.]+)\s+residual ([+-]?[\d.]+)")
RE_TCAL_CLR = re.compile(r"^TCAL ([FBLR]) points cleared")
RE_CCAL = re.compile(r"^CCAL done .*C_MM\[4\] = \{ ([^}]*) \}")
RE_ACC_STEP = re.compile(r"^\[(\d)/6\] place robot: (.*), then send 'n'")
RE_WIN_ROW = re.compile(r"^([FBLR]):\s+(\S+) \((\d+)/(\d+)\)\s+(.+?)\s+free (-?\d+)\s+raw (\S+)")
RE_CAL = re.compile(r"^(MAG CAL done|ACC CAL done|LEVEL done|CCAL done|static float |TCAL \w fit)")

COMMANDS = [
    ("solve", "start solving / stop at the next cell (again = stop now)"),
    ("stop", "stop the move and the run now"),
    ("reset", "new start: map cleared, position = start cell, heading captured"),
    ("map", "print the map in memory (also before the start)"),
    ("smap", "print the map saved in flash, the one a nose-down map choice loads (also before the start)"),
    ("goal x y", "set the goal cell"),
    ("go N|E|S|W [n]", "cell move, n = 1..4 (same as an RC flick)"),
    ("win", "standstill window: print the 4 ToF averages"),
    ("ccal", "C calibration: robot centred in a closed 4-wall cell"),
    ("tcal i mm", "ToF calibration point (i: 0 F, 1 B, 2 L, 3 R; mm from the ruler)"),
    ("tcal i fit", "fit gain / offset for sensor i"),
    ("tcal i clr", "clear sensor i's points"),
    ("tcal", "print TOF_GAIN / TOF_OFF"),
    ("mv kp,vmax,vcreep[,acc[,vmaxEW[,dec[,lag]]]]", "move profile (no args = print)"),
    ("ks [strafe,fwd | n,e,s,w]", "wheel slip factors (no args = print)"),
    ("ks clr", "clear slip learning (writes flash, only while stopped)"),
    ("pitch [mm | auto | clr]", "cell pitch (no args = print; writes flash)"),
    ("yaw kp,ki,kd", "yaw-rate loop PID (no args = print)"),
    ("ang kp,ki,kd", "heading loop PID (no args = print)"),
    ("fix [0|1|ns|ew]", "re-fix after SUSPECT moves on/off, or re-fix now on one axis"),
    ("wf [0|1|l|r]", "wall following on/off, left / right hand"),
    ("clock [0|1]", "run clock on/off"),
    ("limp [0]", "tilt kill switch status (0 = clear)"),
    ("rc", "RC sticks = cell moves"),
    ("vel vx,vy,vr", "body velocity: m/s right, m/s forward, deg/s clockwise (RC off)"),
    ("rpm a,b,c,d", "wheel rpm FL,FR,BL,BR (RC off)"),
    ("hold deg", "heading hold (-1 = off, no arg = print)"),
    ("auto 0|1", "auto strafe (wall centring)"),
    ("itc", "IMU temperature compensation: die temperature and the corrections in use now"),
    ("tel 0|1", "telemetry line on/off"),
    ("mzdbg 0|1", "drive debug lines on/off"),
    ("c", "mag calibration start / stop"),
    ("m", "compass in the heading filter on / off"),
    ("mag", "compass check: data rate, field strength, dip, compass heading vs filter yaw"),
    ("a", "accel 6-position calibration start / abort"),
    ("n", "capture the accel position"),
    ("l", "level calibration"),
    ("z", "zero altitude"),
]
COMPLETIONS = ["solve", "stop", "reset", "map", "smap", "goal ", "go N 1", "go E 1", "go S 1", "go W 1", "win", "ccal", "tcal",
               "tcal 0 ", "tcal 1 ", "tcal 2 ", "tcal 3 ", "mv", "ks", "ks clr", "pitch", "pitch auto", "pitch clr", "yaw",
               "ang", "fix", "fix 0", "fix 1", "fix ns", "fix ew", "wf", "wf 0", "wf 1", "wf l", "wf r", "clock",
               "clock 0", "clock 1", "limp", "limp 0", "rc", "vel 0,0,0", "rpm 0,0,0,0", "hold", "hold -1", "auto 0",
               "auto 1", "itc", "mag", "tel 0", "tel 1", "mzdbg 0", "mzdbg 1", "c", "m", "a", "n", "l", "z"]

# telemetry channels: key -> (group, label, unit)
GROUPS = ["Wheels", "IMU", "ToF", "Odometry", "Slip (ks)", "Compass", "Environment", "Other"]
CH = {}
for _i, _w in enumerate(("FL", "FR", "BL", "BR"), 1):
    CH[f"sp{_i}"] = ("Wheels", f"{_w} setpoint", "rpm")
    CH[f"rpm{_i}"] = ("Wheels", f"{_w} measured", "rpm")
    CH[f"err{_i}"] = ("Wheels", f"{_w} error (set - meas)", "rpm")
CH.update({
    "hz": ("Wheels", "PID loop rate", "Hz"),
    "roll": ("IMU", "roll", "deg"), "pitch": ("IMU", "pitch", "deg"), "yaw": ("IMU", "yaw", "deg"),
    "ax": ("IMU", "accel x", "g"), "ay": ("IMU", "accel y", "g"), "az": ("IMU", "accel z", "g"),
    "lx": ("IMU", "linear x", "g"), "ly": ("IMU", "linear y", "g"), "lz": ("IMU", "linear z", "g"),
    "d1": ("ToF", "front (F)", "mm"), "d2": ("ToF", "back (B)", "mm"), "d3": ("ToF", "left (L)", "mm"),
    "d4": ("ToF", "right (R)", "mm"), "tof_hz": ("ToF", "ToF rate", "Hz"),
    "odox": ("Odometry", "x (right / E)", "mm"), "odoy": ("Odometry", "y (forward / N)", "mm"),
    "odo_vx": ("Odometry", "speed x", "mm/s"), "odo_vy": ("Odometry", "speed y", "mm/s"),
    "odo_v": ("Odometry", "speed", "mm/s"),
    "kn": ("Slip (ks)", "ks N", ""), "ke": ("Slip (ks)", "ks E", ""), "ks": ("Slip (ks)", "ks S", ""),
    "kw": ("Slip (ks)", "ks W", ""), "cn": ("Slip (ks)", "conf N", ""), "ce": ("Slip (ks)", "conf E", ""),
    "cs": ("Slip (ks)", "conf S", ""), "cw": ("Slip (ks)", "conf W", ""),
    "alt": ("Environment", "altitude", "m"), "vz": ("Environment", "vertical speed", "m/s"),
    "temp": ("Environment", "temperature (BMP180)", "C"), "pa": ("Environment", "pressure", "Pa"),
    "itemp": ("Environment", "IMU die temperature", "C"),
    "mhdg": ("IMU", "compass heading", "deg"), "mb": ("Compass", "field strength", "uT"),
    "mdip": ("Compass", "dip", "deg"), "mhz": ("Compass", "readings per second", "Hz"),
    "magon": ("Compass", "in the heading filter (1 = on)", ""),
})
WHEEL_COL = ["#4c8dff", "#f2a900", "#3fb950", "#f85149"]
SEQ_COL = ["#4c8dff", "#f2a900", "#3fb950", "#f85149", "#a371f7", "#39c5cf", "#ff7b72", "#e3b341", "#7ee787",
           "#d2a8ff", "#ffa657", "#79c0ff"]
PRESETS = [
    ("Wheels", lambda k: k.startswith(("sp", "rpm"))),
    ("Wheel errors", lambda k: k.startswith("err")),
    ("IMU angles", lambda k: k in ("roll", "pitch", "yaw")),
    ("Heading", lambda k: k in ("yaw", "mhdg", "mb")),
    ("ToF", lambda k: k in ("d1", "d2", "d3", "d4")),
    ("Odometry", lambda k: k in ("odox", "odoy")),
    ("Odo speed", lambda k: k in ("odo_vx", "odo_vy", "odo_v")),
    ("Slip", lambda k: k in ("kn", "ke", "ks", "kw")),
    ("None", lambda k: False),
]


def ch_info(k):
    return CH.get(k, ("Other", k, ""))


def ch_color(k):
    m = re.match(r"^(sp|rpm|err)(\d)$", k)
    if m:
        return WHEEL_COL[(int(m.group(2)) - 1) % 4]
    keys = [kk for kk in CH if CH[kk][0] == ch_info(k)[0] and not re.match(r"^(sp|rpm|err)\d$", kk)]
    i = keys.index(k) if k in keys else abs(hash(k))
    return SEQ_COL[i % len(SEQ_COL)]


def ch_pen(k, width=1.6):
    style = Qt.SolidLine
    if k.startswith("sp"):
        style = Qt.DashLine
    elif k.startswith("err"):
        style = Qt.DotLine
    return pg.mkPen(ch_color(k), width=width, style=style)


# ============================================================ theme
THEMES = {
    "dark": dict(bg="#1c1e22", panel="#25282d", base="#16181b", fg="#e3e5e8", dim="#8a919b", line="#363a41",
                 accent="#4c8dff", ok="#3fb950", warn="#e0a526", bad="#f85149", wall="#e3e5e8",
                 visited="#1e3354", unknown="#59606b", route="#f2a900", trail="#58a6ff", robot="#f2a900",
                 start="#3fb950", goal="#f85149", plot="#131518", hi="#a371f7"),
    "light": dict(bg="#eef0f3", panel="#ffffff", base="#ffffff", fg="#1f2328", dim="#66707b", line="#cfd4da",
                  accent="#2b6fd6", ok="#1f8f45", warn="#b7791f", bad="#c8302f", wall="#1f2328",
                  visited="#d7e5fb", unknown="#a9b1bb", route="#d98e00", trail="#2b6fd6", robot="#f2a900",
                  start="#1f8f45", goal="#c8302f", plot="#ffffff", hi="#7c3aed"),
}
T = dict(THEMES["dark"])
STYLE = """
QGroupBox {{ border: 1px solid {line}; border-radius: 6px; margin-top: 16px; padding: 8px 6px 6px 6px; }}
QGroupBox::title {{ subcontrol-origin: margin; left: 10px; padding: 0 4px; color: {dim}; font-weight: bold; }}
QTabWidget::pane {{ border: 1px solid {line}; border-radius: 4px; top: -1px; }}
QTabBar::tab {{ padding: 6px 16px; border: 1px solid transparent; border-bottom: none; color: {dim}; }}
QTabBar::tab:selected {{ background: {panel}; border-color: {line}; border-top-left-radius: 5px;
                         border-top-right-radius: 5px; color: {fg}; }}
QTabBar::tab:hover {{ color: {fg}; }}
QToolTip {{ color: {fg}; background: {panel}; border: 1px solid {line}; padding: 4px; }}
QPlainTextEdit, QTableWidget, QTreeWidget {{ border: 1px solid {line}; border-radius: 4px; }}
QHeaderView::section {{ background: {panel}; color: {dim}; border: none; border-right: 1px solid {line};
                        border-bottom: 1px solid {line}; padding: 3px 6px; }}
QPushButton#estop {{ background: #c8302f; color: white; font-weight: bold; padding: 6px 22px; border-radius: 4px;
                     border: 1px solid #8f1f1f; }}
QPushButton#estop:hover {{ background: #e03a38; }}
QLabel#big {{ font-size: 15pt; font-weight: bold; }}
QCheckBox::indicator, QTreeView::indicator, QTableView::indicator {{ width: 13px; height: 13px; border: 1px solid {dim};
    border-radius: 3px; background: {base}; }}
QCheckBox::indicator:checked, QTreeView::indicator:checked {{ background: {accent}; border-color: {accent};
    image: url({check}); }}
QTreeView::indicator:indeterminate {{ background: {line}; border-color: {accent}; }}
QCheckBox::indicator:hover, QRadioButton::indicator:hover {{ border-color: {accent}; }}
QRadioButton::indicator {{ width: 13px; height: 13px; border: 1px solid {dim}; border-radius: 7px; background: {base}; }}
QRadioButton::indicator:checked {{ background: qradialgradient(cx:0.5, cy:0.5, radius:0.5, fx:0.5, fy:0.5,
    stop:0 {accent}, stop:0.45 {accent}, stop:0.55 {base}, stop:1 {base}); border-color: {accent}; }}
QLabel#hint {{ color: {dim}; }}
"""


def check_icon():
    """White tick on transparent, written once to the temp folder (style sheets need a file)."""
    import tempfile
    path = os.path.join(tempfile.gettempdir(), "maze_gcs_check.png").replace("\\", "/")
    if not os.path.exists(path):
        pm = QtGui.QPixmap(26, 26)
        pm.fill(Qt.transparent)
        p = QtGui.QPainter(pm)
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        p.setPen(QtGui.QPen(QtGui.QColor("#ffffff"), 3.6, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
        p.drawPolyline(QtGui.QPolygonF([QtCore.QPointF(6, 13.5), QtCore.QPointF(11, 18.5), QtCore.QPointF(20, 7.5)]))
        p.end()
        pm.save(path)
    return path


def qc(key, alpha=None):
    c = QtGui.QColor(T.get(key, key))
    if alpha is not None:
        c.setAlpha(alpha)
    return c


def rgba(key, a):
    c = qc(key)
    return f"rgba({c.red()},{c.green()},{c.blue()},{a})"


def apply_theme(app, name):
    T.clear()
    T.update(THEMES[name])
    app.setStyle("Fusion")
    P = QtGui.QPalette
    p = QtGui.QPalette()
    for role, key in ((P.Window, "bg"), (P.WindowText, "fg"), (P.Base, "base"), (P.AlternateBase, "panel"),
                      (P.ToolTipBase, "panel"), (P.ToolTipText, "fg"), (P.Text, "fg"), (P.Button, "panel"),
                      (P.ButtonText, "fg"), (P.Link, "accent"), (P.Highlight, "accent"), (P.Light, "line"),
                      (P.Midlight, "line"), (P.Mid, "line"), (P.Dark, "base"), (P.Shadow, "base")):
        p.setColor(role, QtGui.QColor(T[key]))
    p.setColor(P.HighlightedText, QtGui.QColor("#ffffff"))
    p.setColor(P.BrightText, QtGui.QColor(T["bad"]))
    if hasattr(P, "PlaceholderText"):
        p.setColor(P.PlaceholderText, QtGui.QColor(T["dim"]))
    for role in (P.Text, P.ButtonText, P.WindowText):
        p.setColor(P.Disabled, role, QtGui.QColor(T["dim"]))
    app.setPalette(p)
    app.setStyleSheet(STYLE.format(check=check_icon(), **T))


def style_plot(pi, legend=True):
    """Theme one pyqtgraph PlotItem."""
    for ax in ("left", "bottom", "right", "top"):
        a = pi.getAxis(ax)
        a.setPen(pg.mkPen(T["line"]))
        a.setTextPen(pg.mkPen(T["dim"]))
    pi.showGrid(x=True, y=True, alpha=0.18)
    if pi.legend is not None:
        pi.legend.setLabelTextColor(T["fg"])
        pi.legend.setBrush(pg.mkBrush(qc("panel", 210)))
        pi.legend.setPen(pg.mkPen(T["line"]))


def mono(size=9):
    f = QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.FixedFont)
    f.setPointSize(size)
    return f


def dspin(lo, hi, val, dec=2, step=None, w=84, suffix=""):
    s = QtWidgets.QDoubleSpinBox()
    s.setRange(lo, hi)
    s.setDecimals(dec)
    s.setSingleStep(step if step is not None else 10 ** -dec if dec else 1)
    s.setValue(val)
    s.setFixedWidth(w)
    s.setKeyboardTracking(False)
    if suffix:
        s.setSuffix(suffix)
    return s


def hint(text):
    l = QtWidgets.QLabel(text)
    l.setObjectName("hint")
    l.setWordWrap(True)
    return l


def fnum(s):
    try:
        return float(s)
    except (TypeError, ValueError):
        return float("nan")


# ============================================================ data
class Series:
    """Growing numpy buffer: contiguous arrays, O(1) append, oldest half dropped when full."""
    __slots__ = ("t", "v", "n")

    def __init__(self):
        self.t = np.empty(SERIES_CAP)
        self.v = np.empty(SERIES_CAP)
        self.n = 0

    def add(self, t, v):
        if self.n == SERIES_CAP:
            h = SERIES_CAP // 2
            self.t[:h] = self.t[self.n - h:self.n]
            self.v[:h] = self.v[self.n - h:self.n]
            self.n = h
        self.t[self.n] = t
        self.v[self.n] = v
        self.n += 1

    def view(self, t0=None):
        t, v = self.t[:self.n], self.v[:self.n]
        if t0 is not None and self.n:
            i = max(0, int(np.searchsorted(t, t0)) - 1)
            t, v = t[i:], v[i:]
        return t, v

    def at(self, tq):
        if not self.n:
            return None
        i = int(np.searchsorted(self.t[:self.n], tq))
        i = min(max(i, 0), self.n - 1)
        if i > 0 and abs(self.t[i - 1] - tq) < abs(self.t[i] - tq):
            i -= 1
        return self.v[i]

    def clear(self):
        self.n = 0


# ============================================================ serial
class SerialLink(QtCore.QObject):
    line = QtCore.pyqtSignal(str)
    state = QtCore.pyqtSignal(bool, str)

    def __init__(self):
        super().__init__()
        self.ser = None
        self.buf = b""
        self.port = ""
        self.baud = 115200
        self.want = False
        self.auto = True
        self.rt = QtCore.QTimer(self)
        self.rt.timeout.connect(self._read)
        self.rt.start(10)
        self.rc = QtCore.QTimer(self)
        self.rc.timeout.connect(self._retry)
        self.rc.start(1000)

    @property
    def is_open(self):
        return self.ser is not None

    def open(self, port, baud):
        self.port, self.baud, self.want = port, baud, True
        return self._open(True)

    def _open(self, user):
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0, write_timeout=0.3)
        except Exception as e:
            self.ser = None
            if user:
                self.want = False
                self.state.emit(False, f"cannot open {self.port}: {e}")
            return False
        self.buf = b""
        self.state.emit(True, f"connected to {self.port}" + ("" if user else " (reconnected)"))
        return True

    def close(self):
        self.want = False
        self._close()
        self.state.emit(False, "disconnected")

    def _close(self):
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None

    def _lost(self, err):
        self._close()
        self.state.emit(False, f"connection lost ({err})" + (": reconnecting when the port is back" if self.auto else ""))

    def _retry(self):
        if self.ser is None and self.want and self.auto and self.port:
            if any(p.device == self.port for p in serial.tools.list_ports.comports()):
                self._open(False)

    def write(self, s):
        if not self.ser:
            return False
        try:
            self.ser.write((s + "\n").encode())
            return True
        except Exception as e:
            self._lost(e)
            return False

    def _read(self):
        if not self.ser:
            return
        try:
            n = self.ser.in_waiting
            if not n:
                return
            self.buf += self.ser.read(n)
        except Exception as e:
            self._lost(e)
            return
        *lines, self.buf = self.buf.split(b"\n")
        if len(self.buf) > 8192:
            self.buf = b""
        for ln in lines:
            self.line.emit(ln.decode(errors="replace").rstrip("\r"))


# ============================================================ small widgets
class Chip(QtWidgets.QLabel):
    def __init__(self, text=""):
        super().__init__(text)
        self.tone = "dim"
        self.setMinimumWidth(40)
        self.setSizePolicy(QtWidgets.QSizePolicy.Preferred, QtWidgets.QSizePolicy.Fixed)
        self.restyle()

    def set(self, text, tone=None):
        if text != self.text():
            self.setText(text)
        if tone and tone != self.tone:
            self.tone = tone
            self.restyle()

    def restyle(self):
        if self.tone == "dim":
            bg, fg, bd = T["panel"], T["dim"], T["line"]
        else:
            bg, fg, bd = rgba(self.tone, 40), T[self.tone], rgba(self.tone, 140)
        self.setStyleSheet(f"QLabel {{ background:{bg}; color:{fg}; border:1px solid {bd}; border-radius:10px; "
                           f"padding:2px 10px; }}")


class HistLine(QtWidgets.QLineEdit):
    """Command line: Up/Down = history, completion from the command list."""
    def __init__(self):
        super().__init__()
        self.hist, self.idx = [], 0
        comp = QtWidgets.QCompleter(COMPLETIONS, self)
        comp.setCaseSensitivity(Qt.CaseInsensitive)
        comp.setCompletionMode(QtWidgets.QCompleter.PopupCompletion)
        self.setCompleter(comp)

    def push(self, s):
        if s and (not self.hist or self.hist[-1] != s):
            self.hist.append(s)
        self.idx = len(self.hist)

    def keyPressEvent(self, e):
        if self.completer().popup().isVisible():
            super().keyPressEvent(e)
            return
        if e.key() == Qt.Key_Up and self.hist:
            self.idx = max(0, self.idx - 1)
            self.setText(self.hist[self.idx])
        elif e.key() == Qt.Key_Down and self.hist:
            self.idx = min(len(self.hist), self.idx + 1)
            self.setText(self.hist[self.idx] if self.idx < len(self.hist) else "")
        else:
            super().keyPressEvent(e)


class Console(QtWidgets.QWidget):
    """Serial log with categories, text filter, timestamps, autoscroll, save."""
    CATS = [("tel", "telemetry", False), ("move", "moves", True), ("map", "map dumps", False),
            ("dbg", "drive debug", True), ("echo", "drive echoes", False)]

    def __init__(self):
        super().__init__()
        self.entries = deque(maxlen=40000)
        self.view = QtWidgets.QPlainTextEdit()
        self.view.setReadOnly(True)
        self.view.setMaximumBlockCount(6000)
        self.view.setFont(mono(9))
        self.view.setLineWrapMode(QtWidgets.QPlainTextEdit.NoWrap)
        self.filter = QtWidgets.QLineEdit()
        self.filter.setPlaceholderText("filter text…")
        self.filter.setClearButtonEnabled(True)
        self.filter.setFixedWidth(180)
        self.filter.textChanged.connect(self.rerender)
        bar = QtWidgets.QHBoxLayout()
        bar.setContentsMargins(0, 0, 0, 0)
        bar.addWidget(QtWidgets.QLabel("Show:"))
        self.chk = {}
        for k, name, on in self.CATS:
            c = QtWidgets.QCheckBox(name)
            c.setChecked(on)
            c.toggled.connect(self.rerender)
            self.chk[k] = c
            bar.addWidget(c)
        bar.addStretch()
        self.ts = QtWidgets.QCheckBox("time")
        self.ts.toggled.connect(self.rerender)
        self.auto = QtWidgets.QCheckBox("autoscroll")
        self.auto.setChecked(True)
        bar.addWidget(self.ts)
        bar.addWidget(self.auto)
        bar.addWidget(self.filter)
        bsave = QtWidgets.QPushButton("Save log…")
        bsave.clicked.connect(self.save)
        bclr = QtWidgets.QPushButton("Clear")
        bclr.clicked.connect(self.clear)
        bar.addWidget(bsave)
        bar.addWidget(bclr)
        lay = QtWidgets.QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(3)
        lay.addLayout(bar)
        lay.addWidget(self.view, 1)

    def color(self, cat):
        return {"sent": T["accent"], "warn": T["bad"], "good": T["ok"], "tel": T["dim"], "echo": T["dim"],
                "map": T["dim"], "move": T["dim"], "dbg": T["dim"], "note": T["warn"], "sys": T["dim"]}.get(cat)

    def passes(self, e):
        _, cat, text = e
        c = self.chk.get(cat)
        if c is not None and not c.isChecked():
            return False
        f = self.filter.text().strip().lower()
        return not f or f in text.lower()

    def fmt(self, e):
        t, cat, text = e
        s = html.escape(text)
        col = self.color(cat)
        if col:
            s = f'<span style="color:{col}">{s}</span>'
        if self.ts.isChecked():
            s = f'<span style="color:{T["dim"]}">{time.strftime("%H:%M:%S", time.localtime(t))}.{int(t * 1000) % 1000:03d}</span> ' + s
        return f"<pre style='margin:0'>{s}</pre>"

    def add(self, text, cat="info"):
        e = (time.time(), cat, text)
        self.entries.append(e)
        if self.passes(e):
            self._append(self.fmt(e))

    def _append(self, h):
        sb = self.view.verticalScrollBar()
        keep = None if self.auto.isChecked() else sb.value()
        self.view.appendHtml(h)
        if keep is not None:
            sb.setValue(keep)

    def rerender(self, *_):
        self.view.setUpdatesEnabled(False)
        self.view.clear()
        rows = [e for e in self.entries if self.passes(e)][-3000:]
        for e in rows:
            self.view.appendHtml(self.fmt(e))
        self.view.setUpdatesEnabled(True)
        self.view.verticalScrollBar().setValue(self.view.verticalScrollBar().maximum())

    def clear(self):
        self.entries.clear()
        self.view.clear()

    def save(self):
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Save log", time.strftime("robot_log_%Y%m%d_%H%M%S.txt"),
                                                        "Text (*.txt *.log)")
        if path:
            with open(path, "w", encoding="utf-8") as f:
                for t, cat, text in self.entries:
                    f.write(time.strftime("%H:%M:%S", time.localtime(t)) + f".{int(t * 1000) % 1000:03d} {text}\n")


# ============================================================ maze model + view
class MazeModel:
    """Map from the firmware's 'map' print: numbers (walls + visited) and the ASCII part (known / unknown edges)."""
    def __init__(self):
        self.w = self.h = 13
        self.val = None              # val[y][x]
        self.known = None            # known[y][x][d] or None
        self.robot = (0, 0)
        self.start = (0, 0)
        self.goal = (12, 12)
        self.trail = []
        self.highlight = []
        self.dist = None
        self.dist_known = None
        self.route = []
        self.route_known = False
        self.source = "robot"
        self.next_source = None          # set by a "SAVED MAP" line: the print that follows is the flash copy
        self.stamp = 0.0
        self._hdr = self._rows = self._ascii = None

    # ---- parsing
    def feed(self, raw, line):
        """True when the line belongs to a map print."""
        m = RE_MAP_HDR.match(line)
        if m:
            self._hdr = tuple(int(v) for v in m.groups())
            self._rows, self._ascii = {}, None
            return True
        if self._rows is None:
            return False
        if self._ascii is not None:
            self._ascii.append(raw)
            if len(self._ascii) >= 2 * self._hdr[1] + 1:
                self._commit()
            return True
        m = RE_MAP_ROW.match(line)
        if m:
            self._rows[int(m.group(1))] = [int(v) for v in m.group(2).split()]
            return True
        if line.startswith("--- = wall"):
            self._ascii = []
            return True
        if RE_COL_IDX.match(line):
            return True
        self._commit()
        return False

    def _commit(self):
        hdr, rows, asc = self._hdr, self._rows, self._ascii
        self._hdr = self._rows = self._ascii = None
        if not hdr or not rows:
            return
        w, h = hdr[0], hdr[1]
        val = [rows.get(y) for y in range(h)]
        if any(r is None or len(r) != w for r in val):
            return
        self.w, self.h, self.val = w, h, val
        self.robot, self.start = (hdr[2], hdr[3]), (hdr[4], hdr[5])
        self.known = self._parse_ascii(asc, w, h) if asc else None
        self.source = self.next_source or "robot"
        self.next_source = None
        self.stamp = time.time()
        self.recompute()

    @staticmethod
    def _parse_ascii(lines, w, h):
        if len(lines) < 2 * h + 1:
            return None
        need = 3 + 4 * w + 1
        if any(len(l) < need for l in lines[:2 * h + 1]):
            return None
        kn = [[[False] * 4 for _ in range(w)] for _ in range(h)]
        for k in range(h):
            y = h - 1 - k
            top, cells, bot = lines[2 * k], lines[2 * k + 1], lines[2 * k + 2]
            for x in range(w):
                kn[y][x][0] = top[4 + 4 * x:7 + 4 * x] != " . "
                kn[y][x][2] = bot[4 + 4 * x:7 + 4 * x] != " . "
                kn[y][x][3] = cells[3 + 4 * x] != ":"
                kn[y][x][1] = cells[3 + 4 * (x + 1)] != ":"
        return kn

    # ---- queries
    def in_grid(self, x, y):
        return 0 <= x < self.w and 0 <= y < self.h

    def wall(self, x, y, d):
        if not self.val:
            return False
        if self.val[y][x] & DBIT[d]:
            return True
        nx, ny = x + DX[d], y + DY[d]
        return self.in_grid(nx, ny) and bool(self.val[ny][nx] & DBIT[(d + 2) % 4])

    def is_known(self, x, y, d):
        if not self.val:
            return False
        nx, ny = x + DX[d], y + DY[d]
        if self.known is not None:
            k = self.known[y][x][d]
            if not k and self.in_grid(nx, ny):
                k = self.known[ny][nx][(d + 2) % 4]
            return k
        if self.wall(x, y, d):
            return True
        return bool(self.val[y][x] & 1) or (self.in_grid(nx, ny) and bool(self.val[ny][nx] & 1))

    def blocked(self, x, y, d, known_only):
        nx, ny = x + DX[d], y + DY[d]
        if not self.in_grid(nx, ny) or self.wall(x, y, d):
            return True
        return known_only and not self.is_known(x, y, d)

    def flood(self, known_only):
        INF = 10 ** 6
        dist = [[INF] * self.w for _ in range(self.h)]
        gx, gy = self.goal
        if not self.in_grid(gx, gy):
            return dist
        dist[gy][gx] = 0
        q = deque([(gx, gy)])
        while q:
            x, y = q.popleft()
            for d in range(4):
                if self.blocked(x, y, d, known_only):
                    continue
                nx, ny = x + DX[d], y + DY[d]
                if dist[ny][nx] > dist[y][x] + 1:
                    dist[ny][nx] = dist[y][x] + 1
                    q.append((nx, ny))
        return dist

    def recompute(self):
        self.route, self.route_known = [], False
        if not self.val:
            self.dist = self.dist_known = None
            return
        self.dist = self.flood(False)
        self.dist_known = self.flood(True)
        rx, ry = self.robot
        if not self.in_grid(rx, ry):
            return
        use_known = self.dist_known[ry][rx] < 10 ** 6
        dist = self.dist_known if use_known else self.dist
        self.route_known = use_known
        if dist[ry][rx] >= 10 ** 6:
            return
        x, y, last = rx, ry, -1
        self.route = [(x, y)]
        for _ in range(self.w * self.h):
            if dist[y][x] == 0:
                break
            best, key = -1, None
            for d in range(4):
                if self.blocked(x, y, d, use_known):
                    continue
                nx, ny = x + DX[d], y + DY[d]
                if dist[ny][nx] + 1 != dist[y][x]:
                    continue
                k = (0 if d == last else 1, abs(nx - self.goal[0]) + abs(ny - self.goal[1]), d)
                if key is None or k < key:
                    best, key = d, k
            if best < 0:
                break
            x, y, last = x + DX[best], y + DY[best], best
            self.route.append((x, y))

    def visited_count(self):
        return sum(1 for r in self.val for v in r if v & 1) if self.val else 0

    def to_json(self):
        return dict(w=self.w, h=self.h, val=self.val, known=self.known, robot=self.robot, start=self.start,
                    goal=self.goal, trail=self.trail, saved=time.strftime("%Y-%m-%d %H:%M:%S"))

    def from_json(self, d, name):
        self.w, self.h, self.val = int(d["w"]), int(d["h"]), d["val"]
        self.known = d.get("known")
        self.robot, self.start, self.goal = tuple(d["robot"]), tuple(d["start"]), tuple(d["goal"])
        self.trail = [tuple(p) for p in d.get("trail", [])]
        self.source = "file: " + name
        self.recompute()


class MazeWidget(QtWidgets.QWidget):
    goalRequested = QtCore.pyqtSignal(int, int)
    goRequested = QtCore.pyqtSignal(str)

    def __init__(self, model):
        super().__init__()
        self.m = model
        self.heading = None          # robot heading relative to the start heading (deg, clockwise)
        self.show_dist = True
        self.show_route = True
        self.show_unknown = True
        self.show_trail = True
        self.arrow_keys = False
        self.setMouseTracking(True)
        self.setMinimumSize(360, 360)
        self.setFocusPolicy(Qt.ClickFocus)

    def geom(self):
        w, h = self.m.w, self.m.h
        ml, mr, mt, mb = 30, 12, 12, 26
        s = max(4.0, min((self.width() - ml - mr) / w, (self.height() - mt - mb) / h))
        ox = ml + ((self.width() - ml - mr) - s * w) / 2
        oy = mt + ((self.height() - mt - mb) - s * h) / 2
        return s, ox, oy

    def pt(self, x, y):
        s, ox, oy = self.geom()
        return QtCore.QPointF(ox + x * s, oy + (self.m.h - y) * s)

    def centre(self, x, y):
        return self.pt(x + 0.5, y + 0.5)

    def cell_at(self, pos):
        s, ox, oy = self.geom()
        x = int(math.floor((pos.x() - ox) / s))
        y = self.m.h - 1 - int(math.floor((pos.y() - oy) / s))
        return (x, y) if self.m.in_grid(x, y) else None

    def paintEvent(self, _):
        m = self.m
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        s, ox, oy = self.geom()
        w, h = m.w, m.h
        p.fillRect(self.rect(), qc("plot"))
        # visited cells, highlight
        for y in range(h):
            for x in range(w):
                r = QtCore.QRectF(ox + x * s, oy + (h - 1 - y) * s, s, s)
                if m.val and m.val[y][x] & 1:
                    p.fillRect(r, qc("visited"))
                if (x, y) in m.highlight:
                    p.fillRect(r, qc("hi", 90))
        # grid
        p.setPen(QtGui.QPen(qc("line"), 1))
        for i in range(w + 1):
            p.drawLine(self.pt(i, 0), self.pt(i, h))
        for i in range(h + 1):
            p.drawLine(self.pt(0, i), self.pt(w, i))
        # edges: unknown (dotted), walls (thick)
        walls, unknown = [], []
        for y in range(h):
            for x in range(w):
                for d in (0, 1):
                    self._edge(x, y, d, walls, unknown)
                if y == 0:
                    self._edge(x, y, 2, walls, unknown)
                if x == 0:
                    self._edge(x, y, 3, walls, unknown)
        if self.show_unknown and m.val:
            pen = QtGui.QPen(qc("unknown"), max(1.0, s * 0.04), Qt.DotLine)
            p.setPen(pen)
            for a, b in unknown:
                p.drawLine(a, b)
        # flood fill numbers
        if self.show_dist and m.dist and s >= 22:
            f = p.font()
            f.setPointSizeF(max(6.0, s * 0.2))
            p.setFont(f)
            p.setPen(qc("dim"))
            dist = m.dist_known if m.route_known else m.dist
            for y in range(h):
                for x in range(w):
                    d = dist[y][x]
                    if d < 10 ** 6:
                        r = QtCore.QRectF(ox + x * s + 2, oy + (h - 1 - y) * s + 1, s - 4, s * 0.4)
                        p.drawText(r, Qt.AlignRight | Qt.AlignTop, str(d))
        # trail
        if self.show_trail and len(m.trail) > 1:
            p.setPen(QtGui.QPen(qc("trail", 170), max(1.5, s * 0.06), Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
            p.drawPolyline(QtGui.QPolygonF([self.centre(x, y) for x, y in m.trail]))
        # predicted route
        if self.show_route and len(m.route) > 1:
            pen = QtGui.QPen(qc("route", 220), max(2.0, s * 0.09), Qt.DashLine, Qt.RoundCap, Qt.RoundJoin)
            p.setPen(pen)
            p.drawPolyline(QtGui.QPolygonF([self.centre(x, y) for x, y in m.route]))
        # walls
        p.setPen(QtGui.QPen(qc("wall"), max(2.0, s * 0.09), Qt.SolidLine, Qt.RoundCap))
        for a, b in walls:
            p.drawLine(a, b)
        # start / goal
        for (cx, cy), key, txt in ((m.start, "start", "S"), (m.goal, "goal", "G")):
            if m.in_grid(cx, cy):
                r = QtCore.QRectF(ox + cx * s + s * 0.18, oy + (h - 1 - cy) * s + s * 0.18, s * 0.64, s * 0.64)
                p.setPen(Qt.NoPen)
                p.setBrush(qc(key, 60))
                p.drawRoundedRect(r, 4, 4)
                p.setPen(qc(key))
                f = p.font()
                f.setBold(True)
                f.setPointSizeF(max(7.0, s * 0.3))
                p.setFont(f)
                p.drawText(r, Qt.AlignCenter, txt)
        # robot
        rx, ry = m.robot
        if m.in_grid(rx, ry):
            c = self.centre(rx, ry)
            rad = s * 0.27
            p.setPen(QtGui.QPen(QtGui.QColor("#000000"), 1.2))
            p.setBrush(qc("robot"))
            p.drawEllipse(c, rad, rad)
            a = math.radians(self.heading or 0.0)
            tip = QtCore.QPointF(c.x() + math.sin(a) * rad * 1.5, c.y() - math.cos(a) * rad * 1.5)
            p.setPen(QtGui.QPen(qc("robot"), max(2.0, s * 0.07), Qt.SolidLine, Qt.RoundCap))
            p.drawLine(c, tip)
        # axis numbers
        f = p.font()
        f.setBold(False)
        f.setPointSizeF(8)
        p.setFont(f)
        p.setPen(qc("dim"))
        for x in range(w):
            p.drawText(QtCore.QRectF(ox + x * s, oy + h * s + 4, s, 16), Qt.AlignHCenter | Qt.AlignTop, str(x))
        for y in range(h):
            p.drawText(QtCore.QRectF(ox - 28, oy + (h - 1 - y) * s, 24, s), Qt.AlignRight | Qt.AlignVCenter, str(y))
        if m.source != "robot":
            p.setPen(qc("warn"))
            p.drawText(QtCore.QRectF(ox, 0, w * s, oy), Qt.AlignLeft | Qt.AlignVCenter, "viewing " + m.source)
        if not m.val:
            p.setPen(qc("dim"))
            f.setPointSizeF(11)
            p.setFont(f)
            p.drawText(self.rect(), Qt.AlignCenter, "no map yet: press 'Request map' (F5) once the robot is started")

    def _edge(self, x, y, d, walls, unknown):
        m = self.m
        a = {0: (x, y + 1), 1: (x + 1, y), 2: (x, y), 3: (x, y)}[d]
        b = {0: (x + 1, y + 1), 1: (x + 1, y + 1), 2: (x + 1, y), 3: (x, y + 1)}[d]
        if m.val and m.wall(x, y, d):
            walls.append((self.pt(*a), self.pt(*b)))
        elif not m.val or not m.is_known(x, y, d):
            unknown.append((self.pt(*a), self.pt(*b)))

    def cell_text(self, x, y):
        m = self.m
        t = f"cell ({x},{y})"
        if m.val:
            v = m.val[y][x]
            ws = "".join(DNAME[d] for d in range(4) if m.wall(x, y, d)) or "none"
            unk = "".join(DNAME[d] for d in range(4) if not m.is_known(x, y, d))
            t += f"  value {v}\nwalls: {ws}" + (f"   unknown: {unk}" if unk else "")
            t += "\nvisited" if v & 1 else "\nnot visited"
            if m.dist and m.dist[y][x] < 10 ** 6:
                t += f"\nflood fill: {m.dist[y][x]} cells to the goal"
                if m.dist_known and m.dist_known[y][x] < 10 ** 6:
                    t += f" ({m.dist_known[y][x]} on known openings)"
        return t + "\n\ndouble-click = set goal here"

    def mouseMoveEvent(self, e):
        c = self.cell_at(e.pos())
        if c:
            QtWidgets.QToolTip.showText(e.globalPos(), self.cell_text(*c), self)
        else:
            QtWidgets.QToolTip.hideText()

    def mouseDoubleClickEvent(self, e):
        c = self.cell_at(e.pos())
        if c:
            self.goalRequested.emit(*c)

    def contextMenuEvent(self, e):
        c = self.cell_at(e.pos())
        if not c:
            return
        menu = QtWidgets.QMenu(self)
        a = menu.addAction(f"Set goal here ({c[0]},{c[1]})")
        a.triggered.connect(lambda: self.goalRequested.emit(*c))
        menu.exec_(e.globalPos())

    def keyPressEvent(self, e):
        k = {Qt.Key_Up: "N", Qt.Key_Right: "E", Qt.Key_Down: "S", Qt.Key_Left: "W"}.get(e.key())
        if self.arrow_keys and k and not e.isAutoRepeat():
            self.goRequested.emit(k)
        else:
            super().keyPressEvent(e)


# ============================================================ dashboard
class DashCanvas(QtWidgets.QWidget):
    """Top-down robot: wheel setpoint / measured rpm, 4 ToF rays, compass."""
    def __init__(self):
        super().__init__()
        self.t = {}
        self.hold = None
        self.setMinimumSize(520, 420)

    def g(self, k, default=0.0):
        return self.t.get(k, default)

    def paintEvent(self, _):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        p.fillRect(self.rect(), qc("plot"))
        sc = max(0.8, min(1.9, min(self.width() / 700.0, self.height() / 500.0)))
        p.scale(sc, sc)
        w, h = self.width() / sc, self.height() / sc
        cx, cy = w * 0.40, h * 0.52
        bw, bl = 110, 140
        fg = qc("fg")
        p.setPen(QtGui.QPen(fg, 2))
        p.setBrush(qc("panel"))
        p.drawRoundedRect(QtCore.QRectF(cx - bw / 2, cy - bl / 2, bw, bl), 10, 10)
        p.setPen(qc("dim"))
        p.drawText(QtCore.QRectF(cx - 30, cy - bl / 2 + 6, 60, 18), Qt.AlignCenter, "▲ FWD")
        # wheels
        ww, wl = 26, 56
        pos = [(-bw / 2 - ww - 4, -bl / 2), (bw / 2 + 4, -bl / 2), (-bw / 2 - ww - 4, bl / 2 - wl), (bw / 2 + 4, bl / 2 - wl)]
        for i, (ox, oy) in enumerate(pos):
            x, y = cx + ox, cy + oy
            sp, rpm = self.g(f"sp{i + 1}"), self.g(f"rpm{i + 1}")
            p.setPen(QtGui.QPen(qc("line"), 1))
            p.setBrush(qc("base"))
            p.drawRoundedRect(QtCore.QRectF(x, y, ww, wl), 4, 4)
            frac = max(-1.0, min(1.0, rpm / RPM_MAX))
            mid = y + wl / 2
            p.setPen(Qt.NoPen)
            p.setBrush(qc("ok") if frac >= 0 else qc("bad"))
            p.drawRect(QtCore.QRectF(x + 3, mid - (wl / 2 - 2) * max(frac, 0), ww - 6, (wl / 2 - 2) * abs(frac)))
            sf = max(-1.0, min(1.0, sp / RPM_MAX))
            p.setPen(QtGui.QPen(qc("warn"), 2))
            p.drawLine(QtCore.QPointF(x - 3, mid - (wl / 2 - 2) * sf), QtCore.QPointF(x + ww + 3, mid - (wl / 2 - 2) * sf))
            tx = x - 86 if ox < 0 else x + ww + 8
            p.setPen(fg)
            p.setFont(mono(9))
            p.drawText(QtCore.QRectF(tx, y, 80, wl), Qt.AlignVCenter | (Qt.AlignRight if ox < 0 else Qt.AlignLeft),
                       f"{('FL', 'FR', 'BL', 'BR')[i]}\nset {sp:5.0f}\nrpm {rpm:5.0f}")
        # ToF rays
        rays = [("d1", 0, -1, bl / 2), ("d2", 0, 1, bl / 2), ("d3", -1, 0, bw / 2 + ww + 4), ("d4", 1, 0, bw / 2 + ww + 4)]
        for k, dx, dy, off in rays:
            d = self.g(k, -1)
            sx, sy = cx + dx * off, cy + dy * off
            if d <= 0 or d >= 8000:
                p.setPen(QtGui.QPen(qc("dim"), 1, Qt.DashLine))
                ex, ey = sx + dx * 30, sy + dy * 30
                p.drawLine(QtCore.QPointF(sx, sy), QtCore.QPointF(ex, ey))
                lab = "far" if d >= 8000 else "n/a"
            else:
                L = min(d, 800.0) / 800.0 * (110 if dy else 70) + 6
                ex, ey = sx + dx * L, sy + dy * L
                p.setPen(QtGui.QPen(qc("accent"), 2.5))
                p.drawLine(QtCore.QPointF(sx, sy), QtCore.QPointF(ex, ey))
                p.setPen(QtGui.QPen(qc("wall"), 3))
                p.drawLine(QtCore.QPointF(ex - dy * 10, ey - dx * 10), QtCore.QPointF(ex + dy * 10, ey + dx * 10))
                lab = f"{d:.0f}"
            p.setPen(fg)
            p.setFont(mono(9))
            p.drawText(QtCore.QRectF(ex + (8 if dx > 0 else -52 if dx < 0 else 10), ey + (2 if dy > 0 else -18 if dy < 0 else -8),
                                     48, 16), Qt.AlignLeft, lab)
        # compass
        ccx, ccy, R = w * 0.84, h * 0.30, min(64, h * 0.16)
        p.setPen(QtGui.QPen(qc("line"), 1.5))
        p.setBrush(qc("panel"))
        p.drawEllipse(QtCore.QPointF(ccx, ccy), R, R)
        p.setPen(qc("dim"))
        for lbl, a in (("N", 0), ("E", 90), ("S", 180), ("W", 270)):
            r = math.radians(a)
            p.drawText(QtCore.QRectF(ccx + math.sin(r) * (R + 12) - 8, ccy - math.cos(r) * (R + 12) - 8, 16, 16), Qt.AlignCenter, lbl)
        if self.hold is not None:
            hr = math.radians(self.hold)
            p.setPen(QtGui.QPen(qc("ok"), 2, Qt.DashLine))
            p.drawLine(QtCore.QPointF(ccx, ccy), QtCore.QPointF(ccx + math.sin(hr) * R, ccy - math.cos(hr) * R))
        yaw = math.radians(self.g("yaw"))
        p.setPen(QtGui.QPen(qc("bad"), 3, Qt.SolidLine, Qt.RoundCap))
        p.drawLine(QtCore.QPointF(ccx, ccy), QtCore.QPointF(ccx + math.sin(yaw) * R * 0.9, ccy - math.cos(yaw) * R * 0.9))
        p.setPen(fg)
        p.setFont(mono(9))
        txt = (f"yaw   {self.g('yaw'):7.1f}\n" + (f"hold  {self.hold:7.1f}\n" if self.hold is not None else "hold      off\n") +
               f"roll  {self.g('roll'):7.1f}\npitch {self.g('pitch'):7.1f}\n"
               f"PID   {self.g('hz'):5.0f} Hz\nToF   {self.g('tof_hz'):5.0f} Hz\ntemp  {self.g('temp'):6.1f} C\nIMU   {self.g('itemp'):6.1f} C")
        p.drawText(QtCore.QRectF(ccx - 70, ccy + R + 24, 170, 140), Qt.AlignLeft, txt)
        if not self.t:
            p.setPen(qc("dim"))
            p.drawText(QtCore.QRectF(0, h - 30, w, 24), Qt.AlignCenter, "no telemetry yet")


class Dashboard(QtWidgets.QWidget):
    def __init__(self):
        super().__init__()
        self.canvas = DashCanvas()
        side = QtWidgets.QVBoxLayout()
        side.setAlignment(Qt.AlignTop)
        g = QtWidgets.QGroupBox("Run")
        gl = QtWidgets.QGridLayout(g)
        self.lab = {}
        for r, (k, name) in enumerate((("solver", "Solver"), ("time", "Run time"), ("cell", "Cell"), ("goal", "Goal"),
                                       ("map", "Map"), ("hurry", "Hurry"), ("mode", "Mode"))):
            gl.addWidget(QtWidgets.QLabel(name), r, 0)
            l = QtWidgets.QLabel("-")
            l.setFont(mono(10))
            gl.addWidget(l, r, 1)
            self.lab[k] = l
        self.lab["time"].setObjectName("big")
        side.addWidget(g)
        g = QtWidgets.QGroupBox("Wheel slip ks + learning confidence")
        gl = QtWidgets.QGridLayout(g)
        self.ksl, self.ksb = {}, {}
        for r, (d, kk, cc) in enumerate((("N", "kn", "cn"), ("E", "ke", "ce"), ("S", "ks", "cs"), ("W", "kw", "cw"))):
            gl.addWidget(QtWidgets.QLabel(d), r, 0)
            l = QtWidgets.QLabel("-")
            l.setFont(mono(10))
            b = QtWidgets.QProgressBar()
            b.setRange(0, 100)
            b.setTextVisible(True)
            b.setFixedHeight(16)
            gl.addWidget(l, r, 1)
            gl.addWidget(b, r, 2)
            self.ksl[kk], self.ksb[cc] = l, b
        side.addWidget(g)
        g = QtWidgets.QGroupBox("Odometry (wheels, mm)")
        gl = QtWidgets.QGridLayout(g)
        self.odo = QtWidgets.QLabel("x -   y -")
        self.odo.setFont(mono(10))
        gl.addWidget(self.odo, 0, 0)
        side.addWidget(g)
        side.addStretch()
        sw = QtWidgets.QWidget()
        sw.setLayout(side)
        sw.setFixedWidth(330)
        lay = QtWidgets.QHBoxLayout(self)
        lay.addWidget(self.canvas, 1)
        lay.addWidget(sw)

    def set_tel(self, d):
        self.canvas.t = d
        self.canvas.update()
        for kk, l in self.ksl.items():
            l.setText(f"{d.get(kk, float('nan')):.3f}")
        for cc, b in self.ksb.items():
            b.setValue(int(round(100 * max(0.0, min(1.0, d.get(cc, 0.0))))))
        self.odo.setText(f"x {d.get('odox', 0):8.1f}   y {d.get('odoy', 0):8.1f}   v {d.get('odo_v', 0):6.0f} mm/s")


# ============================================================ graphs
class GraphTab(QtWidgets.QWidget):
    def __init__(self, store):
        super().__init__()
        self.store = store
        self.items = {}                 # key -> tree item
        self.curves = {}                # key -> PlotDataItem
        self.plots = []                 # PlotItems
        self.vlines = []
        self.frozen = False
        self.dirty_layout = True

        self.tree = QtWidgets.QTreeWidget()
        self.tree.setHeaderHidden(True)
        self.tree.setMinimumWidth(240)
        self.groups = {}
        for g in GROUPS:
            it = QtWidgets.QTreeWidgetItem([g])
            it.setFlags(it.flags() | Qt.ItemIsUserCheckable | Qt.ItemIsAutoTristate)
            it.setCheckState(0, Qt.Unchecked)
            it.setHidden(True)
            self.tree.addTopLevelItem(it)
            it.setExpanded(g in ("Wheels", "ToF", "Odometry"))
            self.groups[g] = it
        self.tree.itemChanged.connect(lambda *_: self.relayout())

        self.win = dspin(0, 3600, 20, 0, 5, 80, " s")
        self.win.setToolTip("Time window while following (0 = everything)")
        self.follow = QtWidgets.QCheckBox("Follow live")
        self.follow.setChecked(True)
        self.split = QtWidgets.QCheckBox("One panel per group")
        self.split.setChecked(True)
        self.split.toggled.connect(lambda *_: self.relayout())
        self.far = QtWidgets.QCheckBox("ToF: hide 'far' (8190)")
        self.far.setChecked(True)
        self.far.setToolTip("ToF readings of 8000+ mm (nothing in range) are left out of the graph")
        self.legend = QtWidgets.QCheckBox("Legend")
        self.legend.setChecked(True)
        self.legend.toggled.connect(lambda *_: self.relayout())
        self.bfreeze = QtWidgets.QPushButton("Freeze")
        self.bfreeze.setCheckable(True)
        self.bfreeze.setToolTip("Stop updating the graphs (data is still recorded)")
        self.bfreeze.toggled.connect(self._freeze)
        bfit = QtWidgets.QPushButton("Fit Y")
        bfit.clicked.connect(self.fit_y)
        ball = QtWidgets.QPushButton("Show all")
        ball.clicked.connect(self.show_all)
        side = QtWidgets.QVBoxLayout()
        row = QtWidgets.QHBoxLayout()
        row.addWidget(QtWidgets.QLabel("Window"))
        row.addWidget(self.win)
        side.addLayout(row)
        side.addWidget(self.follow)
        side.addWidget(self.split)
        side.addWidget(self.legend)
        side.addWidget(self.far)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(self.bfreeze)
        row.addWidget(bfit)
        row.addWidget(ball)
        side.addLayout(row)
        side.addWidget(self.tree, 1)
        grid = QtWidgets.QGridLayout()
        for i, (name, fn) in enumerate(PRESETS):
            b = QtWidgets.QPushButton(name)
            b.clicked.connect(lambda _=False, f=fn: self.select(f))
            grid.addWidget(b, i // 2, i % 2)
        side.addLayout(grid)
        side.addWidget(hint("Wheel: zoom (over an axis = that axis only). Drag: pan. Right-drag: zoom box. "
                            "Right-click: menu. Zooming or panning stops 'Follow live'."))

        self.glw = pg.GraphicsLayoutWidget()
        self.readout = QtWidgets.QLabel(" ")
        self.readout.setFont(mono(9))
        self.readout.setTextFormat(Qt.RichText)
        self.readout.setWordWrap(True)
        right = QtWidgets.QVBoxLayout()
        right.addWidget(self.glw, 1)
        right.addWidget(self.readout)
        lay = QtWidgets.QHBoxLayout(self)
        sw = QtWidgets.QWidget()
        sw.setLayout(side)
        sw.setFixedWidth(280)
        lay.addWidget(sw)
        lay.addLayout(right, 1)
        self.glw.scene().sigMouseMoved.connect(self._mouse)
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(100)

    # ---- channels
    def add_channel(self, k):
        g, label, unit = ch_info(k)
        it = QtWidgets.QTreeWidgetItem([k if label == k else f"{k}  {label}"])
        it.setToolTip(0, f"{k}: {label}" + (f" [{unit}]" if unit else ""))
        it.setFlags(it.flags() | Qt.ItemIsUserCheckable)
        it.setData(0, Qt.UserRole, k)
        self.tree.blockSignals(True)
        it.setCheckState(0, Qt.Checked if k.startswith(("rpm", "sp")) else Qt.Unchecked)
        pix = QtGui.QPixmap(12, 12)
        pix.fill(QtGui.QColor(ch_color(k)))
        it.setIcon(0, QtGui.QIcon(pix))
        grp = self.groups[g]
        grp.addChild(it)
        grp.setHidden(False)
        self.tree.blockSignals(False)
        self.items[k] = it
        self.relayout()

    def checked(self):
        return [k for k, it in self.items.items() if it.checkState(0) == Qt.Checked]

    def select(self, fn):
        self.tree.blockSignals(True)
        for k, it in self.items.items():
            it.setCheckState(0, Qt.Checked if fn(k) else Qt.Unchecked)
        self.tree.blockSignals(False)
        self.relayout()

    def relayout(self):
        self.dirty_layout = True

    # ---- layout
    def _build(self):
        self.dirty_layout = False
        self.glw.clear()
        self.glw.setBackground(T["plot"])
        self.plots, self.curves, self.vlines = [], {}, []
        keys = self.checked()
        if self.split.isChecked():
            panels = [(g, [k for k in keys if ch_info(k)[0] == g]) for g in GROUPS]
            panels = [(g, ks) for g, ks in panels if ks]
        else:
            panels = [("", keys)]
        if not panels:
            panels = [("", [])]
        for r, (g, ks) in enumerate(panels):
            pi = self.glw.addPlot(row=r, col=0)
            if self.legend.isChecked() and ks:
                pi.addLegend(offset=(8, 8), labelTextColor=T["fg"])
            style_plot(pi)
            units = sorted({ch_info(k)[2] for k in ks if ch_info(k)[2]})
            pi.setLabel("left", (g + "  " if g else "") + ("[" + ", ".join(units) + "]" if units else ""),
                        color=T["dim"])
            vb = pi.getViewBox()
            vb.setAutoVisible(y=True)
            vb.sigRangeChangedManually.connect(self._manual)
            if self.plots:
                pi.setXLink(self.plots[0])
            if r < len(panels) - 1:
                pi.getAxis("bottom").setStyle(showValues=False)
            else:
                pi.setLabel("bottom", "time [s]", color=T["dim"])
            for k in ks:
                g_, label, unit = ch_info(k)
                c = pi.plot([], [], pen=ch_pen(k), name=k if label == k else f"{k} {label}", connect="finite")
                c.setClipToView(True)
                c.setDownsampling(auto=True, method="peak")
                self.curves[k] = c
            vl = pg.InfiniteLine(angle=90, movable=False, pen=pg.mkPen(T["dim"], width=1, style=Qt.DashLine))
            vl.setVisible(False)
            pi.addItem(vl, ignoreBounds=True)
            self.vlines.append(vl)
            self.plots.append(pi)
        self.refresh(force=True)

    def restyle(self):
        self.relayout()

    def _manual(self, *_):
        self.follow.setChecked(False)

    def _freeze(self, on):
        self.frozen = on
        if on:
            self.follow.setChecked(False)

    def fit_y(self):
        for pi in self.plots:
            pi.getViewBox().enableAutoRange(axis=pg.ViewBox.YAxis)

    def show_all(self):
        self.follow.setChecked(False)
        for pi in self.plots:
            pi.getViewBox().enableAutoRange()

    def refresh(self, force=False):
        if not self.isVisible() and not force:
            return
        if self.dirty_layout:
            self._build()
            return
        if self.frozen and not force:
            return
        tmax = self.store.tmax
        w = self.win.value()
        t0 = tmax - w if (self.follow.isChecked() and w > 0) else None
        for k, c in self.curves.items():
            s = self.store.series.get(k)
            if s is None:
                continue
            t, v = s.view(t0)
            if k in ("d1", "d2", "d3", "d4") and self.far.isChecked():
                v = np.where(v >= 8000, np.nan, v)
            c.setData(t, v, connect="finite")
        if self.follow.isChecked() and self.plots:
            lo = max(0.0, tmax - w) if w > 0 else 0.0
            vb = self.plots[0].getViewBox()
            vb.blockSignals(True)
            self.plots[0].setXRange(lo, max(tmax, lo + (w or 1)), padding=0.01)
            vb.blockSignals(False)
            for pi in self.plots:
                pi.getViewBox().enableAutoRange(axis=pg.ViewBox.YAxis)

    def _mouse(self, pos):
        if not self.plots:
            return
        for pi in self.plots:
            if pi.sceneBoundingRect().contains(pos):
                x = pi.getViewBox().mapSceneToView(pos).x()
                break
        else:
            for vl in self.vlines:
                vl.setVisible(False)
            return
        parts = [f"<span style='color:{T['dim']}'>t = {x:.2f} s</span>"]
        for vl in self.vlines:
            vl.setPos(x)
            vl.setVisible(True)
        for k in self.curves:
            s = self.store.series.get(k)
            v = s.at(x) if s else None
            if v is not None:
                parts.append(f"<span style='color:{ch_color(k)}'>{k}</span> {v:.2f}")
        self.readout.setText(" &nbsp; ".join(parts))


class Store:
    def __init__(self):
        self.series = {}
        self.rows = deque(maxlen=200000)
        self.tmax = 0.0
        self.last = {}

    def add(self, t, d):
        self.tmax = t
        self.rows.append((t, d))
        new = []
        for k, v in d.items():
            s = self.series.get(k)
            if s is None:
                s = self.series[k] = Series()
                new.append(k)
            s.add(t, v)
        return new

    def clear(self):
        self.rows.clear()
        for s in self.series.values():
            s.clear()
        self.tmax = 0.0


# ============================================================ odometry
class OdoTab(QtWidgets.QWidget):
    """Wheel odometry path in maze coordinates (cell (x,y) centre = (x*P, y*P) mm), with cell grid, known walls,
    live ToF rays and ToF wall points. Origin = start cell, set automatically at each new start."""
    SENSOR_DIR = ((0, 1), (0, -1), (-1, 0), (1, 0))     # F, B, L, R in the body frame (x right, y forward)

    def __init__(self, store, maze):
        super().__init__()
        self.store, self.maze = store, maze
        self.origin = None               # raw odo (x, y) at the origin cell centre
        self.cell0 = (0, 0)
        self.yaw0 = None
        self.trail = deque(maxlen=60000)
        self.points = deque(maxlen=30000)
        self.pose = None                 # (X, Y, heading deg)
        self.tof = (-1, -1, -1, -1)
        self.dirty_static = True

        self.xy = pg.PlotWidget()
        self.xy.setAspectLocked(True)
        self.xy.getViewBox().sigRangeChangedManually.connect(lambda *_: self.follow.setChecked(False))
        self.grid_it = pg.PlotCurveItem(connect="pairs")
        self.walls_it = pg.PlotCurveItem(connect="pairs")
        self.pts_it = pg.ScatterPlotItem(size=3, pen=None)
        self.path_it = pg.PlotCurveItem()
        self.rays_it = pg.PlotCurveItem(connect="pairs")
        self.body_it = pg.PlotCurveItem()
        self.head_it = pg.PlotCurveItem()
        self.mark_it = pg.ScatterPlotItem(size=12)
        for it in (self.grid_it, self.walls_it, self.pts_it, self.path_it, self.rays_it, self.body_it, self.head_it,
                   self.mark_it):
            self.xy.addItem(it)
        self.xy.setLabel("bottom", "x (E) [mm]")
        self.xy.setLabel("left", "y (N) [mm]")
        self.coord = QtWidgets.QLabel(" ")
        self.coord.setFont(mono(9))
        self.xy.scene().sigMouseMoved.connect(self._mouse)

        self.tl = pg.GraphicsLayoutWidget()
        self.p_pos = self.tl.addPlot(row=0, col=0)
        self.p_spd = self.tl.addPlot(row=1, col=0)
        self.p_spd.setXLink(self.p_pos)
        self.p_pos.addLegend(offset=(8, 8))
        self.p_spd.addLegend(offset=(8, 8))
        self.c_x = self.p_pos.plot([], [], pen=pg.mkPen(SEQ_COL[0], width=1.6), name="x (E)")
        self.c_y = self.p_pos.plot([], [], pen=pg.mkPen(SEQ_COL[1], width=1.6), name="y (N)")
        self.c_vx = self.p_spd.plot([], [], pen=pg.mkPen(SEQ_COL[0], width=1.4), name="vx")
        self.c_vy = self.p_spd.plot([], [], pen=pg.mkPen(SEQ_COL[1], width=1.4), name="vy")
        self.c_v = self.p_spd.plot([], [], pen=pg.mkPen(SEQ_COL[2], width=1.6), name="speed")
        self.p_pos.setLabel("left", "pos [mm]")
        self.p_spd.setLabel("left", "speed [mm/s]")
        self.p_spd.setLabel("bottom", "time [s]")
        for pi in (self.p_pos, self.p_spd):
            pi.getViewBox().setAutoVisible(y=True)

        # controls
        c = QtWidgets.QVBoxLayout()
        c.setAlignment(Qt.AlignTop)
        g = QtWidgets.QGroupBox("Show")
        gl = QtWidgets.QVBoxLayout(g)
        self.follow = QtWidgets.QCheckBox("Follow robot")
        self.follow.setChecked(True)
        self.sh_grid = QtWidgets.QCheckBox("Cell grid")
        self.sh_walls = QtWidgets.QCheckBox("Known walls (from the map)")
        self.sh_rays = QtWidgets.QCheckBox("Live ToF rays")
        self.sh_pts = QtWidgets.QCheckBox("ToF wall points")
        self.sh_trail = QtWidgets.QCheckBox("Path")
        for cb in (self.sh_grid, self.sh_walls, self.sh_rays, self.sh_pts, self.sh_trail):
            cb.setChecked(True)
            cb.toggled.connect(self._static_dirty)
        for cb in (self.follow, self.sh_grid, self.sh_walls, self.sh_rays, self.sh_pts, self.sh_trail):
            gl.addWidget(cb)
        row = QtWidgets.QHBoxLayout()
        bfit = QtWidgets.QPushButton("Fit all")
        bfit.clicked.connect(self.fit_all)
        bz = QtWidgets.QPushButton("3x3 cells")
        bz.clicked.connect(self.zoom_cells)
        row.addWidget(bfit)
        row.addWidget(bz)
        gl.addLayout(row)
        c.addWidget(g)

        g = QtWidgets.QGroupBox("Origin")
        gl = QtWidgets.QGridLayout(g)
        self.auto_origin = QtWidgets.QCheckBox("Auto at each new start")
        self.auto_origin.setChecked(True)
        self.auto_origin.setToolTip("When the robot records its start cell (boot start, reset, long press) the "
                                    "odometry origin is put on that cell's centre and the path is cleared")
        gl.addWidget(self.auto_origin, 0, 0, 1, 3)
        self.ox_s = dspin(0, 99, 0, 0, 1, 55)
        self.oy_s = dspin(0, 99, 0, 0, 1, 55)
        gl.addWidget(QtWidgets.QLabel("cell"), 1, 0)
        gl.addWidget(self.ox_s, 1, 1)
        gl.addWidget(self.oy_s, 1, 2)
        bset = QtWidgets.QPushButton("Robot is on this cell now")
        bset.setToolTip("Put the odometry origin here: the robot stands on the centre of this cell")
        bset.clicked.connect(lambda: self.set_origin((int(self.ox_s.value()), int(self.oy_s.value())), clear=False))
        gl.addWidget(bset, 2, 0, 1, 3)
        row = QtWidgets.QHBoxLayout()
        bct = QtWidgets.QPushButton("Clear path")
        bct.clicked.connect(self.clear_trail)
        bcp = QtWidgets.QPushButton("Clear points")
        bcp.clicked.connect(self.clear_points)
        row.addWidget(bct)
        row.addWidget(bcp)
        gl.addLayout(row, 3, 0, 1, 3)
        c.addWidget(g)

        g = QtWidgets.QGroupBox("Geometry")
        gl = QtWidgets.QGridLayout(g)
        self.pitch = dspin(150, 400, 235.0, 1, 1, 100, " mm")
        self.pitch.valueChanged.connect(self._static_dirty)
        self.pitch_auto = QtWidgets.QCheckBox("from robot")
        self.pitch_auto.setChecked(True)
        self.pitch_auto.setToolTip("Take the cell pitch from the robot's 'pitch' / PITCH messages")
        gl.addWidget(QtWidgets.QLabel("Cell pitch"), 0, 0)
        gl.addWidget(self.pitch, 0, 1)
        gl.addWidget(self.pitch_auto, 3, 0, 1, 3)
        self.offs = QtWidgets.QLineEdit("72.6, 59.6, 34.4, 25.2")
        self.offs.setToolTip("Distance robot centre -> sensor face, F, B, L, R (mm). About pitch/2 - 6 - C_MM; "
                             "updated automatically when a 'ccal' result arrives")
        gl.addWidget(QtWidgets.QLabel("ToF offsets"), 1, 0)
        gl.addWidget(self.offs, 1, 1, 1, 2)
        self.maxr = dspin(100, 2000, 1000, 0, 50, 100, " mm")
        self.maxr.setToolTip("ToF readings beyond this are not drawn as wall points")
        gl.addWidget(QtWidgets.QLabel("Max range"), 2, 0)
        gl.addWidget(self.maxr, 2, 1)
        c.addWidget(g)

        g = QtWidgets.QGroupBox("Time plots")
        gl = QtWidgets.QHBoxLayout(g)
        self.win = dspin(0, 3600, 30, 0, 5, 80, " s")
        gl.addWidget(QtWidgets.QLabel("Window"))
        gl.addWidget(self.win)
        c.addWidget(g)
        c.addWidget(hint("x = E, y = N (the robot holds its heading). Drift shows as the path or the red ToF "
                         "points sliding off the known walls."))
        c.addWidget(self.coord)

        cw = QtWidgets.QWidget()
        cw.setLayout(c)
        cw = GCS.scroll(cw)
        cw.setFixedWidth(340)
        split = QtWidgets.QSplitter(Qt.Vertical)
        split.addWidget(self.xy)
        split.addWidget(self.tl)
        split.setStretchFactor(0, 3)
        split.setStretchFactor(1, 2)
        split.setSizes([560, 320])
        self.tl.setMinimumHeight(200)
        lay = QtWidgets.QHBoxLayout(self)
        lay.addWidget(split, 1)
        lay.addWidget(cw)
        self.restyle()
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(100)

    def restyle(self):
        self.xy.setBackground(T["plot"])
        self.tl.setBackground(T["plot"])
        style_plot(self.xy.getPlotItem())
        style_plot(self.p_pos)
        style_plot(self.p_spd)
        self.grid_it.setPen(pg.mkPen(T["line"], width=1))
        self.walls_it.setPen(pg.mkPen(T["wall"], width=3))
        self.pts_it.setBrush(pg.mkBrush(qc("bad", 150)))
        self.path_it.setPen(pg.mkPen(T["trail"], width=2))
        self.rays_it.setPen(pg.mkPen(T["accent"], width=1.5, style=Qt.DashLine))
        self.body_it.setPen(pg.mkPen(T["robot"], width=2))
        self.head_it.setPen(pg.mkPen(T["robot"], width=3))
        self._static_dirty()

    def _static_dirty(self, *_):
        self.dirty_static = True

    def offsets(self):
        try:
            v = [float(s) for s in self.offs.text().replace(";", ",").split(",")]
            if len(v) == 4:
                return v
        except ValueError:
            pass
        return [70.0, 60.0, 35.0, 25.0]

    def set_pitch(self, mm):
        if self.pitch_auto.isChecked() and 150 <= mm <= 400:
            self.pitch.setValue(mm)

    def ccal(self, cvals):
        if len(cvals) == 4:
            half = self.pitch.value() / 2 - 6.0
            self.offs.setText(", ".join(f"{max(0.0, half - c):.1f}" for c in cvals))

    def set_origin(self, cell, clear=True):
        d = self.store.last
        if not d or "odox" not in d:
            return
        self.origin = (d["odox"], d["odoy"])
        self.cell0 = cell
        self.yaw0 = d.get("yaw")
        self.ox_s.setValue(cell[0])
        self.oy_s.setValue(cell[1])
        if clear:
            self.trail.clear()
            self.points.clear()
        self.dirty_static = True

    def on_start_cell(self, cell):
        if self.auto_origin.isChecked():
            self.set_origin(cell, clear=True)

    def clear_trail(self):
        self.trail.clear()

    def clear_points(self):
        self.points.clear()

    def heading(self, d):
        if self.yaw0 is None or "yaw" not in d:
            return 0.0
        e = d["yaw"] - self.yaw0
        return (e + 180.0) % 360.0 - 180.0

    def world(self, d):
        if self.origin is None:
            self.origin = (d["odox"], d["odoy"])
            self.yaw0 = d.get("yaw")
        P = self.pitch.value()
        return (self.cell0[0] * P + d["odox"] - self.origin[0], self.cell0[1] * P + d["odoy"] - self.origin[1])

    def on_tel(self, t, d):
        if "odox" not in d or "odoy" not in d:
            return
        X, Y = self.world(d)
        th = self.heading(d)
        self.pose = (X, Y, th)
        if not self.trail or math.hypot(X - self.trail[-1][1], Y - self.trail[-1][2]) > 0.5:
            self.trail.append((t, X, Y))
        self.tof = tuple(d.get(k, -1) for k in ("d1", "d2", "d3", "d4"))
        a = math.radians(th)
        ca, sa = math.cos(a), math.sin(a)
        offs = self.offsets()
        mx = self.maxr.value()
        for i, dist in enumerate(self.tof):
            if 15 < dist < mx:
                bx, by = self.SENSOR_DIR[i]
                r = offs[i] + dist
                self.points.append((X + (bx * ca + by * sa) * r, Y + (-bx * sa + by * ca) * r))

    def _build_static(self):
        self.dirty_static = False
        m, P = self.maze, self.pitch.value()
        if self.sh_grid.isChecked():
            xs, ys = [], []
            for i in range(m.w + 1):
                xs += [(i - 0.5) * P, (i - 0.5) * P]
                ys += [-0.5 * P, (m.h - 0.5) * P]
            for j in range(m.h + 1):
                xs += [-0.5 * P, (m.w - 0.5) * P]
                ys += [(j - 0.5) * P, (j - 0.5) * P]
            self.grid_it.setData(np.array(xs), np.array(ys))
        else:
            self.grid_it.setData([], [])
        xs, ys = [], []
        if self.sh_walls.isChecked() and m.val:
            for y in range(m.h):
                for x in range(m.w):
                    for d in range(4):
                        if (d in (0, 1) or (d == 2 and y == 0) or (d == 3 and x == 0)) and m.wall(x, y, d):
                            cx, cy = x * P, y * P
                            h = P / 2
                            seg = {0: ((cx - h, cy + h), (cx + h, cy + h)), 1: ((cx + h, cy - h), (cx + h, cy + h)),
                                   2: ((cx - h, cy - h), (cx + h, cy - h)), 3: ((cx - h, cy - h), (cx - h, cy + h))}[d]
                            xs += [seg[0][0], seg[1][0]]
                            ys += [seg[0][1], seg[1][1]]
        self.walls_it.setData(np.array(xs, dtype=float), np.array(ys, dtype=float))
        sx, sy = self.cell0[0] * P, self.cell0[1] * P
        self.mark_it.setData([sx], [sy], symbol="+", pen=pg.mkPen(T["start"], width=2), brush=None)

    def fit_all(self):
        self.follow.setChecked(False)
        self.xy.getViewBox().autoRange()

    def zoom_cells(self):
        P = self.pitch.value()
        X, Y = self.pose[:2] if self.pose else (0.0, 0.0)
        vb = self.xy.getViewBox()
        vb.blockSignals(True)
        vb.setRange(xRange=(X - 1.5 * P, X + 1.5 * P), yRange=(Y - 1.5 * P, Y + 1.5 * P), padding=0)
        vb.blockSignals(False)
        self.follow.setChecked(True)

    def map_changed(self):
        self.dirty_static = True

    def refresh(self):
        if not self.isVisible():
            return
        if self.dirty_static:
            self._build_static()
        if self.sh_trail.isChecked() and len(self.trail) > 1:
            a = np.array(self.trail)
            self.path_it.setData(a[:, 1], a[:, 2])
        else:
            self.path_it.setData([], [])
        if self.sh_pts.isChecked() and self.points:
            a = np.array(self.points)
            self.pts_it.setData(a[:, 0], a[:, 1])
        else:
            self.pts_it.setData([], [])
        if self.pose:
            X, Y, th = self.pose
            a = math.radians(th)
            ca, sa = math.cos(a), math.sin(a)

            def w(bx, by):
                return X + bx * ca + by * sa, Y - bx * sa + by * ca
            hw, hl = 60, 75
            corners = [w(-hw, -hl), w(hw, -hl), w(hw, hl), w(-hw, hl), w(-hw, -hl)]
            self.body_it.setData([p[0] for p in corners], [p[1] for p in corners])
            tip = w(0, hl + 40)
            self.head_it.setData([X, tip[0]], [Y, tip[1]])
            if self.sh_rays.isChecked():
                xs, ys = [], []
                offs = self.offsets()
                for i, dist in enumerate(self.tof):
                    if 15 < dist < 4000:
                        bx, by = self.SENSOR_DIR[i]
                        p0 = w(bx * offs[i], by * offs[i])
                        p1 = w(bx * (offs[i] + dist), by * (offs[i] + dist))
                        xs += [p0[0], p1[0]]
                        ys += [p0[1], p1[1]]
                self.rays_it.setData(np.array(xs, dtype=float), np.array(ys, dtype=float))
            else:
                self.rays_it.setData([], [])
            if self.follow.isChecked():
                vb = self.xy.getViewBox()
                (x0, x1), (y0, y1) = vb.viewRange()
                hx, hy = (x1 - x0) / 2, (y1 - y0) / 2
                if hx > 5000 or hx < 50:
                    hx = hy = 1.5 * self.pitch.value()
                vb.blockSignals(True)
                vb.setRange(xRange=(X - hx, X + hx), yRange=(Y - hy, Y + hy), padding=0)
                vb.blockSignals(False)
        # time plots
        tmax, w_ = self.store.tmax, self.win.value()
        t0 = tmax - w_ if w_ > 0 else None
        for curve, k in ((self.c_x, "odox"), (self.c_y, "odoy"), (self.c_vx, "odo_vx"), (self.c_vy, "odo_vy"),
                         (self.c_v, "odo_v")):
            s = self.store.series.get(k)
            if s:
                t, v = s.view(t0)
                curve.setData(t, v)
        if w_ > 0:
            self.p_pos.setXRange(max(0, tmax - w_), max(tmax, w_), padding=0.01)

    def _mouse(self, pos):
        vb = self.xy.getViewBox()
        if not vb.sceneBoundingRect().contains(pos):
            return
        p = vb.mapSceneToView(pos)
        P = self.pitch.value()
        cx, cy = int(math.floor(p.x() / P + 0.5)), int(math.floor(p.y() / P + 0.5))
        self.coord.setText(f"x {p.x():7.0f}  y {p.y():7.0f} mm\ncell ({cx},{cy})")


# ============================================================ drive (manual control)
class JoyPad(QtWidgets.QWidget):
    moved = QtCore.pyqtSignal()

    def __init__(self):
        super().__init__()
        self.v = (0.0, 0.0)
        self.ext = None
        self.drag = False
        self.setMinimumSize(260, 260)
        self.setFocusPolicy(Qt.StrongFocus)

    def _radius(self):
        return min(self.width(), self.height()) / 2 - 16

    def _set(self, pos):
        r = self._radius()
        dx = (pos.x() - self.width() / 2) / r
        dy = -(pos.y() - self.height() / 2) / r
        m = math.hypot(dx, dy)
        if m > 1:
            dx, dy = dx / m, dy / m
        self.v = (dx, dy)
        self.update()
        self.moved.emit()

    def mousePressEvent(self, e):
        self.setFocus()
        self.drag = True
        self._set(e.pos())

    def mouseMoveEvent(self, e):
        if self.drag:
            self._set(e.pos())

    def mouseReleaseEvent(self, e):
        self.drag = False
        self.v = (0.0, 0.0)
        self.update()
        self.moved.emit()

    def show_ext(self, v):
        self.ext = v
        self.update()

    def paintEvent(self, _):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        c = QtCore.QPointF(self.width() / 2, self.height() / 2)
        r = self._radius()
        p.setPen(QtGui.QPen(qc("accent") if self.hasFocus() else qc("line"), 2))
        p.setBrush(qc("base"))
        p.drawEllipse(c, r, r)
        p.setPen(QtGui.QPen(qc("line"), 1, Qt.DashLine))
        p.drawEllipse(c, r / 2, r / 2)
        p.drawLine(QtCore.QPointF(c.x() - r, c.y()), QtCore.QPointF(c.x() + r, c.y()))
        p.drawLine(QtCore.QPointF(c.x(), c.y() - r), QtCore.QPointF(c.x(), c.y() + r))
        p.setPen(qc("dim"))
        for txt, dx, dy in (("FWD", 0, -1), ("BACK", 0, 1), ("LEFT", -1, 0), ("RIGHT", 1, 0)):
            p.drawText(QtCore.QRectF(c.x() + dx * (r - 22) - 30, c.y() + dy * (r - 12) - 9, 60, 18), Qt.AlignCenter, txt)
        v = self.ext if (self.ext is not None and not self.drag) else self.v
        k = QtCore.QPointF(c.x() + v[0] * r, c.y() - v[1] * r)
        p.setPen(QtGui.QPen(qc("accent"), 3))
        p.drawLine(c, k)
        p.setPen(QtGui.QPen(QtGui.QColor("#000000"), 1))
        p.setBrush(qc("accent"))
        p.drawEllipse(k, 16, 16)


class DriveTab(QtWidgets.QWidget):
    KEYS = {Qt.Key_W: "f", Qt.Key_Up: "f", Qt.Key_S: "b", Qt.Key_Down: "b", Qt.Key_A: "l", Qt.Key_Left: "l",
            Qt.Key_D: "r", Qt.Key_Right: "r", Qt.Key_Q: "ccw", Qt.Key_E: "cw", Qt.Key_Shift: "fast"}

    def __init__(self, main):
        super().__init__()
        self.main = main
        self.keys = set()
        self.last = (0.0, 0.0, 0.0)
        self.t_last = 0.0
        self.pad = JoyPad()
        self.rot = QtWidgets.QSlider(Qt.Horizontal)
        self.rot.setRange(-100, 100)
        self.rot.sliderReleased.connect(lambda: self.rot.setValue(0))
        self.kbd = QtWidgets.QCheckBox("Keyboard: W A S D / arrows, Q E rotate, Shift x2, Space stop")
        self.kbd.setChecked(True)
        self.cmd_l = QtWidgets.QLabel("vel 0.00, 0.00, 0")
        self.cmd_l.setObjectName("big")
        self.kbd_l = QtWidgets.QLabel(" ")
        left = QtWidgets.QVBoxLayout()
        left.addWidget(self.pad, 1)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(QtWidgets.QLabel("rotate ⟲"))
        row.addWidget(self.rot, 1)
        row.addWidget(QtWidgets.QLabel("⟳"))
        left.addLayout(row)
        left.addWidget(self.kbd)
        left.addWidget(self.kbd_l)
        left.addWidget(self.cmd_l)
        left.addWidget(hint("Drag the pad (springs back on release). Keys work while this tab is open and the "
                            "command line is not focused. The robot keeps the last command, so releasing sends "
                            "0,0,0; switching tab or window also stops it."))

        right = QtWidgets.QVBoxLayout()
        right.setAlignment(Qt.AlignTop)
        bstop = QtWidgets.QPushButton("STOP (vel 0,0,0)")
        bstop.setObjectName("estop")
        bstop.clicked.connect(self.stop)
        right.addWidget(bstop)
        g = QtWidgets.QGroupBox("Limits")
        gl = QtWidgets.QGridLayout(g)
        self.vmax = dspin(0.05, 1.2, 0.30, 2, 0.05, 110, " m/s")
        self.rmax = dspin(10, 780, 90, 0, 10, 110, " °/s")
        gl.addWidget(QtWidgets.QLabel("speed"), 0, 0)
        gl.addWidget(self.vmax, 0, 1)
        gl.addWidget(QtWidgets.QLabel("rotation"), 1, 0)
        gl.addWidget(self.rmax, 1, 1)
        right.addWidget(g)
        g = QtWidgets.QGroupBox("Heading hold")
        gl = QtWidgets.QGridLayout(g)
        self.hold_l = QtWidgets.QLabel("hold: ?")
        gl.addWidget(self.hold_l, 0, 0, 1, 4)
        for i, (txt, dd) in enumerate((("⟲ 90", -90), ("⟲ 15", -15), ("⟳ 15", 15), ("⟳ 90", 90))):
            b = QtWidgets.QPushButton(txt)
            b.clicked.connect(lambda _=False, a=dd: self.turn(a))
            gl.addWidget(b, 1, i)
        b = QtWidgets.QPushButton("Hold current yaw")
        b.clicked.connect(lambda: self.main.send(f"hold {self.main.tel.get('yaw', 0):.1f}"))
        gl.addWidget(b, 2, 0, 1, 2)
        b = QtWidgets.QPushButton("Hold off")
        b.clicked.connect(lambda: self.main.send("hold -1"))
        gl.addWidget(b, 2, 2, 1, 2)
        gl.addWidget(hint("Q/E and the slider need hold off."),
                     3, 0, 1, 4)
        right.addWidget(g)
        g = QtWidgets.QGroupBox("Mode")
        gl = QtWidgets.QGridLayout(g)
        for i, (txt, cmd) in enumerate((("Back to RC (rc)", "rc"), ("Auto strafe on", "auto 1"),
                                        ("Auto strafe off", "auto 0"))):
            b = QtWidgets.QPushButton(txt)
            b.clicked.connect(lambda _=False, c=cmd: self.main.send(c))
            gl.addWidget(b, i // 2, i % 2)
        gl.addWidget(hint("Driving by hand makes the maze position stale: Reset before solving."), 2, 0, 1, 2)
        right.addWidget(g)
        g = QtWidgets.QGroupBox("Wheel rpm (FL, FR, BL, BR)")
        gl = QtWidgets.QGridLayout(g)
        self.rpm = [dspin(-520, 520, 0, 0, 10, 70) for _ in range(4)]
        for i, (n, s) in enumerate(zip(("FL", "FR", "BL", "BR"), self.rpm)):
            gl.addWidget(QtWidgets.QLabel(n), i // 2, (i % 2) * 2)
            gl.addWidget(s, i // 2, (i % 2) * 2 + 1)
        b = QtWidgets.QPushButton("Send")
        b.clicked.connect(lambda: self.main.send("rpm " + ",".join(f"{s.value():.0f}" for s in self.rpm)))
        b0 = QtWidgets.QPushButton("Zero")
        b0.clicked.connect(self.zero_rpm)
        gl.addWidget(b, 2, 0, 1, 2)
        gl.addWidget(b0, 2, 2, 1, 2)
        right.addWidget(g)
        rw = QtWidgets.QWidget()
        rw.setLayout(right)
        rw.setFixedWidth(360)
        lay = QtWidgets.QHBoxLayout(self)
        lay.addLayout(left, 1)
        lay.addWidget(rw)

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(50)
        QtWidgets.QApplication.instance().installEventFilter(self)

    def set_hold(self, h):
        self.hold_l.setText("hold: off" if h is None else f"hold: {h:.1f}°")

    def turn(self, deg):
        base = self.main.rs["hold"] if self.main.rs["hold"] is not None else self.main.tel.get("yaw", 0.0)
        self.main.send(f"hold {(base + deg) % 360:.1f}")

    def zero_rpm(self):
        for s in self.rpm:
            s.setValue(0)
        self.main.send("rpm 0,0,0,0")

    def stop(self):
        self.keys.clear()
        self.rot.setValue(0)
        self.main.send("vel 0,0,0")
        self.last = (0.0, 0.0, 0.0)

    def eventFilter(self, obj, ev):
        et = ev.type()
        if et in (QtCore.QEvent.KeyPress, QtCore.QEvent.KeyRelease):
            if not self.keys_live():
                if et == QtCore.QEvent.KeyRelease and ev.key() in self.KEYS:
                    self.keys.discard(self.KEYS[ev.key()])
                return False
            k = ev.key()
            if k in self.KEYS:
                if not ev.isAutoRepeat():
                    (self.keys.add if et == QtCore.QEvent.KeyPress else self.keys.discard)(self.KEYS[k])
                return True
            if k == Qt.Key_Space:
                if et == QtCore.QEvent.KeyPress and not ev.isAutoRepeat():
                    self.stop()
                return True
        elif et == QtCore.QEvent.ApplicationDeactivate:
            self.keys.clear()
        return False

    def showEvent(self, e):
        QtCore.QTimer.singleShot(0, self.pad.setFocus)
        super().showEvent(e)

    def keys_live(self):
        fw = QtWidgets.QApplication.focusWidget()
        return (self.kbd.isChecked() and self.isVisible() and self.window().isActiveWindow() and
                not isinstance(fw, (QtWidgets.QLineEdit, QtWidgets.QAbstractSpinBox, QtWidgets.QPlainTextEdit)))

    def hideEvent(self, e):
        self.keys.clear()
        self.pad.v = (0.0, 0.0)
        self.rot.setValue(0)
        if self.last != (0.0, 0.0, 0.0):
            self.main.send("vel 0,0,0")
            self.last = (0.0, 0.0, 0.0)
        super().hideEvent(e)

    def tick(self):
        if not self.isVisible():
            return
        ks = self.keys
        live = self.keys_live()
        if not live:
            ks.clear()
        self.kbd_l.setText("keys: active" if live else "keys: off" if not self.kbd.isChecked() else
                           "keys: click the pad first (a text box has the keyboard)")
        if ks - {"fast"}:
            x = ("r" in ks) - ("l" in ks)
            y = ("f" in ks) - ("b" in ks)
            r = ("cw" in ks) - ("ccw" in ks)
            m = math.hypot(x, y)
            if m > 1:
                x, y = x / m, y / m
            self.pad.show_ext((x, y))
        else:
            x, y = self.pad.v
            r = self.rot.value() / 100.0
            self.pad.show_ext(None)
        boost = 2.0 if "fast" in ks else 1.0
        vmax = min(1.2, self.vmax.value() * boost)
        rmax = min(780.0, self.rmax.value() * boost)
        cmd = (round(x * vmax, 2), round(y * vmax, 2), round(r * rmax))
        self.cmd_l.setText(f"vel {cmd[0]:.2f}, {cmd[1]:.2f}, {cmd[2]:.0f}")
        now = time.monotonic()
        if cmd != self.last and now - self.t_last >= 0.08:
            if self.main.send(f"vel {cmd[0]:.2f},{cmd[1]:.2f},{cmd[2]:.0f}", quiet=True):
                self.last = cmd
                self.t_last = now


# ============================================================ tuning
class TuningTab(QtWidgets.QWidget):
    def __init__(self, main):
        super().__init__()
        self.main = main
        send = main.send
        lay = QtWidgets.QGridLayout(self)
        top = QtWidgets.QHBoxLayout()
        b = QtWidgets.QPushButton("Read all from the robot")
        b.clicked.connect(self.read_all)
        top.addWidget(b)
        top.addWidget(hint("Values sent here are live (RAM). ks and pitch are saved to flash by the robot; the "
                           "rest: copy into the sketch to keep them."))
        top.addStretch()
        lay.addLayout(top, 0, 0, 1, 2)

        # move profile
        g = QtWidgets.QGroupBox("Move profile (mv)")
        gl = QtWidgets.QGridLayout(g)
        self.mv = {}
        spec = [("kp", 0.5, 20, 3.0, 2, "position loop gain"), ("vmax", 0.05, 1.0, 0.4, 3, "max speed N/S (m/s)"),
                ("vcreep", 0.0, 1.0, 0.05, 3, "final creep speed (m/s)"), ("acc", 0.2, 10, 1.6, 2, "accel (m/s²)"),
                ("vmaxEW", 0.05, 1.0, 0.25, 3, "max speed E/W strafe (m/s)"), ("dec", 0.2, 10, 1.6, 2, "decel (m/s²)"),
                ("lag", 0, 200, 0, 0, "sensor lag compensation (ms)")]
        for i, (k, lo, hi, v, dec, tip) in enumerate(spec):
            l = QtWidgets.QLabel(k)
            l.setToolTip(tip)
            s = dspin(lo, hi, v, dec, None, 80)
            s.setToolTip(tip)
            gl.addWidget(l, i // 2, (i % 2) * 2)
            gl.addWidget(s, i // 2, (i % 2) * 2 + 1)
            self.mv[k] = s
        row = QtWidgets.QHBoxLayout()
        b = QtWidgets.QPushButton("Read")
        b.clicked.connect(lambda: send("mv"))
        b2 = QtWidgets.QPushButton("Send")
        b2.clicked.connect(lambda: send("mv " + ",".join(
            f"{self.mv[k].value():.{self.mv[k].decimals()}f}" for k in ("kp", "vmax", "vcreep", "acc", "vmaxEW", "dec", "lag"))))
        row.addWidget(b)
        row.addWidget(b2)
        gl.addLayout(row, 4, 0, 1, 4)
        lay.addWidget(g, 1, 0)

        # ks
        g = QtWidgets.QGroupBox("Wheel slip (ks)")
        gl = QtWidgets.QGridLayout(g)
        for c, txt in enumerate(("dir", "value", "learned n", "rejected", "spread", "conf")):
            l = QtWidgets.QLabel(txt)
            l.setObjectName("hint")
            gl.addWidget(l, 0, c)
        self.ks, self.ksinfo = {}, {}
        for r, d in enumerate("NESW", 1):
            gl.addWidget(QtWidgets.QLabel(d), r, 0)
            s = dspin(0.2, 1.5, 0.95 if d in "NS" else 0.75, 3, 0.01, 80)
            gl.addWidget(s, r, 1)
            self.ks[d] = s
            labs = [QtWidgets.QLabel("-") for _ in range(4)]
            for c, l in enumerate(labs, 2):
                l.setFont(mono(9))
                gl.addWidget(l, r, c)
            self.ksinfo[d] = labs
        self.kspos = QtWidgets.QLabel(" ")
        gl.addWidget(self.kspos, 5, 0, 1, 6)
        row = QtWidgets.QHBoxLayout()
        b = QtWidgets.QPushButton("Read")
        b.clicked.connect(lambda: send("ks"))
        b2 = QtWidgets.QPushButton("Send N,E,S,W")
        b2.setToolTip("Sets all 4 and restarts learning from these values")
        b2.clicked.connect(lambda: send("ks " + ",".join(f"{self.ks[d].value():.3f}" for d in "NESW")))
        b3 = QtWidgets.QPushButton("Clear learning (ks clr)")
        b3.setToolTip("Back to the values in the code; writes flash, only while stopped")
        b3.clicked.connect(lambda: self.confirm("Clear the learned wheel slip (writes flash)?", "ks clr"))
        row.addWidget(b)
        row.addWidget(b2)
        row.addWidget(b3)
        gl.addLayout(row, 6, 0, 1, 6)
        lay.addWidget(g, 1, 1)

        # heading PID
        g = QtWidgets.QGroupBox("Heading control")
        gl = QtWidgets.QGridLayout(g)
        self.pid = {}
        for r, (loop, name, lims) in enumerate((("yaw", "yaw-rate loop", (20, 50, 0.5)),
                                                ("ang", "heading loop", (50, 50, 2.0))), 0):
            gl.addWidget(QtWidgets.QLabel(name), r, 0)
            for c, (k, hi) in enumerate(zip(("kp", "ki", "kd"), lims)):
                s = dspin(0, hi, 0, 4 if k == "kd" else 3, None, 80)
                s.setPrefix(k + " ")
                s.setFixedWidth(120)
                gl.addWidget(s, r, 1 + c)
                self.pid[(loop, k)] = s
            b = QtWidgets.QPushButton("Send")
            b.clicked.connect(lambda _=False, lp=loop: send(f"{lp} " + ",".join(
                f"{self.pid[(lp, k)].value():.4f}" for k in ("kp", "ki", "kd"))))
            gl.addWidget(b, r, 4)
        b = QtWidgets.QPushButton("Read")
        b.clicked.connect(lambda: send("yaw"))
        gl.addWidget(b, 2, 0)
        lay.addWidget(g, 2, 0)

        # pitch
        g = QtWidgets.QGroupBox("Cell pitch")
        gl = QtWidgets.QGridLayout(g)
        self.pitch_l = QtWidgets.QLabel("-")
        self.pitch_l.setFont(mono(9))
        self.pitch_l.setWordWrap(True)
        gl.addWidget(self.pitch_l, 0, 0, 1, 4)
        self.pitch_s = dspin(150, 400, 235, 1, 0.5, 110, " mm")
        gl.addWidget(self.pitch_s, 1, 0)
        for c, (txt, fn) in enumerate((("Set by hand", lambda: send(f"pitch {self.pitch_s.value():.1f}")),
                                       ("Auto (learn)", lambda: send("pitch auto")),
                                       ("Clear", lambda: self.confirm("Reset the pitch to the default and learn again?",
                                                                      "pitch clr")),
                                       ("Read", lambda: send("pitch"))), 1):
            b = QtWidgets.QPushButton(txt)
            b.clicked.connect(fn)
            gl.addWidget(b, 1, c)
        gl.addWidget(hint("Changing it writes flash: only while stopped."), 2, 0, 1, 5)
        lay.addWidget(g, 2, 1)

        # solver options
        g = QtWidgets.QGroupBox("Solver")
        gl = QtWidgets.QGridLayout(g)
        self.st = {}
        rows = [("wf", "Wall following", [("On", "wf 1"), ("Off", "wf 0"), ("Left hand", "wf l"), ("Right hand", "wf r")]),
                ("fix", "Re-fix after SUSPECT", [("On", "fix 1"), ("Off", "fix 0")]),
                ("clock", "Run clock", [("On", "clock 1"), ("Off", "clock 0")])]
        for r, (key, name, btns) in enumerate(rows):
            gl.addWidget(QtWidgets.QLabel(name), r, 0)
            l = QtWidgets.QLabel("?")
            l.setFont(mono(9))
            l.setWordWrap(True)
            l.setMinimumWidth(60)
            gl.addWidget(l, r, 1)
            self.st[key] = l
            for c, (txt, cmd) in enumerate(btns, 2):
                b = QtWidgets.QPushButton(txt)
                b.clicked.connect(lambda _=False, cc=cmd: send(cc))
                gl.addWidget(b, r, c)
        lay.addWidget(g, 3, 0)

        g = QtWidgets.QGroupBox("Output")
        gl = QtWidgets.QGridLayout(g)
        for i, (txt, cmd) in enumerate((("Telemetry on", "tel 1"), ("Telemetry off", "tel 0"),
                                        ("Drive debug on", "mzdbg 1"), ("Drive debug off", "mzdbg 0"))):
            b = QtWidgets.QPushButton(txt)
            b.clicked.connect(lambda _=False, c=cmd: send(c))
            gl.addWidget(b, i // 2, i % 2)
        self.out_l = QtWidgets.QLabel(" ")
        gl.addWidget(self.out_l, 2, 0, 1, 2)
        lay.addWidget(g, 3, 1)
        lay.setRowStretch(4, 1)

    def confirm(self, text, cmd):
        if QtWidgets.QMessageBox.question(self, "Robot", text) == QtWidgets.QMessageBox.Yes:
            self.main.send(cmd)

    def read_all(self):
        for i, c in enumerate(("mv", "ks", "yaw", "pitch", "wf", "fix", "clock", "hold")):
            QtCore.QTimer.singleShot(90 * i, lambda cc=c: self.main.send(cc))

    def feed(self, line):
        m = RE_MV.match(line)
        if m:
            for k, v in zip(("kp", "vmax", "vcreep", "acc", "vmaxEW", "dec", "lag"), m.groups()):
                self.mv[k].setValue(float(v))
            return
        m = RE_KS.match(line)
        if m:
            d = m.group(1)
            self.ks[d].setValue(float(m.group(2)))
            for l, v in zip(self.ksinfo[d], (m.group(3), m.group(4), m.group(5) + " %", m.group(6))):
                l.setText(v)
            return
        m = RE_KS_POS.match(line)
        if m:
            self.kspos.setText(f"position uncertainty ±{m.group(1)} mm (E/W), ±{m.group(2)} mm (N/S)")
            return
        m = RE_PID.match(line)
        if m:
            v = [float(x) for x in m.groups()]
            for i, key in enumerate((("yaw", "kp"), ("yaw", "ki"), ("yaw", "kd"), ("ang", "kp"), ("ang", "ki"), ("ang", "kd"))):
                self.pid[key].setValue(v[i])
            return
        m = RE_PITCH.match(line)
        if m and (line.startswith("pitch") or line.startswith("PITCH")):
            self.pitch_l.setText(line[:150])
            self.pitch_l.setToolTip(line)
            self.pitch_s.setValue(float(m.group(1)))
            return
        m = RE_WF.match(line)
        if m:
            self.st["wf"].setText(f"{m.group(1)}, {m.group(2)} hand")
            return
        m = RE_FIX.match(line)
        if m:
            self.st["fix"].setText(m.group(1))
            return
        m = RE_CLOCK.match(line)
        if m:
            self.st["clock"].setText(line[6:].split(", hurry")[0])
            self.st["clock"].setToolTip(line)
            return
        if line in ("telemetry on", "telemetry off", "drive debug on", "drive debug off"):
            self.out_l.setText(line)


# ============================================================ calibration
class CalTab(QtWidgets.QWidget):
    def __init__(self, main):
        super().__init__()
        self.main = main
        send = main.send
        self._win = None
        self._fit_sensor = None
        left = QtWidgets.QVBoxLayout()
        left.setAlignment(Qt.AlignTop)

        g = QtWidgets.QGroupBox("IMU")
        gl = QtWidgets.QGridLayout(g)
        for i, (txt, cmd, tip) in enumerate((
                ("Mag cal start / stop (c)", "c", "rotate through all orientations for ~25 s, then 'c' again"),
                ("Mag on / off (m)", "m", "off = gyro only heading"),
                ("Level cal (l)", "l", "robot still on a flat surface, ~1 s"),
                ("Zero altitude (z)", "z", ""),
                ("Accel 6-pos start / abort (a)", "a", "motors off, keep still"),
                ("Capture position (n)", "n", "sample ~1 s in the shown position"))):
            b = QtWidgets.QPushButton(txt)
            b.setToolTip(tip)
            b.clicked.connect(lambda _=False, c=cmd: send(c))
            gl.addWidget(b, i // 2, i % 2)
        self.acc_l = QtWidgets.QLabel("accel cal: not running")
        self.acc_l.setWordWrap(True)
        self.acc_l.setObjectName("big")
        gl.addWidget(self.acc_l, 3, 0, 1, 2)
        left.addWidget(g)

        g = QtWidgets.QGroupBox("ToF calibration (tcal)")
        gl = QtWidgets.QGridLayout(g)
        self.sens = QtWidgets.QButtonGroup(self)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(QtWidgets.QLabel("sensor"))
        for i, n in enumerate(("0 front", "1 back", "2 left", "3 right")):
            rb = QtWidgets.QRadioButton(n)
            if i == 0:
                rb.setChecked(True)
            self.sens.addButton(rb, i)
            row.addWidget(rb)
        gl.addLayout(row, 0, 0, 1, 4)
        self.tmm = dspin(1, 2000, 100, 1, 10, 100, " mm")
        gl.addWidget(QtWidgets.QLabel("true distance (ruler)"), 1, 0)
        gl.addWidget(self.tmm, 1, 1)
        b = QtWidgets.QPushButton("Add point")
        b.clicked.connect(lambda: send(f"tcal {self.sens.checkedId()} {self.tmm.value():.1f}"))
        gl.addWidget(b, 1, 2)
        for c, (txt, fn) in enumerate((("Fit", lambda: send(f"tcal {self.sens.checkedId()} fit")),
                                       ("Clear points", lambda: send(f"tcal {self.sens.checkedId()} clr")),
                                       ("Print gains", lambda: send("tcal")))):
            b = QtWidgets.QPushButton(txt)
            b.clicked.connect(fn)
            gl.addWidget(b, 2, c)
        gl.addWidget(hint("Robot square to a wall, ruler from the sensor face to the wall. Spread the points "
                          "(e.g. 60 … 700 mm), 3 or more per sensor, then Fit. Wrong point? Clear points and redo "
                          "that sensor."), 3, 0, 1, 4)
        self.pts = QtWidgets.QTableWidget(0, 5)
        self.pts.setHorizontalHeaderLabels(["sensor", "#", "raw", "true", "residual"])
        self.pts.verticalHeader().setVisible(False)
        self.pts.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.pts.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.Stretch)
        self.pts.setMinimumHeight(170)
        gl.addWidget(self.pts, 4, 0, 1, 4)
        left.addWidget(g)

        g = QtWidgets.QGroupBox("Cell centre (ccal)")
        gl = QtWidgets.QHBoxLayout(g)
        b = QtWidgets.QPushButton("ccal")
        b.clicked.connect(lambda: send("ccal"))
        gl.addWidget(b)
        gl.addWidget(hint("Robot centred in a closed 4-wall cell, still."), 1)
        left.addWidget(g)

        right = QtWidgets.QVBoxLayout()
        g = QtWidgets.QGroupBox("Standstill window (win)")
        gl = QtWidgets.QVBoxLayout(g)
        b = QtWidgets.QPushButton("Take a window (win)")
        b.clicked.connect(lambda: send("win"))
        gl.addWidget(b)
        self.win = QtWidgets.QTableWidget(4, 6)
        self.win.setHorizontalHeaderLabels(["sensor", "avg mm", "kept/got", "state", "free cells", "raw"])
        self.win.verticalHeader().setVisible(False)
        self.win.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.win.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.Stretch)
        self.win.verticalHeader().setDefaultSectionSize(26)
        self.win.setFixedHeight(4 * 26 + self.win.horizontalHeader().sizeHint().height() + 6)
        for r, n in enumerate("FBLR"):
            self.win.setItem(r, 0, QtWidgets.QTableWidgetItem(n))
        gl.addWidget(self.win)
        self.win_l = QtWidgets.QLabel(" ")
        self.win_l.setFont(mono(9))
        self.win_l.setWordWrap(True)
        gl.addWidget(self.win_l)
        right.addWidget(g)
        g = QtWidgets.QGroupBox("Results to paste into the sketch")
        gl = QtWidgets.QVBoxLayout(g)
        self.out = QtWidgets.QPlainTextEdit()
        self.out.setReadOnly(True)
        self.out.setFont(mono(9))
        gl.addWidget(self.out, 1)
        row = QtWidgets.QHBoxLayout()
        b = QtWidgets.QPushButton("Copy all")
        b.clicked.connect(lambda: QtWidgets.QApplication.clipboard().setText(self.out.toPlainText()))
        b2 = QtWidgets.QPushButton("Clear")
        b2.clicked.connect(self.out.clear)
        row.addWidget(b)
        row.addWidget(b2)
        row.addStretch()
        gl.addLayout(row)
        right.addWidget(g, 1)
        lay = QtWidgets.QHBoxLayout(self)
        lw = QtWidgets.QWidget()
        lw.setLayout(left)
        lw.setMaximumWidth(560)
        lay.addWidget(lw, 1)
        lay.addLayout(right, 1)

    def _pt_row(self, sensor, idx):
        for r in range(self.pts.rowCount()):
            if self.pts.item(r, 0).text() == sensor and self.pts.item(r, 1).text() == str(idx):
                return r
        return None

    def feed(self, line):
        if RE_CAL.match(line):
            self.out.appendPlainText(line)
        m = RE_ACC_STEP.match(line)
        if m:
            self.acc_l.setText(f"accel cal step {m.group(1)}/6: {m.group(2)} → then 'Capture position'")
        elif line.startswith("ACC CAL done"):
            self.acc_l.setText("accel cal: done (active now)")
        elif line.startswith("ACC CAL aborted"):
            self.acc_l.setText("accel cal: aborted")
        m = RE_TCAL_PT.match(line)
        if m:
            s, i = m.group(1), int(m.group(2))
            r = self._pt_row(s, i)
            if r is None:
                r = self.pts.rowCount()
                self.pts.insertRow(r)
            for c, v in enumerate((s, str(i), m.group(3), m.group(4), "")):
                self.pts.setItem(r, c, QtWidgets.QTableWidgetItem(v))
            self.pts.scrollToBottom()
            return
        m = RE_TCAL_CLR.match(line)
        if m:
            for r in reversed(range(self.pts.rowCount())):
                if self.pts.item(r, 0).text() == m.group(1):
                    self.pts.removeRow(r)
            return
        m = RE_TCAL_FIT.match(line)
        if m:
            self._fit_sensor = m.group(1)
            return
        m = RE_TCAL_RES.match(line)
        if m and self._fit_sensor:
            for r in range(self.pts.rowCount()):
                if (self.pts.item(r, 0).text() == self._fit_sensor and
                        abs(float(self.pts.item(r, 2).text()) - float(m.group(1))) < 0.05 and
                        abs(float(self.pts.item(r, 3).text()) - float(m.group(2))) < 0.05):
                    it = QtWidgets.QTableWidgetItem(m.group(4))
                    it.setForeground(qc("ok") if abs(float(m.group(4))) <= 2.0 else qc("bad"))
                    self.pts.setItem(r, 4, it)
            self.out.appendPlainText("  " + line)
            return
        if line.startswith("max residual"):
            self.out.appendPlainText("  " + line)
            self._fit_sensor = None
            return
        # window block
        if line.startswith("WIN  sensor"):
            self._win = []
            return
        if self._win is not None:
            m = RE_WIN_ROW.match(line)
            if m:
                r = "FBLR".index(m.group(1))
                vals = (m.group(1), m.group(2), f"{m.group(3)}/{m.group(4)}", m.group(5), m.group(6), m.group(7))
                for c, v in enumerate(vals):
                    it = QtWidgets.QTableWidgetItem(v)
                    if c == 3:
                        it.setForeground(qc("bad") if "invalid" in v else qc("ok") if v.startswith("WALL") else qc("dim"))
                    self.win.setItem(r, c, it)
                return
            if line.startswith(("N/S offset", "cell value here", "steady range")):
                self._win.append(line)
                self.win_l.setText("\n".join(self._win))
                if line.startswith("steady range"):
                    self._win = None
                return
            self._win = None


# ============================================================ main window
class GCS(QtWidgets.QMainWindow):
    def __init__(self, app):
        super().__init__()
        self.app = app
        self.settings = QtCore.QSettings("maze-robot", "gcs")
        self.theme = self.settings.value("theme", "dark")
        apply_theme(app, self.theme)
        self.setWindowTitle("Maze robot GCS")
        self.link = SerialLink()
        self.link.line.connect(self.handle_line)
        self.link.state.connect(self.on_link)
        self.t0 = time.perf_counter()
        self.store = Store()
        self.tel = {}
        self.tel_count = 0
        self.tel_rate = 0.0
        self.prev_odo = None
        self.move_cols = list(DEFAULT_MOVE_COLS)
        self.logf = None
        self.rs = dict(started=False, stage="disconnected", map_src=None, solving=False, solve_t0=None, solve_end=None,
                       stopping=False, hurry=0, mode="flood fill", exploring=False, limp=False, save="", hold=None,
                       yaw0=None, last_rx=0.0)

        self.maze = MazeModel()
        self.dash = Dashboard()
        self.graphs = GraphTab(self.store)
        self.odo = OdoTab(self.store, self.maze)
        self.drive = DriveTab(self)
        self.tuning = TuningTab(self)
        self.cal = CalTab(self)

        self.tabs = QtWidgets.QTabWidget()
        self.tabs.addTab(self.dash, "Dashboard")
        self.tabs.addTab(self.graphs, "Graphs")
        self.tabs.addTab(self.odo, "Odometry")
        self.tabs.addTab(self.build_maze_tab(), "Maze")
        self.tabs.addTab(self.drive, "Drive")
        self.tabs.addTab(self.scroll(self.tuning), "Tuning")
        self.tabs.addTab(self.scroll(self.cal), "Calibration")

        self.console = Console()
        self.cmd = HistLine()
        self.cmd.setPlaceholderText("command (Enter = send, Up/Down = history, Tab/arrows = completion, F1 = list)")
        self.cmd.returnPressed.connect(self.send_line)
        bhelp = QtWidgets.QPushButton("Commands (F1)")
        bhelp.clicked.connect(self.show_help)
        cl = QtWidgets.QHBoxLayout()
        cl.addWidget(self.cmd, 1)
        cl.addWidget(bhelp)
        cw = QtWidgets.QWidget()
        cv = QtWidgets.QVBoxLayout(cw)
        cv.setContentsMargins(0, 0, 0, 0)
        cv.addWidget(self.console, 1)
        cv.addLayout(cl)

        self.split = QtWidgets.QSplitter(Qt.Vertical)
        self.split.addWidget(self.tabs)
        self.split.addWidget(cw)
        self.split.setStretchFactor(0, 4)
        self.split.setStretchFactor(1, 1)
        root = QtWidgets.QVBoxLayout()
        root.setContentsMargins(8, 6, 8, 4)
        root.addLayout(self.build_top())
        root.addLayout(self.build_chips())
        root.addWidget(self.split, 1)
        c = QtWidgets.QWidget()
        c.setLayout(root)
        self.setCentralWidget(c)
        self.status = QtWidgets.QLabel(" ")
        self.statusBar().addWidget(self.status, 1)

        for seq, fn in (("Esc", self.estop), ("Ctrl+D", self.toggle_theme), ("F5", lambda: self.send("map")),
                        ("Ctrl+L", self.cmd.setFocus), ("F1", self.show_help), ("Ctrl+S", self.save_csv)):
            sc = QtWidgets.QShortcut(QtGui.QKeySequence(seq), self)
            sc.setContext(Qt.ApplicationShortcut)
            sc.activated.connect(fn)

        self.st = QtCore.QTimer(self)
        self.st.timeout.connect(self.update_status)
        self.st.start(500)
        self.pt = QtCore.QTimer(self)
        self.pt.timeout.connect(self.refresh_ports)
        self.pt.start(2000)
        self.refresh_ports()
        self.restore()
        self.update_chips()
        self.console.add("GCS ready. BOOTSEL on the robot: 1st press = orientation (rolled = sides as in the code, pitched = "
                         "swapped), 2nd = map choice (nose down = saved map), 3rd = start. Before the start the robot "
                         "answers only map, smap and goal ('Saved map' on the Maze tab).", "sys")

    # ---------------------------------------------------------- UI builders
    @staticmethod
    def scroll(w):
        sa = QtWidgets.QScrollArea()
        sa.setWidget(w)
        sa.setWidgetResizable(True)
        sa.setFrameShape(QtWidgets.QFrame.NoFrame)
        return sa

    def build_top(self):
        self.port = QtWidgets.QComboBox()
        self.port.setMinimumWidth(170)
        self.port.setSizeAdjustPolicy(QtWidgets.QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.port.setMinimumContentsLength(14)
        self.baud = QtWidgets.QComboBox()
        self.baud.setEditable(True)
        self.baud.addItems(BAUDS)
        self.baud.setCurrentText("115200")
        self.btn_conn = QtWidgets.QPushButton("Connect")
        self.btn_conn.clicked.connect(self.toggle_conn)
        self.autorc = QtWidgets.QCheckBox("auto-reconnect")
        self.autorc.setToolTip("Reopen the port by itself when the robot is reset or replugged")
        self.autorc.setChecked(True)
        self.autorc.toggled.connect(lambda v: setattr(self.link, "auto", v))
        self.rec = QtWidgets.QCheckBox("log file")
        self.rec.setToolTip("Write every serial line to logs/ next to this program")
        self.rec.toggled.connect(self.toggle_record)
        b_clear = QtWidgets.QPushButton("Clear data")
        b_clear.setToolTip("Clear the graphs and the odometry path")
        b_clear.clicked.connect(self.clear_data)
        b_csv = QtWidgets.QPushButton("CSV")
        b_csv.setToolTip("Save the telemetry as CSV (Ctrl+S)")
        b_csv.clicked.connect(self.save_csv)
        self.b_theme = QtWidgets.QPushButton()
        self.b_theme.clicked.connect(self.toggle_theme)
        self.b_theme.setFixedWidth(36)
        self.b_theme.setToolTip("Dark / light (Ctrl+D)")
        estop = QtWidgets.QPushButton("E-STOP  (Esc)")
        estop.setObjectName("estop")
        estop.clicked.connect(self.estop)
        top = QtWidgets.QHBoxLayout()
        for w in (QtWidgets.QLabel("Port"), self.port, QtWidgets.QLabel("Baud"), self.baud, self.btn_conn, self.autorc,
                  self.rec, b_clear, b_csv, self.b_theme):
            top.addWidget(w)
        top.addStretch()
        top.addWidget(estop)
        return top

    def build_chips(self):
        row = QtWidgets.QHBoxLayout()
        row.setSpacing(6)
        self.chips = {}
        for k in ("conn", "robot", "solver", "cell", "map", "mode", "limp", "rate"):
            c = Chip("-")
            self.chips[k] = c
            row.addWidget(c)
        row.addStretch()
        return row

    def build_maze_tab(self):
        w = QtWidgets.QWidget()
        lay = QtWidgets.QHBoxLayout(w)
        self.mazew = MazeWidget(self.maze)
        self.mazew.goalRequested.connect(self.set_goal_xy)
        self.mazew.goRequested.connect(lambda d: self.send(f"go {d} {int(self.go_n.value())}"))
        self.table = QtWidgets.QTableWidget(0, len(self.move_cols))
        self.table.setHorizontalHeaderLabels(self.move_cols)
        self.table.verticalHeader().setVisible(False)
        self.table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.table.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectRows)
        self.table.setFont(mono(8))
        self.table.horizontalHeader().setDefaultSectionSize(52)
        self.table.itemSelectionChanged.connect(self.on_move_sel)
        sp = QtWidgets.QSplitter(Qt.Vertical)
        sp.addWidget(self.mazew)
        sp.addWidget(self.table)
        sp.setStretchFactor(0, 3)
        sp.setStretchFactor(1, 1)
        lay.addWidget(sp, 1)

        side = QtWidgets.QVBoxLayout()
        side.setAlignment(Qt.AlignTop)
        g = QtWidgets.QGroupBox("Run")
        gl = QtWidgets.QGridLayout(g)
        for i, (txt, cmd, tip) in enumerate((
                ("Solve / stop", "solve", "start solving; while solving: stop at the next cell (again = stop now)"),
                ("Stop now", "stop", "stop the move and the run immediately"),
                ("Reset…", None, "new start: map cleared, position = start cell, heading captured"),
                ("Map (F5)", "map", "ask the robot for its map"),
                ("Win", "win", "standstill window: 4 ToF averages"),
                ("Clear limp", "limp 0", "after a tilt kill"),
                ("Saved map", "smap", "show the map saved in flash (what a nose-down map choice loads); works before the start too"),
                ("Live map", "map", "back to the map in the robot's memory"))):
            b = QtWidgets.QPushButton(txt)
            b.setToolTip(tip)
            if cmd:
                b.clicked.connect(lambda _=False, c=cmd: self.send(c))
            else:
                b.clicked.connect(self.confirm_reset)
            gl.addWidget(b, i // 2, i % 2)
        self.auto_map = QtWidgets.QCheckBox("map after every move")
        self.auto_map.setToolTip("Ask for the map after every MOVE line")
        self.auto_map.setChecked(True)
        gl.addWidget(self.auto_map, 4, 0, 1, 2)
        side.addWidget(g)

        g = QtWidgets.QGroupBox("Map")
        gl = QtWidgets.QGridLayout(g)
        self.map_l = QtWidgets.QLabel("-")
        self.map_l.setWordWrap(True)
        gl.addWidget(self.map_l, 0, 0, 1, 2)
        self.sh = {}
        for i, (k, txt) in enumerate((("dist", "numbers"), ("route", "route"), ("unknown", "unknown"), ("trail", "trail"))):
            cb = QtWidgets.QCheckBox(txt)
            cb.setToolTip({"dist": "flood-fill distance to the goal in each cell",
                           "route": "the route the flood fill would take now (GCS estimate)",
                           "unknown": "dotted = edge not seen yet", "trail": "cells driven"}[k])
            cb.setChecked(True)
            cb.toggled.connect(lambda v, kk=k: (setattr(self.mazew, "show_" + kk, v), self.mazew.update()))
            gl.addWidget(cb, 1 + i // 2, i % 2)
        for i, (txt, fn) in enumerate((("Clear trail", self.clear_trail), ("Save map…", self.save_map),
                                       ("Open map…", self.open_map), ("Save image…", self.save_map_png))):
            b = QtWidgets.QPushButton(txt)
            b.clicked.connect(fn)
            gl.addWidget(b, 3 + i // 2, i % 2)
        side.addWidget(g)

        g = QtWidgets.QGroupBox("Goal (or double-click a cell)")
        gl = QtWidgets.QHBoxLayout(g)
        self.goal_x = dspin(0, 99, 12, 0, 1, 60)
        self.goal_y = dspin(0, 99, 12, 0, 1, 60)
        gl.addWidget(self.goal_x)
        gl.addWidget(self.goal_y)
        b = QtWidgets.QPushButton("Set")
        b.clicked.connect(lambda: self.set_goal_xy(int(self.goal_x.value()), int(self.goal_y.value())))
        gl.addWidget(b)
        side.addWidget(g)

        g = QtWidgets.QGroupBox("Cell move (go)")
        gl = QtWidgets.QGridLayout(g)
        self.go_n = dspin(1, 4, 1, 0, 1, 55)
        gl.addWidget(QtWidgets.QLabel("cells"), 0, 0)
        gl.addWidget(self.go_n, 0, 1)
        for txt, d, r, c in (("N ▲", "N", 1, 1), ("W ◀", "W", 2, 0), ("E ▶", "E", 2, 2), ("S ▼", "S", 3, 1)):
            b = QtWidgets.QPushButton(txt)
            b.clicked.connect(lambda _=False, dd=d: self.send(f"go {dd} {int(self.go_n.value())}"))
            gl.addWidget(b, r, c)
        ak = QtWidgets.QCheckBox("arrow keys move")
        ak.setToolTip("Click the map first, then the arrow keys send 'go' moves")
        ak.toggled.connect(lambda v: setattr(self.mazew, "arrow_keys", v))
        gl.addWidget(ak, 4, 0, 1, 3)
        side.addWidget(g)

        g = QtWidgets.QGroupBox("Re-fix now")
        gl = QtWidgets.QHBoxLayout(g)
        for txt, cmd in (("on N/S walls", "fix ns"), ("on E/W walls", "fix ew")):
            b = QtWidgets.QPushButton(txt)
            b.clicked.connect(lambda _=False, c=cmd: self.send(c))
            gl.addWidget(b)
        side.addWidget(g)
        sw = QtWidgets.QWidget()
        sw.setLayout(side)
        sw.setFixedWidth(320)
        lay.addWidget(sw)
        return w

    # ---------------------------------------------------------- settings / theme
    def restore(self):
        g = self.settings.value("geometry")
        if g is not None:
            self.restoreGeometry(g)
        else:
            ag = QtWidgets.QApplication.primaryScreen().availableGeometry()
            self.resize(min(1440, int(ag.width() * 0.92)), min(940, int(ag.height() * 0.9)))
            self.split.setSizes([700, 190])
        s = self.settings.value("split")
        if s is not None:
            self.split.restoreState(s)
        self.baud.setCurrentText(self.settings.value("baud", "115200"))
        port = self.settings.value("port", "")
        i = self.port.findData(port)
        if i >= 0:
            self.port.setCurrentIndex(i)
        self.tabs.setCurrentIndex(int(self.settings.value("tab", 0)))
        self.b_theme.setText("☀" if self.theme == "dark" else "☾")

    def closeEvent(self, e):
        self.settings.setValue("geometry", self.saveGeometry())
        self.settings.setValue("split", self.split.saveState())
        self.settings.setValue("baud", self.baud.currentText())
        self.settings.setValue("port", self.port.currentData() or "")
        self.settings.setValue("tab", self.tabs.currentIndex())
        self.settings.setValue("theme", self.theme)
        if self.drive.last != (0.0, 0.0, 0.0):
            self.link.write("vel 0,0,0")
        self.link.close()
        if self.logf:
            self.logf.close()
        e.accept()

    def toggle_theme(self):
        self.theme = "light" if self.theme == "dark" else "dark"
        apply_theme(self.app, self.theme)
        self.b_theme.setText("☀" if self.theme == "dark" else "☾")
        for c in self.chips.values():
            c.restyle()
        self.graphs.restyle()
        self.odo.restyle()
        self.console.rerender()
        self.update()
        for wdg in (self.mazew, self.dash.canvas, self.drive.pad):
            wdg.update()

    # ---------------------------------------------------------- serial
    def refresh_ports(self):
        if self.link.is_open:
            return
        cur = self.port.currentData() or self.settings.value("port", "")
        ports = sorted(serial.tools.list_ports.comports(), key=lambda p: p.device)
        sig = [(p.device, p.description) for p in ports]
        if sig == getattr(self, "_port_sig", None):
            return
        self._port_sig = sig
        self.port.blockSignals(True)
        self.port.clear()
        for p in ports:
            desc = p.description if p.description and p.description != "n/a" else ""
            self.port.addItem(f"{p.device}  {desc}".strip(), p.device)
        i = self.port.findData(cur)
        if i >= 0:
            self.port.setCurrentIndex(i)
        else:
            for j, p in enumerate(ports):                     # pick the Pico if there is one
                if (p.vid == 0x2E8A) or "pico" in (p.description or "").lower():
                    self.port.setCurrentIndex(j)
                    break
        self.port.blockSignals(False)

    def toggle_conn(self):
        if self.link.want:
            self.link.close()
            return
        port = self.port.currentData() or self.port.currentText().split()[0] if self.port.currentText() else ""
        if not port:
            self.console.add("no serial port selected", "warn")
            return
        try:
            baud = int(self.baud.currentText())
        except ValueError:
            baud = 115200
        self.settings.setValue("port", port)
        self.link.open(port, baud)

    def on_link(self, ok, msg):
        self.console.add("-- " + msg, "sys" if ok else "warn")
        self.btn_conn.setText("Disconnect" if (ok or self.link.want) else "Connect")
        self.port.setEnabled(not (ok or self.link.want))
        self.baud.setEnabled(not (ok or self.link.want))
        if ok:
            self.rs["started"] = False
            self.rs["synced"] = True                    # asked right away: the robot answers map / goal before the start too
            self.rs["stage"] = "waiting"
            QtCore.QTimer.singleShot(700, lambda: self.send("map", quiet=True))
            QtCore.QTimer.singleShot(850, lambda: self.send("goal", quiet=True))
        else:
            self.rs["stage"] = "disconnected"
            self._port_sig = None
        self.update_chips()

    def send(self, cmd, quiet=False):
        if not self.link.is_open:
            if not quiet:
                self.console.add("not connected: " + cmd, "warn")
            return False
        if not self.link.write(cmd):
            return False
        self.console.add(">> " + cmd, "echo" if quiet else "sent")
        if self.logf:
            self.logf.write(f"{time.time():.3f} >> {cmd}\n")
        if not self.rs["started"] and not quiet and cmd.split()[0].lower() not in ("map", "smap", "goal"):
            self.console.add("   (robot not started yet: before the 2nd BOOTSEL press it answers only map, smap and goal)", "note")
        return True

    def send_line(self):
        s = self.cmd.text().strip()
        if s:
            self.cmd.push(s)
            self.send(s)
        self.cmd.clear()

    def estop(self):
        self.drive.keys.clear()
        self.drive.last = (0.0, 0.0, 0.0)
        self.send("stop")
        self.send("rpm 0,0,0,0")

    def confirm_reset(self):
        if QtWidgets.QMessageBox.question(
                self, "Reset", "New start: clear the map, position = start cell, heading captured?\n"
                               "Put the robot on the start cell facing N first.") == QtWidgets.QMessageBox.Yes:
            self.send("reset")

    def toggle_record(self, on):
        if on:
            d = os.path.join(APP_DIR, "logs")
            os.makedirs(d, exist_ok=True)
            path = os.path.join(d, time.strftime("robot_%Y%m%d_%H%M%S.log"))
            self.logf = open(path, "w", encoding="utf-8", buffering=1)
            self.console.add(f"-- recording to {path}", "sys")
        elif self.logf:
            self.logf.close()
            self.logf = None
            self.console.add("-- recording stopped", "sys")

    # ---------------------------------------------------------- parsing
    def handle_line(self, raw):
        line = raw.strip()
        if self.logf:
            self.logf.write(f"{time.time():.3f} {raw}\n")
        if not line:
            if self.maze._ascii is not None:
                self.maze.feed(raw, line)
            return
        self.rs["last_rx"] = time.time()
        stamp = self.maze.stamp
        in_map = self.maze.feed(raw, line)
        if self.maze.stamp != stamp:                 # a map print was completed
            self.map_updated()
        if in_map:
            self.console.add(raw.rstrip(), "map")
            return
        if line.startswith("sp1:"):
            self.parse_tel(line)
            self.console.add(line, "tel")
            return
        if line.startswith("MOVEHDR,"):
            self.move_cols = line.split(",")[1:]
            self.table.setColumnCount(len(self.move_cols))
            self.table.setHorizontalHeaderLabels(self.move_cols)
            self.console.add(line, "move")
            return
        if line.startswith("MOVE,"):
            self.on_move(line)
            self.console.add(line, "move")
            return
        self.parse_state(line)
        self.tuning.feed(line)
        self.cal.feed(line)
        self.console.add(line, self.classify(line))

    @staticmethod
    def classify(line):
        if line.startswith(("OK vel", "OK set")):
            return "echo"
        if line.startswith(("not started yet", "SAVED MAP: none", "ORIENTATION: not clear")):
            return "note"
        if line.startswith(("DRV", "PS ", "PLAN at", "WF at", "KS N:", "KS E:", "KS S:", "KS W:")):
            return "dbg"
        if (line.startswith(("WARN", "ABORT", "LIMP:", "usage:", "MOVE ")) or "refus" in line or "invalid" in line
                or "MISSING" in line or "Not applied" in line or "ignored" in line or "gave up" in line
                or line.startswith("SOLVE") and ("lost" in line or "stuck" in line or "no path" in line)):
            return "warn"
        if line.startswith(("SOLVE GOAL", "MAP saved", "OK ")) or "(active now)" in line:
            return "good"
        return "info"

    def parse_state(self, line):
        rs = self.rs
        if not rs["started"] and line.startswith(("START cell", "SOLVE", "OK", "SENSORS", "KS:", "MOVE")):
            rs["started"] = True
        if line.startswith("SAVED MAP (flash)"):
            self.maze.next_source = "saved map in flash"
        if line.startswith("ORIENTATION:") and "not clear" not in line:
            rs["stage"] = "oriented"
            rs["orient"] = "swapped" if "(swapped)" in line else "as in the code"
            QtCore.QTimer.singleShot(150, lambda: self.send("map", quiet=True))   # the grid may have turned round
        if line.startswith("BOOTSEL held: choices cleared"):
            rs["stage"] = "waiting"
            rs["map_src"] = None
        if line.startswith("MAP CHOICE:"):
            rs["map_src"] = "saved" if "saved map loaded" in line else "new"
            rs["stage"] = "chosen"
            QtCore.QTimer.singleShot(150, lambda: self.send("map", quiet=True))
        elif line.startswith("MAP saved"):
            m = RE_MAP_SAVED.match(line)
            rs["save"] = f"saved {m.group(1) if m else '?'} cells {time.strftime('%H:%M:%S')}"
        elif line.startswith("MAP: saved map removed"):
            rs["save"] = "saved map removed"
        m = RE_START.match(line)
        if m:
            cell = (int(m.group(1)), int(m.group(2)))
            self.maze.robot = cell
            self.maze.start = cell
            self.maze.trail = [cell]
            rs["yaw0"] = self.tel.get("yaw")
            self.odo.on_start_cell(cell)
            self.maze.recompute()
            self.mazew.update()
            QtCore.QTimer.singleShot(150, lambda: self.send("map", quiet=True))
        m = RE_GOAL.search(line)
        if m and line.startswith(("goal", "SOLVE start", "ORIENTATION:")):
            self.maze.goal = (int(m.group(1)), int(m.group(2)))
            self.goal_x.setValue(self.maze.goal[0])
            self.goal_y.setValue(self.maze.goal[1])
            self.maze.recompute()
            self.mazew.update()
        if RE_SOLVE_START.match(line):
            rs.update(solving=True, solve_t0=time.time(), solve_end=None, stopping=False, hurry=0, exploring=False,
                      save="")
            if "wall following" in line:
                rs["mode"] = "wall follow"
            else:
                rs["mode"] = "flood fill"
        elif line.startswith("SOLVE stopping") or line.startswith("TIME "):
            rs["stopping"] = True
        elif line.startswith("SOLVE (saved map): no known-open path"):
            rs["exploring"] = True
        else:
            m = RE_SOLVE_END.match(line)
            if m:
                rs.update(solving=False, stopping=False, solve_end=(m.group(1), int(m.group(4)), float(m.group(5))),
                          save="saving…")
                QtCore.QTimer.singleShot(300, lambda: self.send("map", quiet=True))
        m = RE_HURRY.match(line)
        if m:
            rs["hurry"] = int(m.group(1))
        m = RE_REPOS.match(line)
        if m:                                       # the robot moved its own cell estimate (re-fix / recover)
            self.maze.robot = (int(m.group(1)), int(m.group(2)))
            self.maze.trail.append(self.maze.robot)
            self.maze.recompute()
            self.mazew.update()
        if line.startswith("WALL FOLLOW: flood fill"):
            rs["mode"] = "wall follow"
        elif line.startswith("FLOOD FILL again"):
            rs["mode"] = "flood fill"
        if line.startswith("LIMP: tilted"):
            rs["limp"] = True
        elif line.startswith("LIMP cleared") or line.startswith("limp 0"):
            rs["limp"] = False
        elif line.startswith("limp 1"):
            rs["limp"] = True
        m = RE_HOLD.match(line)
        if m:
            rs["hold"] = float(m.group(1))
        elif line == "hold off":
            rs["hold"] = None
        if m or line == "hold off":
            self.drive.set_hold(rs["hold"])
            self.dash.canvas.hold = rs["hold"]
        m = RE_PITCH.match(line) or RE_PITCH0.match(line)
        if m:
            self.odo.set_pitch(float(m.group(1)))
        m = RE_CCAL.match(line)
        if m:
            vals = [fnum(v.strip().rstrip("f")) for v in m.group(1).split(",")]
            self.odo.ccal(vals)
        if line.startswith(("OK map cleared", "BOOTSEL (long)")):
            self.maze.trail = []
            rs["exploring"] = False
        self.update_chips()

    def parse_tel(self, line):
        t = time.perf_counter() - self.t0
        d = {}
        for part in line.split(","):
            k, sep, v = part.partition(":")
            if sep:
                try:
                    d[k.strip()] = float(v)
                except ValueError:
                    pass
        if not d:
            return
        for i in range(1, 5):
            if f"sp{i}" in d and f"rpm{i}" in d:
                d[f"err{i}"] = d[f"sp{i}"] - d[f"rpm{i}"]
        if "odox" in d and "odoy" in d:
            if self.prev_odo is not None and t - self.prev_odo[0] > 1e-3:
                dt = t - self.prev_odo[0]
                d["odo_vx"] = (d["odox"] - self.prev_odo[1]) / dt
                d["odo_vy"] = (d["odoy"] - self.prev_odo[2]) / dt
                d["odo_v"] = math.hypot(d["odo_vx"], d["odo_vy"])
            self.prev_odo = (t, d["odox"], d["odoy"])
        if not self.rs.get("synced"):              # first data after connecting: take the grid size and goal from the robot
            self.rs["synced"] = True
            QtCore.QTimer.singleShot(100, lambda: self.send("map", quiet=True))
            QtCore.QTimer.singleShot(250, lambda: self.send("goal", quiet=True))
        self.rs["started"] = True
        if self.rs["stage"] in ("waiting", "chosen"):
            self.rs["stage"] = "running"
        self.tel = d
        self.store.last = d
        self.tel_count += 1
        for k in self.store.add(t, d):
            self.graphs.add_channel(k)
        self.dash.set_tel(d)
        self.odo.on_tel(t, d)
        if self.rs["yaw0"] is not None and "yaw" in d:
            self.mazew.heading = (d["yaw"] - self.rs["yaw0"] + 180.0) % 360.0 - 180.0
            if self.tabs.currentIndex() == 3:
                self.mazew.update()

    def on_move(self, line):
        parts = line.split(",")[1:]
        row = dict(zip(self.move_cols, parts))
        r = self.table.rowCount()
        if r >= 500:
            self.table.removeRow(0)
            r -= 1
        self.table.insertRow(r)
        for c, v in enumerate(parts[:self.table.columnCount()]):
            it = QtWidgets.QTableWidgetItem(v)
            if c < len(self.move_cols) and self.move_cols[c] == "result":
                it.setForeground(qc("ok") if v.startswith("OK") or v == "FIXED" else
                                 qc("warn") if v in ("SUSPECT", "NOFIX") else qc("bad"))
            self.table.setItem(r, c, it)
        self.table.scrollToBottom()
        try:
            pos = (int(row["x"]), int(row["y"]))
            self.maze.robot = pos
            if not self.maze.trail or self.maze.trail[-1] != pos:
                self.maze.trail.append(pos)
            self.maze.recompute()
            self.mazew.update()
        except (KeyError, ValueError):
            pass
        if self.auto_map.isChecked():
            QtCore.QTimer.singleShot(120, lambda: self.send("map", quiet=True))
        self.update_chips()

    def on_move_sel(self):
        rows = {i.row() for i in self.table.selectedItems()}
        hl = []
        for r in rows:
            try:
                g = {self.move_cols[c]: self.table.item(r, c).text() for c in range(self.table.columnCount())
                     if self.table.item(r, c)}
                hl += [(int(g["sx"]), int(g["sy"])), (int(g["x"]), int(g["y"]))]
            except (KeyError, ValueError, IndexError):
                pass
        self.maze.highlight = hl
        self.mazew.update()

    def map_updated(self):
        m = self.maze
        self.goal_x.setMaximum(m.w - 1)                 # grid size comes from the robot's map print
        self.goal_y.setMaximum(m.h - 1)
        self.mazew.update()
        self.odo.map_changed()
        if m.val:
            r = (f"{len(m.route) - 1} cells, " + ("all known" if m.route_known else "unknown = open")) if m.route else "none"
            self.map_l.setText(f"{m.w}x{m.h}, {m.visited_count()} cells visited\nroute: {r}"
                               + (f"\nsource: {m.source}" if m.source != "robot" else ""))
        self.update_chips()

    # ---------------------------------------------------------- maze helpers
    def set_goal_xy(self, x, y):
        self.goal_x.setValue(x)
        self.goal_y.setValue(y)
        self.send(f"goal {x} {y}")

    def clear_trail(self):
        self.maze.trail = [self.maze.robot]
        self.mazew.update()

    def save_map(self):
        if not self.maze.val:
            return
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Save map", time.strftime("maze_%Y%m%d_%H%M%S.json"),
                                                        "Map (*.json)")
        if path:
            with open(path, "w", encoding="utf-8") as f:
                json.dump(self.maze.to_json(), f)

    def open_map(self):
        path, _ = QtWidgets.QFileDialog.getOpenFileName(self, "Open map", "", "Map (*.json)")
        if not path:
            return
        try:
            with open(path, encoding="utf-8") as f:
                self.maze.from_json(json.load(f), os.path.basename(path))
        except Exception as e:
            QtWidgets.QMessageBox.warning(self, "Open map", str(e))
            return
        self.map_updated()

    def save_map_png(self):
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Save image", time.strftime("maze_%Y%m%d_%H%M%S.png"),
                                                        "PNG (*.png)")
        if path:
            self.mazew.grab().save(path)

    # ---------------------------------------------------------- status
    def update_chips(self):
        rs, ch = self.rs, self.chips
        if self.link.is_open:
            ch["conn"].set(f"● {self.link.port}", "ok")
        elif self.link.want:
            ch["conn"].set("● reconnecting…", "warn")
        else:
            ch["conn"].set("○ disconnected", "dim")
        st = rs["stage"]
        if st == "disconnected":
            ch["robot"].set("robot: -", "dim")
        elif not rs["started"] and st == "waiting":
            ch["robot"].set("BOOTSEL 1st = orientation: roll = as in code, pitch = swapped", "warn")
        elif not rs["started"] and st == "oriented":
            ch["robot"].set(f"orientation {rs.get('orient', '?')}: BOOTSEL 2nd = map (nose down = saved)", "warn")
        elif not rs["started"] and st == "chosen":
            ch["robot"].set(f"{rs['map_src']} map chosen: press BOOTSEL again to start", "warn")
        else:
            ch["robot"].set("robot running", "ok")
        if rs["solving"]:
            el = time.time() - rs["solve_t0"]
            ch["solver"].set(f"solving {el:5.1f} s" + (" (stopping)" if rs["stopping"] else ""), "accent")
        elif rs["solve_end"]:
            why, n, t = rs["solve_end"]
            ch["solver"].set(f"{why[:28]}: {n} cmds, {t:.1f} s", "ok" if why.startswith("GOAL") else "warn")
        else:
            ch["solver"].set("solver idle", "dim")
        ch["cell"].set(f"cell {self.maze.robot} → goal {self.maze.goal}", "dim")
        src = rs["map_src"] or "?"
        ch["map"].set(f"map: {src}" + (f" | {rs['save']}" if rs["save"] else ""),
                      "ok" if rs["save"].startswith("saved ") else "warn" if rs["save"].startswith("saving") else "dim")
        mode = rs["mode"] + (" (exploring)" if rs["exploring"] else "") + (f" | hurry {rs['hurry']}" if rs["hurry"] else "")
        ch["mode"].set(mode, "warn" if rs["mode"] == "wall follow" or rs["hurry"] else "dim")
        ch["limp"].set("LIMP" if rs["limp"] else "not limp", "bad" if rs["limp"] else "dim")
        ch["rate"].set(f"tel {self.tel_rate:.1f} Hz", "ok" if self.tel_rate > 1 else "dim")
        d = self.dash.lab
        d["solver"].setText(ch["solver"].text())
        d["time"].setText(f"{time.time() - rs['solve_t0']:.1f} s" if rs["solving"] else
                          (f"{rs['solve_end'][2]:.1f} s" if rs["solve_end"] else "-"))
        d["cell"].setText(str(self.maze.robot))
        d["goal"].setText(str(self.maze.goal))
        d["map"].setText(ch["map"].text()[5:])
        d["hurry"].setText(str(rs["hurry"]))
        d["mode"].setText(mode)

    def update_status(self):
        self.tel_rate = self.tel_count * 2.0
        self.tel_count = 0
        s = []
        if self.tel:
            s.append(f"PID {self.tel.get('hz', 0):.0f} Hz | ToF {self.tel.get('tof_hz', 0):.0f} Hz | "
                     f"yaw {self.tel.get('yaw', 0):.1f} | F {self.tel.get('d1', 0):.0f} B {self.tel.get('d2', 0):.0f} "
                     f"L {self.tel.get('d3', 0):.0f} R {self.tel.get('d4', 0):.0f} mm")
        if self.link.is_open and time.time() - self.rs["last_rx"] > 3 and self.rs["started"]:
            s.append("no data for 3 s")
        self.status.setText("   ".join(s))
        self.update_chips()

    # ---------------------------------------------------------- misc
    def clear_data(self):
        self.t0 = time.perf_counter()
        self.store.clear()
        self.prev_odo = None
        self.odo.clear_trail()
        self.odo.clear_points()

    def save_csv(self):
        if not self.store.rows:
            self.console.add("no telemetry to save", "warn")
            return
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Save telemetry",
                                                        time.strftime("telemetry_%Y%m%d_%H%M%S.csv"), "CSV (*.csv)")
        if not path:
            return
        keys = sorted({k for _, d in self.store.rows for k in d})
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t"] + keys)
            for t, d in self.store.rows:
                w.writerow([f"{t:.3f}"] + [d.get(k, "") for k in keys])
        self.console.add(f"-- saved {len(self.store.rows)} rows to {path}", "sys")

    def show_help(self):
        dlg = QtWidgets.QDialog(self)
        dlg.setWindowTitle("Robot commands")
        dlg.resize(720, 640)
        t = QtWidgets.QTableWidget(len(COMMANDS), 2)
        t.setHorizontalHeaderLabels(["command", "what it does"])
        t.verticalHeader().setVisible(False)
        t.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        t.horizontalHeader().setSectionResizeMode(1, QtWidgets.QHeaderView.Stretch)
        t.setFont(mono(9))
        for r, (c, d) in enumerate(COMMANDS):
            t.setItem(r, 0, QtWidgets.QTableWidgetItem(c))
            t.setItem(r, 1, QtWidgets.QTableWidgetItem(d))
        t.resizeColumnToContents(0)
        t.cellDoubleClicked.connect(lambda r, _c: (self.cmd.setText(COMMANDS[r][0].split(" [")[0].split(" ")[0] + " "),
                                                   dlg.accept(), self.cmd.setFocus()))
        lay = QtWidgets.QVBoxLayout(dlg)
        lay.addWidget(hint("Double-click a command to put it on the command line. Keys: Esc = E-STOP, Ctrl+D = "
                           "dark/light, F5 = request map, Ctrl+L = command line, Ctrl+S = save CSV."))
        lay.addWidget(t)
        dlg.exec_()


def main():
    QtCore.QCoreApplication.setAttribute(Qt.AA_EnableHighDpiScaling, True)
    QtCore.QCoreApplication.setAttribute(Qt.AA_UseHighDpiPixmaps, True)
    pg.setConfigOptions(antialias=True)
    app = QtWidgets.QApplication(sys.argv)
    w = GCS(app)
    w.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
