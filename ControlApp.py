#!/usr/bin/env python3
"""GCS for the RP2040 mecanum maze robot (serial 115200).

pip install pyqt5 matplotlib pyserial

Tabs: Plot | Dashboard | Maze | Control | Calibration. Console + command line always at the bottom.
Note: the firmware ignores serial until the BOOTSEL press (g_started), so press it first.
"""
import csv
import html
import math
import re
import sys
import time
from collections import deque

import serial
import serial.tools.list_ports
from PyQt5 import QtCore, QtGui, QtWidgets
from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as Canvas
from matplotlib.collections import LineCollection
from matplotlib.figure import Figure
from matplotlib.patches import Rectangle

MAXPTS = 20000
BAUDS = ["9600", "19200", "38400", "57600", "115200", "230400", "460800", "921600", "2000000"]
RPM_MAX = 520.0
DEFAULT_MOVE_COLS = ["sx", "sy", "dir", "n", "gate", "free", "A0", "B0", "kA", "kB", "e0", "T", "s",
                     "F", "B", "L", "R", "err", "corr", "ms", "result", "nDone", "x", "y"]

RE_MAP_HDR = re.compile(r"^MAP (\d+)x(\d+), robot \((-?\d+),(-?\d+)\), start \((-?\d+),(-?\d+)\)")
RE_MAP_ROW = re.compile(r"^\s*(\d+):((?:\s*\d+)+)\s*$")
RE_GOAL = re.compile(r"goal \((-?\d+),(-?\d+)\)")
RE_START = re.compile(r"^START cell \((-?\d+),(-?\d+)\)")
RE_CAL = re.compile(r"^(MAG CAL done|ACC CAL done|LEVEL done|CCAL done|static float |TCAL \w+ fit)")


# ============================================================ widgets
class HistLine(QtWidgets.QLineEdit):
    """Command line with up/down history."""
    def __init__(self):
        super().__init__()
        self.hist = []
        self.idx = 0

    def push(self, s):
        if s and (not self.hist or self.hist[-1] != s):
            self.hist.append(s)
        self.idx = len(self.hist)

    def keyPressEvent(self, e):
        if e.key() == QtCore.Qt.Key_Up and self.hist:
            self.idx = max(0, self.idx - 1)
            self.setText(self.hist[self.idx])
        elif e.key() == QtCore.Qt.Key_Down and self.hist:
            self.idx = min(len(self.hist), self.idx + 1)
            self.setText(self.hist[self.idx] if self.idx < len(self.hist) else "")
        else:
            super().keyPressEvent(e)


class Dashboard(QtWidgets.QWidget):
    """Top-down robot: wheel setpoint/measured rpm, 4 ToF rays, yaw compass, attitude numbers."""
    def __init__(self):
        super().__init__()
        self.t = {}
        self.setMinimumSize(560, 440)

    def set_tel(self, d):
        self.t = d
        self.update()

    def g(self, k, default=0.0):
        return self.t.get(k, default)

    def paintEvent(self, _):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        w, h = self.width(), self.height()
        cx, cy = w * 0.38, h * 0.5
        bw, bl = 110, 140                       # body width / length
        pal = self.palette()
        fg = pal.color(QtGui.QPalette.WindowText)
        p.setPen(QtGui.QPen(fg, 2))
        p.setBrush(QtCore.Qt.NoBrush)
        p.drawRoundedRect(QtCore.QRectF(cx - bw / 2, cy - bl / 2, bw, bl), 8, 8)
        p.drawText(QtCore.QRectF(cx - 20, cy - 10, 40, 20), QtCore.Qt.AlignCenter, "FWD")
        # wheels: FL, FR, BL, BR
        ww, wl = 26, 56
        pos = [(-bw / 2 - ww - 4, -bl / 2), (bw / 2 + 4, -bl / 2), (-bw / 2 - ww - 4, bl / 2 - wl), (bw / 2 + 4, bl / 2 - wl)]
        names = ["FL", "FR", "BL", "BR"]
        for i, (ox, oy) in enumerate(pos):
            x, y = cx + ox, cy + oy
            sp, rpm = self.g(f"sp{i+1}"), self.g(f"rpm{i+1}")
            p.setPen(QtGui.QPen(fg, 1))
            p.setBrush(QtCore.Qt.NoBrush)
            p.drawRect(QtCore.QRectF(x, y, ww, wl))
            frac = max(-1.0, min(1.0, rpm / RPM_MAX))
            mid = y + wl / 2
            p.setPen(QtCore.Qt.NoPen)
            p.setBrush(QtGui.QColor("#2e9e4f") if frac >= 0 else QtGui.QColor("#c8512f"))
            p.drawRect(QtCore.QRectF(x + 2, mid - (wl / 2) * max(frac, 0), ww - 4, (wl / 2) * abs(frac)))
            p.setPen(QtGui.QPen(fg, 1))
            sfrac = max(-1.0, min(1.0, sp / RPM_MAX))
            p.drawLine(QtCore.QPointF(x - 2, mid - (wl / 2) * sfrac), QtCore.QPointF(x + ww + 2, mid - (wl / 2) * sfrac))
            tx = x - 78 if ox < 0 else x + ww + 6
            p.drawText(QtCore.QRectF(tx, y, 72, wl), QtCore.Qt.AlignVCenter | (QtCore.Qt.AlignRight if ox < 0 else QtCore.Qt.AlignLeft),
                       f"{names[i]}\nsp {sp:.0f}\nrpm {rpm:.0f}")
        # ToF rays: d1 front, d2 back, d3 left, d4 right
        rays = [("d1", 0, -1, bl / 2), ("d2", 0, 1, bl / 2), ("d3", -1, 0, bw / 2), ("d4", 1, 0, bw / 2)]
        for k, dx, dy, off in rays:
            d = self.g(k, -1)
            sx, sy = cx + dx * off, cy + dy * off
            if d <= 0:
                p.setPen(QtGui.QPen(QtGui.QColor("#c8512f"), 1, QtCore.Qt.DashLine))
                p.drawLine(QtCore.QPointF(sx, sy), QtCore.QPointF(sx + dx * 30, sy + dy * 30))
                lab = "n/a"
                ex, ey = sx + dx * 30, sy + dy * 30
            else:
                L = min(d, 800.0) / 800.0 * 130 + 6
                ex, ey = sx + dx * L, sy + dy * L
                p.setPen(QtGui.QPen(QtGui.QColor("#2b6fd6"), 2))
                p.drawLine(QtCore.QPointF(sx, sy), QtCore.QPointF(ex, ey))
                p.drawLine(QtCore.QPointF(ex - dy * 8, ey - dx * 8), QtCore.QPointF(ex + dy * 8, ey + dx * 8))
                lab = f"{d:.0f}"
            p.setPen(QtGui.QPen(fg, 1))
            p.drawText(QtCore.QRectF(ex + (6 if dx > 0 else -46 if dx < 0 else 8), ey + (4 if dy > 0 else -18 if dy < 0 else -8), 44, 16),
                       QtCore.Qt.AlignLeft, lab)
        # compass
        ccx, ccy, R = w * 0.84, h * 0.26, 62
        p.setPen(QtGui.QPen(fg, 1))
        p.setBrush(QtCore.Qt.NoBrush)
        p.drawEllipse(QtCore.QPointF(ccx, ccy), R, R)
        for lbl, a in (("N", 0), ("E", 90), ("S", 180), ("W", 270)):
            r = math.radians(a)
            p.drawText(QtCore.QRectF(ccx + math.sin(r) * (R + 12) - 8, ccy - math.cos(r) * (R + 12) - 8, 16, 16), QtCore.Qt.AlignCenter, lbl)
        yaw = math.radians(self.g("yaw"))
        p.setPen(QtGui.QPen(QtGui.QColor("#c8512f"), 3))
        p.drawLine(QtCore.QPointF(ccx, ccy), QtCore.QPointF(ccx + math.sin(yaw) * R * 0.9, ccy - math.cos(yaw) * R * 0.9))
        p.setPen(QtGui.QPen(fg, 1))
        txt = (f"yaw   {self.g('yaw'):6.1f}\nroll  {self.g('roll'):6.1f}\npitch {self.g('pitch'):6.1f}\n"
               f"alt   {self.g('alt'):6.2f} m\ntemp  {self.g('temp'):6.1f} C\n"
               f"PID {self.g('hz'):.0f} Hz\nToF {self.g('tof_hz'):.0f} Hz")
        p.setFont(QtGui.QFont("monospace", 9))
        p.drawText(QtCore.QRectF(ccx - 70, ccy + R + 26, 160, 140), QtCore.Qt.AlignLeft, txt)


class MazeView(Canvas):
    """Wall map from the firmware's 'map' output. Double-click a cell = set goal."""
    def __init__(self, on_goal):
        self.fig = Figure(tight_layout=True)
        super().__init__(self.fig)
        self.ax = self.fig.add_subplot(111)
        self.n = 13
        self.grid = None            # grid[y][x] = value
        self.robot = (0, 0)
        self.start = (0, 0)
        self.goal = (12, 12)
        self.trail = []
        self.on_goal = on_goal
        self.mpl_connect("button_press_event", self._click)
        self.redraw()

    def _click(self, ev):
        if ev.dblclick and ev.inaxes is self.ax and ev.xdata is not None:
            x, y = int(math.floor(ev.xdata)), int(math.floor(ev.ydata))
            if 0 <= x < self.n and 0 <= y < self.n:
                self.on_goal(x, y)

    def redraw(self):
        ax, n = self.ax, self.n
        ax.clear()
        ax.set_xlim(-0.1, n + 0.1)
        ax.set_ylim(-0.1, n + 0.1)
        ax.set_aspect("equal")
        ax.set_xticks([i + 0.5 for i in range(n)])
        ax.set_xticklabels([str(i) for i in range(n)], fontsize=7)
        ax.set_yticks([i + 0.5 for i in range(n)])
        ax.set_yticklabels([str(i) for i in range(n)], fontsize=7)
        ax.tick_params(length=0)
        for i in range(n + 1):
            ax.plot([i, i], [0, n], color="#dddddd", lw=0.5, zorder=0)
            ax.plot([0, n], [i, i], color="#dddddd", lw=0.5, zorder=0)
        segs = []
        if self.grid:
            for y in range(n):
                for x in range(n):
                    v = self.grid[y][x]
                    if v & 1:
                        ax.add_patch(Rectangle((x, y), 1, 1, fc="#e6eefc", ec="none", zorder=1))
                    if v & 2: segs.append([(x, y + 1), (x + 1, y + 1)])
                    if v & 4: segs.append([(x + 1, y), (x + 1, y + 1)])
                    if v & 8: segs.append([(x, y), (x + 1, y)])
                    if v & 16: segs.append([(x, y), (x, y + 1)])
        if segs:
            ax.add_collection(LineCollection(segs, colors="black", linewidths=2.5, zorder=3))
        if len(self.trail) > 1:
            ax.plot([p[0] + 0.5 for p in self.trail], [p[1] + 0.5 for p in self.trail], color="#2b6fd6", lw=1.2, alpha=0.6, zorder=4)
        ax.text(self.start[0] + 0.5, self.start[1] + 0.5, "S", ha="center", va="center", color="#2e9e4f", fontsize=11, weight="bold", zorder=5)
        ax.text(self.goal[0] + 0.5, self.goal[1] + 0.5, "G", ha="center", va="center", color="#c8512f", fontsize=11, weight="bold", zorder=5)
        ax.plot([self.robot[0] + 0.5], [self.robot[1] + 0.5], "o", ms=14, mfc="#f2a900", mec="black", zorder=6)
        self.draw_idle()


class Plotter(QtWidgets.QWidget):
    """Channel list + live plot (same behaviour as the old plotter)."""
    def __init__(self, data):
        super().__init__()
        self.data = data
        self.items, self.lines = {}, {}
        self.dirty = False
        self.relegend = True

        self.win = QtWidgets.QDoubleSpinBox()
        self.win.setRange(0, 3600)
        self.win.setValue(10)
        self.win.setSuffix(" s")
        self.win.setToolTip("Time window (0 = show all)")
        self.list = QtWidgets.QListWidget()
        self.list.setMaximumWidth(170)
        side = QtWidgets.QVBoxLayout()
        side.addWidget(QtWidgets.QLabel("Window"))
        side.addWidget(self.win)
        side.addWidget(QtWidgets.QLabel("Channels"))
        side.addWidget(self.list, 1)
        grid = QtWidgets.QGridLayout()
        presets = [("All", lambda k: True), ("None", lambda k: False),
                   ("RPM", lambda k: k.startswith(("sp", "rpm"))),
                   ("IMU", lambda k: k in ("roll", "pitch", "yaw")),
                   ("ToF", lambda k: k in ("d1", "d2", "d3", "d4")),
                   ("Accel", lambda k: k in ("ax", "ay", "az", "lx", "ly", "lz"))]
        for i, (name, fn) in enumerate(presets):
            b = QtWidgets.QPushButton(name)
            b.clicked.connect(lambda _=False, f=fn: self.select(f))
            grid.addWidget(b, i // 2, i % 2)
        side.addLayout(grid)

        self.fig = Figure(tight_layout=True)
        self.ax = self.fig.add_subplot(111)
        self.ax.grid(True, alpha=0.3)
        self.ax.set_xlabel("t (s)")
        self.canvas = Canvas(self.fig)
        lay = QtWidgets.QHBoxLayout(self)
        lay.addLayout(side)
        lay.addWidget(self.canvas, 1)
        self.list.itemChanged.connect(lambda _: self.mark(True))

        self.dt = QtCore.QTimer(self)
        self.dt.timeout.connect(self.draw)
        self.dt.start(50)

    def mark(self, relegend=False):
        self.dirty = True
        self.relegend = self.relegend or relegend

    def add_channel(self, k):
        it = QtWidgets.QListWidgetItem(k)
        it.setFlags(it.flags() | QtCore.Qt.ItemIsUserCheckable)
        self.list.blockSignals(True)
        it.setCheckState(QtCore.Qt.Checked if k.startswith(("rpm", "sp")) else QtCore.Qt.Unchecked)
        self.list.addItem(it)
        self.list.blockSignals(False)
        self.items[k] = it
        self.mark(True)

    def select(self, fn):
        self.list.blockSignals(True)
        for k, it in self.items.items():
            it.setCheckState(QtCore.Qt.Checked if fn(k) else QtCore.Qt.Unchecked)
        self.list.blockSignals(False)
        self.mark(True)

    def draw(self):
        if not self.dirty:
            return
        self.dirty = False
        tmax = 0.0
        for k, it in self.items.items():
            on = it.checkState() == QtCore.Qt.Checked
            ln = self.lines.get(k)
            if ln is None:
                ln, = self.ax.plot([], [], label=k, lw=1)
                self.lines[k] = ln
            ln.set_visible(on)
            if on:
                ts, vs = self.data[k]
                ln.set_data(ts, vs)
                if ts:
                    tmax = max(tmax, ts[-1])
        if self.relegend:
            self.relegend = False
            vis = [l for l in self.lines.values() if l.get_visible()]
            if vis:
                self.ax.legend(handles=vis, loc="upper left", fontsize=8)
            elif self.ax.get_legend():
                self.ax.get_legend().remove()
        w = self.win.value()
        self.ax.relim(visible_only=True)
        self.ax.autoscale_view(scalex=(w == 0))
        if w > 0:
            self.ax.set_xlim(max(0, tmax - w), max(w, tmax))
            ys = []
            lo = tmax - w
            for k, ln in self.lines.items():
                if ln.get_visible():
                    ts, vs = self.data[k]
                    ys.extend(v for t, v in zip(ts, vs) if t >= lo)
            if ys:
                a, b = min(ys), max(ys)
                pad = (b - a) * 0.05 or 1
                self.ax.set_ylim(a - pad, b + pad)
        self.canvas.draw_idle()


# ============================================================ main window
class GCS(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Maze robot GCS")
        self.ser = None
        self.buf = b""
        self.t0 = time.perf_counter()
        self.paused = False
        self.data = {}              # title -> (deque t, deque v)
        self.rows = deque(maxlen=100000)   # (t, dict) for CSV export
        self.tel = {}
        self.tel_count = 0
        self.tel_rate = 0.0
        self.map_rows = None
        self.map_hdr = None
        self.move_cols = list(DEFAULT_MOVE_COLS)
        self.solving = False
        self.sensors_line = ""

        self.plot = Plotter(self.data)
        self.dash = Dashboard()
        self.maze = MazeView(self.set_goal_xy)

        tabs = QtWidgets.QTabWidget()
        tabs.addTab(self.plot, "Plot")
        tabs.addTab(self.dash, "Dashboard")
        tabs.addTab(self.build_maze_tab(), "Maze")
        tabs.addTab(self.build_control_tab(), "Control")
        tabs.addTab(self.build_cal_tab(), "Calibration")

        # --- console ---
        self.console = QtWidgets.QPlainTextEdit()
        self.console.setReadOnly(True)
        self.console.setMaximumBlockCount(4000)
        self.console.setFont(QtGui.QFont("monospace", 9))
        self.cmd = HistLine()
        self.cmd.setPlaceholderText("command (Enter to send, Up/Down = history)")
        self.cmd.returnPressed.connect(self.send_line)
        self.show_tel = QtWidgets.QCheckBox("show telemetry")
        cl = QtWidgets.QHBoxLayout()
        cl.addWidget(self.cmd, 1)
        cl.addWidget(self.show_tel)
        bclr = QtWidgets.QPushButton("Clear log")
        bclr.clicked.connect(self.console.clear)
        cl.addWidget(bclr)
        cw = QtWidgets.QWidget()
        cv = QtWidgets.QVBoxLayout(cw)
        cv.setContentsMargins(0, 0, 0, 0)
        cv.addWidget(self.console, 1)
        cv.addLayout(cl)

        split = QtWidgets.QSplitter(QtCore.Qt.Vertical)
        split.addWidget(tabs)
        split.addWidget(cw)
        split.setStretchFactor(0, 4)
        split.setStretchFactor(1, 1)

        root = QtWidgets.QVBoxLayout()
        root.addLayout(self.build_top())
        root.addWidget(split, 1)
        c = QtWidgets.QWidget()
        c.setLayout(root)
        self.setCentralWidget(c)
        self.resize(1250, 850)

        self.status = QtWidgets.QLabel("disconnected")
        self.statusBar().addWidget(self.status, 1)

        self.rt = QtCore.QTimer(self)
        self.rt.timeout.connect(self.read)
        self.rt.start(10)
        self.st = QtCore.QTimer(self)
        self.st.timeout.connect(self.update_status)
        self.st.start(500)
        self.refresh_ports()

    # ---------------------------------------------------------- UI builders
    def build_top(self):
        self.port = QtWidgets.QComboBox()
        self.port.setMinimumWidth(130)
        self.baud = QtWidgets.QComboBox()
        self.baud.setEditable(True)
        self.baud.addItems(BAUDS)
        self.baud.setCurrentText("115200")
        b_ref = QtWidgets.QPushButton("Refresh")
        self.btn_conn = QtWidgets.QPushButton("Connect")
        self.btn_pause = QtWidgets.QPushButton("Pause plot")
        self.btn_pause.setCheckable(True)
        b_clear = QtWidgets.QPushButton("Clear data")
        b_csv = QtWidgets.QPushButton("Save CSV")
        estop = QtWidgets.QPushButton("E-STOP")
        estop.setStyleSheet("background:#c8302f;color:white;font-weight:bold;padding:4px 18px")
        b_ref.clicked.connect(self.refresh_ports)
        self.btn_conn.clicked.connect(self.toggle_conn)
        self.btn_pause.toggled.connect(lambda v: setattr(self, "paused", v))
        b_clear.clicked.connect(self.clear_data)
        b_csv.clicked.connect(self.save_csv)
        estop.clicked.connect(self.estop)
        top = QtWidgets.QHBoxLayout()
        for w in (QtWidgets.QLabel("Port"), self.port, b_ref, QtWidgets.QLabel("Baud"), self.baud, self.btn_conn,
                  self.btn_pause, b_clear, b_csv):
            top.addWidget(w)
        top.addStretch()
        top.addWidget(estop)
        return top

    @staticmethod
    def spin(lo, hi, val, step=1.0, dec=2, w=80):
        s = QtWidgets.QDoubleSpinBox()
        s.setRange(lo, hi)
        s.setDecimals(dec)
        s.setSingleStep(step)
        s.setValue(val)
        s.setFixedWidth(w)
        return s

    def btn(self, text, cmd=None, fn=None):
        b = QtWidgets.QPushButton(text)
        if cmd is not None:
            b.clicked.connect(lambda _=False, c=cmd: self.send(c))
        if fn is not None:
            b.clicked.connect(lambda _=False: fn())
        return b

    def build_maze_tab(self):
        w = QtWidgets.QWidget()
        lay = QtWidgets.QHBoxLayout(w)
        left = QtWidgets.QVBoxLayout()
        left.addWidget(self.maze, 3)
        self.table = QtWidgets.QTableWidget(0, len(self.move_cols))
        self.table.setHorizontalHeaderLabels(self.move_cols)
        self.table.verticalHeader().setVisible(False)
        self.table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.table.setFont(QtGui.QFont("monospace", 8))
        left.addWidget(self.table, 1)
        lay.addLayout(left, 1)

        side = QtWidgets.QVBoxLayout()
        side.setAlignment(QtCore.Qt.AlignTop)
        self.lbl_solve = QtWidgets.QLabel("solver: idle")
        self.lbl_pos = QtWidgets.QLabel("robot (-,-)")
        side.addWidget(self.lbl_solve)
        side.addWidget(self.lbl_pos)
        side.addWidget(self.btn("Solve / stop solve", "solve"))
        side.addWidget(self.btn("Stop move", "stop"))
        side.addWidget(self.btn("Reset (new start)", "reset"))
        side.addWidget(self.btn("Request map", "map"))
        side.addWidget(self.btn("Standstill window (win)", "win"))
        self.auto_map = QtWidgets.QCheckBox("auto 'map' after each move")
        self.auto_map.setChecked(True)
        side.addWidget(self.auto_map)
        b = self.btn("Clear trail")
        b.clicked.connect(self.clear_trail)
        side.addWidget(b)

        g = QtWidgets.QGroupBox("Goal (or double-click a cell)")
        gl = QtWidgets.QHBoxLayout(g)
        self.goal_x = self.spin(0, 99, 12, 1, 0, 55)
        self.goal_y = self.spin(0, 99, 12, 1, 0, 55)
        gl.addWidget(self.goal_x)
        gl.addWidget(self.goal_y)
        gl.addWidget(self.btn("Set", fn=lambda: self.set_goal_xy(int(self.goal_x.value()), int(self.goal_y.value()))))
        side.addWidget(g)

        g = QtWidgets.QGroupBox("Cell move (go)")
        gl = QtWidgets.QGridLayout(g)
        self.go_n = self.spin(1, 3, 1, 1, 0, 55)
        gl.addWidget(QtWidgets.QLabel("cells"), 0, 0)
        gl.addWidget(self.go_n, 0, 1)
        for txt, d, r, c in (("N", "N", 1, 1), ("W", "W", 2, 0), ("E", "E", 2, 2), ("S", "S", 3, 1)):
            gl.addWidget(self.btn(txt, fn=lambda dd=d: self.send(f"go {dd} {int(self.go_n.value())}")), r, c)
        side.addWidget(g)
        side.addStretch()
        lay.addLayout(side)
        return w

    def build_control_tab(self):
        w = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(w)
        lay.setAlignment(QtCore.Qt.AlignTop)

        g = QtWidgets.QGroupBox("Mode")
        gl = QtWidgets.QHBoxLayout(g)
        gl.addWidget(self.btn("RC cell moves (rc)", "rc"))
        gl.addWidget(self.btn("Telemetry on", "tel 1"))
        gl.addWidget(self.btn("Telemetry off", "tel 0"))
        gl.addWidget(self.btn("Drive debug on", "mzdbg 1"))
        gl.addWidget(self.btn("Drive debug off", "mzdbg 0"))
        gl.addStretch()
        lay.addWidget(g)

        g = QtWidgets.QGroupBox("Wheel rpm (FL, FR, BL, BR)  - turns RC off")
        gl = QtWidgets.QHBoxLayout(g)
        self.rpm_sp = [self.spin(-520, 520, 0, 10, 0) for _ in range(4)]
        for n, s in zip(("FL", "FR", "BL", "BR"), self.rpm_sp):
            gl.addWidget(QtWidgets.QLabel(n))
            gl.addWidget(s)
        gl.addWidget(self.btn("Send", fn=lambda: self.send("rpm " + ",".join(f"{s.value():.0f}" for s in self.rpm_sp))))
        gl.addWidget(self.btn("Zero", fn=self.zero_rpm))
        gl.addStretch()
        lay.addWidget(g)

        g = QtWidgets.QGroupBox("Body velocity  - turns RC off")
        gl = QtWidgets.QHBoxLayout(g)
        self.vel = [self.spin(-1.5, 1.5, 0, 0.05, 2), self.spin(-1.5, 1.5, 0, 0.05, 2), self.spin(-780, 780, 0, 10, 0)]
        for n, s in zip(("vx m/s", "vy m/s", "vr deg/s"), self.vel):
            gl.addWidget(QtWidgets.QLabel(n))
            gl.addWidget(s)
        gl.addWidget(self.btn("Send", fn=lambda: self.send(f"vel {self.vel[0].value():.2f},{self.vel[1].value():.2f},{self.vel[2].value():.0f}")))
        gl.addWidget(self.btn("Zero", fn=lambda: self.send("vel 0,0,0")))
        gl.addStretch()
        lay.addWidget(g)

        g = QtWidgets.QGroupBox("Heading hold / auto strafe")
        gl = QtWidgets.QHBoxLayout(g)
        self.hold = self.spin(0, 359, 0, 5, 1)
        gl.addWidget(QtWidgets.QLabel("deg"))
        gl.addWidget(self.hold)
        gl.addWidget(self.btn("Hold", fn=lambda: self.send(f"hold {self.hold.value():.1f}")))
        gl.addWidget(self.btn("Hold current yaw", fn=lambda: self.send(f"hold {self.tel.get('yaw', 0):.1f}")))
        gl.addWidget(self.btn("Hold off", "hold -1"))
        gl.addWidget(self.btn("Print", "hold"))
        gl.addSpacing(20)
        gl.addWidget(self.btn("Auto strafe on", "auto 1"))
        gl.addWidget(self.btn("Auto strafe off", "auto 0"))
        gl.addStretch()
        lay.addWidget(g)

        g = QtWidgets.QGroupBox("Tuning")
        gl = QtWidgets.QGridLayout(g)
        self.mv_edit = QtWidgets.QLineEdit("3.0,0.4,0.05,1.6,0.25")
        self.ks_edit = QtWidgets.QLineEdit("0.75,0.95")
        gl.addWidget(QtWidgets.QLabel("mv kp,vmax,vcreep[,acc[,vmaxEW]]"), 0, 0)
        gl.addWidget(self.mv_edit, 0, 1)
        gl.addWidget(self.btn("Send", fn=lambda: self.send("mv " + self.mv_edit.text())), 0, 2)
        gl.addWidget(self.btn("Read", "mv"), 0, 3)
        gl.addWidget(QtWidgets.QLabel("ks strafe,fwd"), 1, 0)
        gl.addWidget(self.ks_edit, 1, 1)
        gl.addWidget(self.btn("Send", fn=lambda: self.send("ks " + self.ks_edit.text())), 1, 2)
        gl.addWidget(self.btn("Read", "ks"), 1, 3)
        lay.addWidget(g)
        lay.addStretch()
        return w

    def build_cal_tab(self):
        w = QtWidgets.QWidget()
        lay = QtWidgets.QHBoxLayout(w)
        left = QtWidgets.QVBoxLayout()
        left.setAlignment(QtCore.Qt.AlignTop)

        g = QtWidgets.QGroupBox("IMU")
        gl = QtWidgets.QGridLayout(g)
        gl.addWidget(self.btn("Mag cal start/stop (c)", "c"), 0, 0)
        gl.addWidget(self.btn("Mag on/off (m)", "m"), 0, 1)
        gl.addWidget(self.btn("Accel cal start/abort (a)", "a"), 1, 0)
        gl.addWidget(self.btn("Capture position (n)", "n"), 1, 1)
        gl.addWidget(self.btn("Level cal (l)", "l"), 2, 0)
        gl.addWidget(self.btn("Zero altitude (z)", "z"), 2, 1)
        left.addWidget(g)

        g = QtWidgets.QGroupBox("ToF / maze")
        gl = QtWidgets.QGridLayout(g)
        gl.addWidget(self.btn("ccal (centred in closed cell)", "ccal"), 0, 0, 1, 3)
        gl.addWidget(self.btn("win (print window)", "win"), 1, 0, 1, 3)
        self.tc_i = QtWidgets.QComboBox()
        self.tc_i.addItems(["0 F", "1 B", "2 L", "3 R"])
        self.tc_mm = self.spin(1, 2000, 100, 10, 1, 90)
        gl.addWidget(QtWidgets.QLabel("sensor"), 2, 0)
        gl.addWidget(self.tc_i, 2, 1)
        gl.addWidget(QtWidgets.QLabel("true mm"), 3, 0)
        gl.addWidget(self.tc_mm, 3, 1)
        gl.addWidget(self.btn("Add point", fn=lambda: self.send(f"tcal {self.tc_i.currentIndex()} {self.tc_mm.value():.1f}")), 3, 2)
        gl.addWidget(self.btn("Fit", fn=lambda: self.send(f"tcal {self.tc_i.currentIndex()} fit")), 4, 0)
        gl.addWidget(self.btn("Clear points", fn=lambda: self.send(f"tcal {self.tc_i.currentIndex()} clr")), 4, 1)
        gl.addWidget(self.btn("Print gain/off", "tcal"), 4, 2)
        left.addWidget(g)
        left.addStretch()
        lay.addLayout(left)

        right = QtWidgets.QVBoxLayout()
        right.addWidget(QtWidgets.QLabel("Calibration results (paste into the sketch)"))
        self.cal_out = QtWidgets.QPlainTextEdit()
        self.cal_out.setFont(QtGui.QFont("monospace", 9))
        self.cal_out.setReadOnly(True)
        right.addWidget(self.cal_out, 1)
        b = QtWidgets.QPushButton("Clear")
        b.clicked.connect(self.cal_out.clear)
        right.addWidget(b)
        lay.addLayout(right, 1)
        return w

    # ---------------------------------------------------------- serial
    def refresh_ports(self):
        cur = self.port.currentText()
        self.port.clear()
        self.port.addItems([p.device for p in serial.tools.list_ports.comports()])
        if cur:
            self.port.setCurrentText(cur)

    def toggle_conn(self):
        if self.ser:
            self.disconnect()
            return
        try:
            self.ser = serial.Serial(self.port.currentText(), int(self.baud.currentText()), timeout=0, write_timeout=0.5)
        except Exception as e:
            QtWidgets.QMessageBox.warning(self, "Serial error", str(e))
            self.ser = None
            return
        self.buf = b""
        self.btn_conn.setText("Disconnect")
        self.port.setEnabled(False)
        self.baud.setEnabled(False)
        self.log("-- connected (press BOOTSEL on the robot to start; serial is ignored before that)", "#888")

    def disconnect(self):
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None
        self.btn_conn.setText("Connect")
        self.port.setEnabled(True)
        self.baud.setEnabled(True)
        self.log("-- disconnected", "#888")

    def send(self, cmd):
        if not self.ser:
            self.log("not connected: " + cmd, "#c8302f")
            return
        try:
            self.ser.write((cmd + "\n").encode())
        except Exception as e:
            self.log(f"write failed: {e}", "#c8302f")
            return
        self.log(">> " + cmd, "#2b6fd6")

    def send_line(self):
        s = self.cmd.text().strip()
        if s:
            self.cmd.push(s)
            self.send(s)
        self.cmd.clear()

    def estop(self):
        self.send("stop")
        self.send("rpm 0,0,0,0")

    def zero_rpm(self):
        for s in self.rpm_sp:
            s.setValue(0)
        self.send("rpm 0,0,0,0")

    def read(self):
        if not self.ser:
            return
        try:
            n = self.ser.in_waiting
            if not n:
                return
            self.buf += self.ser.read(n)
        except Exception as e:
            self.disconnect()
            QtWidgets.QMessageBox.warning(self, "Serial error", str(e))
            return
        *lines, self.buf = self.buf.split(b"\n")
        if len(self.buf) > 8192:
            self.buf = b""
        for ln in lines:
            self.handle_line(ln.decode(errors="ignore").strip())

    # ---------------------------------------------------------- parsing
    def handle_line(self, line):
        if not line:
            return
        if line.startswith("sp1:"):
            self.parse_tel(line)
            return
        if line.startswith("MOVEHDR,"):
            self.move_cols = line.split(",")[1:]
            self.table.setColumnCount(len(self.move_cols))
            self.table.setHorizontalHeaderLabels(self.move_cols)
            self.log(line, "#888")
            return
        if line.startswith("MOVE,"):
            self.on_move(line)
            return

        # map block
        m = RE_MAP_HDR.match(line)
        if m:
            self.map_hdr = tuple(int(v) for v in m.groups())
            self.map_rows = {}
        elif self.map_rows is not None:
            m = RE_MAP_ROW.match(line)
            if m:
                self.map_rows[int(m.group(1))] = [int(v) for v in m.group(2).split()]
            elif line.startswith("--- = wall"):
                self.commit_map()

        m = RE_START.match(line)
        if m:
            self.maze.robot = (int(m.group(1)), int(m.group(2)))
            self.maze.trail = [self.maze.robot]
            self.maze.redraw()
            self.lbl_pos.setText(f"robot {self.maze.robot}")
        m = RE_GOAL.search(line)
        if m:
            self.maze.goal = (int(m.group(1)), int(m.group(2)))
            self.maze.redraw()
        if line.startswith("SOLVE"):
            self.solving = line.startswith("SOLVE start")
            self.lbl_solve.setText("solver: RUNNING" if self.solving else "solver: " + line[6:60])
        if line.startswith("SENSORS:"):
            self.sensors_line = line
        if RE_CAL.match(line):
            self.cal_out.appendPlainText(line)

        bad = line.startswith(("WARN", "ABORT")) or "refus" in line or "invalid" in line
        self.log(line, "#c8302f" if bad else None)

    def parse_tel(self, line):
        t = time.perf_counter() - self.t0
        d = {}
        for part in line.split(","):
            k, sep, v = part.partition(":")
            if not sep:
                continue
            try:
                d[k.strip()] = float(v)
            except ValueError:
                continue
        if not d:
            return
        self.tel = d
        self.tel_count += 1
        self.dash.set_tel(d)
        if self.show_tel.isChecked():
            self.log(line, "#999")
        if self.paused:
            return
        self.rows.append((t, d))
        for k, val in d.items():
            if k not in self.data:
                self.data[k] = (deque(maxlen=MAXPTS), deque(maxlen=MAXPTS))
                self.plot.add_channel(k)
            ts, vs = self.data[k]
            ts.append(t)
            vs.append(val)
        self.plot.mark()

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
            if self.move_cols[c] == "result" if c < len(self.move_cols) else False:
                it.setForeground(QtGui.QColor("#2e9e4f" if v.startswith("OK") else "#c8302f"))
            self.table.setItem(r, c, it)
        self.table.scrollToBottom()
        try:
            pos = (int(row["x"]), int(row["y"]))
            self.maze.robot = pos
            if not self.maze.trail or self.maze.trail[-1] != pos:
                self.maze.trail.append(pos)
            self.lbl_pos.setText(f"robot {pos}")
            self.maze.redraw()
        except (KeyError, ValueError):
            pass
        self.log(line, "#777")
        if self.auto_map.isChecked():
            QtCore.QTimer.singleShot(120, lambda: self.send("map"))

    def commit_map(self):
        if not self.map_hdr or not self.map_rows:
            self.map_rows = None
            return
        n, _, rx, ry, sx, sy = self.map_hdr
        grid = [None] * n
        for y, vals in self.map_rows.items():
            if 0 <= y < n and len(vals) == n:
                grid[y] = vals
        if any(g is None for g in grid):
            self.map_rows = None
            return
        self.maze.n, self.maze.grid = n, grid
        self.maze.robot, self.maze.start = (rx, ry), (sx, sy)
        self.maze.redraw()
        self.map_rows = None

    def set_goal_xy(self, x, y):
        self.goal_x.setValue(x)
        self.goal_y.setValue(y)
        self.send(f"goal {x} {y}")

    def clear_trail(self):
        self.maze.trail = [self.maze.robot]
        self.maze.redraw()

    # ---------------------------------------------------------- misc
    def log(self, text, color=None):
        t = html.escape(text)
        if color:
            t = f'<span style="color:{color}">{t}</span>'
        self.console.appendHtml(f"<pre style='margin:0'>{t}</pre>")

    def clear_data(self):
        self.t0 = time.perf_counter()
        self.rows.clear()
        for ts, vs in self.data.values():
            ts.clear()
            vs.clear()
        self.plot.mark()

    def save_csv(self):
        if not self.rows:
            return
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Save telemetry", "telemetry.csv", "CSV (*.csv)")
        if not path:
            return
        keys = sorted({k for _, d in self.rows for k in d})
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t"] + keys)
            for t, d in self.rows:
                w.writerow([f"{t:.3f}"] + [d.get(k, "") for k in keys])

    def update_status(self):
        self.tel_rate = self.tel_count * 2.0
        self.tel_count = 0
        s = "connected" if self.ser else "disconnected"
        s += f" | telemetry {self.tel_rate:.1f} Hz"
        if self.tel:
            s += f" | PID {self.tel.get('hz', 0):.0f} Hz | ToF {self.tel.get('tof_hz', 0):.0f} Hz | yaw {self.tel.get('yaw', 0):.1f}"
        if self.sensors_line:
            s += " | " + self.sensors_line[:110]
        self.status.setText(s)

    def closeEvent(self, e):
        self.disconnect()
        e.accept()


if __name__ == "__main__":
    app = QtWidgets.QApplication(sys.argv)
    w = GCS()
    w.show()
    sys.exit(app.exec_())
