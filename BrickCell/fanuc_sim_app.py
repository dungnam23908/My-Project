"""BrickCell native Qt desktop application. Run with python fanuc_sim_app.py."""

import re
import sys
from pathlib import Path

import numpy as np
from controller import DI, DO, DT, Cell, Motion
from kinematics import LIMIT_DEG, UFRAME, fk, jacobian, pose, solve, transform
from PySide6 import QtCore as C
from PySide6 import QtGui as G
from PySide6 import QtWidgets as W
from telemetry import Recorder, snapshot
from viewport import Viewport

STYLE = """
QWidget { font-family: "Segoe UI", "DejaVu Sans", sans-serif; font-size: 12px; color: #223938; }
QMainWindow, QWidget#root { background: #f0f2ed; }
QFrame#card, QTabWidget::pane { background: #fcfdf9; border: 1px solid #ccd5cf; border-radius: 7px; }
QLabel#brand { font-size: 29px; font-weight: 700; letter-spacing: -1px; }
QLabel#section { font-size: 17px; font-weight: 650; }
QLabel#muted { color: #556c68; }
QLabel#state { background: #dcebe2; border-radius: 12px; padding: 5px 13px; font-weight: 700; }
QLabel#tele { font-family: Consolas, monospace; font-size: 14px; font-weight: bold; }
QPushButton, QToolButton { background: #fbfcf7; border: 1px solid #becac3; border-radius: 5px; padding: 6px 11px; }
QPushButton:hover, QToolButton:hover { background: #e5eee7; }
QPushButton:pressed { background: #ccddd2; }
QPushButton#primary { background: #225e50; color: white; border-color: #225e50; font-weight: bold; }
QPushButton#stop { color: #982e2a; background: #fbe9e3; border-color: #d8a393; font-weight: bold; }
QPushButton#stop:checked { background: #a22f29; color: white; }
QPushButton:disabled { background: #edf0e9; color: #86948c; border-color: #d4dbd4; }
QTabBar::tab { background: transparent; padding: 10px 13px; color: #5e716a; }
QTabBar::tab:selected { color: #163f35; border-bottom: 3px solid #297760; font-weight: bold; }
QPlainTextEdit { font-family: Consolas, "DejaVu Sans Mono", monospace; background: #f5f7f1; border: 1px solid #d3dbd4; border-radius: 4px; padding: 4px; }
QTableWidget { background: #fbfcf8; alternate-background-color: #f0f4ed; gridline-color: #dde4dc; selection-background-color: #c0dace; selection-color: #16382f; }
QHeaderView::section { background: #e9eee7; padding: 5px; border: 0; font-weight: bold; }
QLineEdit, QDoubleSpinBox, QSpinBox, QComboBox { background: #fffefa; border: 1px solid #c3cfc7; border-radius: 4px; padding: 4px; }
QSlider::groove:horizontal { height: 4px; background: #ced9cf; border-radius: 2px; }
QSlider::handle:horizontal { width: 12px; margin: -5px 0; border-radius: 5px; background: #31745f; }
QStatusBar { background: #e6ebe4; }
"""


def label(s, role=None):
    widget = W.QLabel(s)
    if role:
        widget.setObjectName(role)
    return widget


def button(s, fn, role=None):
    widget = W.QPushButton(s)
    if role:
        widget.setObjectName(role)
    widget.clicked.connect(fn)
    return widget


def row(layout, *widgets):
    line = W.QHBoxLayout()
    for w in widgets:
        if w is None:
            line.addStretch()
        else:
            line.addWidget(w)
    layout.addLayout(line)
    return line


def spin(lo, hi, value=0.0, dec=2):
    w = W.QDoubleSpinBox()
    w.setRange(lo, hi)
    w.setDecimals(dec)
    w.setValue(float(value))
    w.setKeyboardTracking(False)
    return w


class Syntax(G.QSyntaxHighlighter):
    def highlightBlock(self, text):
        for pattern, color in [
            (r"/PROG|\b(?:J|L|ON|OFF|CALL|END|WAIT|TIMEOUT|IF|JMP)\b", "#225f56"),
            (r"(?:LBL|DI|DO|PR|P|R)\[\d+\]", "#754d77"),
            (r"!.*", "#6b7868"),
        ]:
            for match in re.finditer(pattern, text, re.IGNORECASE):
                self.setFormat(match.start(), len(match[0]), G.QColor(color))


class Gutter(W.QWidget):
    def __init__(self, editor):
        super().__init__(editor)
        self.editor = editor

    def paintEvent(self, event):
        edit = self.editor
        painter = G.QPainter(self)
        painter.fillRect(event.rect(), G.QColor("#eaf0e7"))
        painter.setPen(G.QColor("#62776d"))
        block = edit.firstVisibleBlock()
        while block.isValid():
            top = round(
                edit.blockBoundingGeometry(block).translated(edit.contentOffset()).top()
            )
            if top >= self.height():
                break
            painter.drawText(
                0,
                top,
                self.width() - 5,
                edit.fontMetrics().height(),
                C.Qt.AlignmentFlag.AlignRight,
                str(block.blockNumber() + 1),
            )
            block = block.next()


class Editor(W.QPlainTextEdit):
    def __init__(self, source):
        super().__init__(source)
        self.setLineWrapMode(W.QPlainTextEdit.LineWrapMode.NoWrap)
        self.setFont(G.QFontDatabase.systemFont(G.QFontDatabase.SystemFont.FixedFont))
        self.marked = None
        self.syntax = Syntax(self.document())
        self.gutter = Gutter(self)
        self.setViewportMargins(36, 0, 0, 0)
        self.updateRequest.connect(lambda *_: self.gutter.update())

    def resizeEvent(self, event):
        super().resizeEvent(event)
        rect = self.contentsRect()
        self.gutter.setGeometry(rect.left(), rect.top(), 33, rect.height())

    def mark(self, line):
        if self.marked == line:
            return
        self.marked = line
        if not line:
            self.setExtraSelections([])
            return
        selection = W.QTextEdit.ExtraSelection()
        selection.cursor = G.QTextCursor(self.document().findBlockByNumber(line - 1))
        selection.format.setBackground(G.QColor("#ffe59e"))
        selection.format.setProperty(G.QTextFormat.Property.FullWidthSelection, True)
        self.setTextCursor(selection.cursor)
        self.setExtraSelections([selection])
        self.ensureCursorVisible()


class Window(W.QMainWindow):
    def __init__(self):
        super().__init__()
        self.cell = Cell()
        logs = C.QStandardPaths.writableLocation(
            C.QStandardPaths.StandardLocation.AppLocalDataLocation
        )
        self.recorder = Recorder(Path(logs) / "telemetry")
        self.setWindowTitle("BrickCell · FANUC R-2000iB/165F teaching simulator")
        self.resize(1270, 800)
        self.setMinimumSize(940, 640)
        root = W.QWidget(objectName="root")
        self.setCentralWidget(root)
        body = W.QVBoxLayout(root)
        body.setContentsMargins(18, 12, 18, 10)
        body.setSpacing(9)
        self.state = label("Ready", "state")
        self.estop = button("E-STOP / Interlock", self.toggle_stop, "stop")
        self.estop.setCheckable(True)
        row(
            body,
            label("BrickCell", "brand"),
            label("R-2000iB/165F  /  Offline educational approximation", "muted"),
            None,
            self.state,
            self.estop,
        )

        split = W.QSplitter()
        body.addWidget(split, 1)
        left = W.QFrame(objectName="card")
        layout = W.QVBoxLayout(left)
        layout.setContentsMargins(10, 10, 10, 10)
        self.frame_cb = W.QCheckBox("Frames")
        self.trail_cb = W.QCheckBox("TCP trail")
        self.frame_cb.setChecked(True)
        self.trail_cb.setChecked(True)
        row(
            layout,
            label("Workcell", "section"),
            None,
            self.frame_cb,
            self.trail_cb,
            button("Fit view", lambda: self.viewport.home_view()),
        )
        self.viewport = Viewport(self.cell)
        self.viewport.setMinimumSize(350, 250)
        layout.addWidget(self.viewport, 1)
        self.frame_cb.toggled.connect(self.redraw)
        self.trail_cb.toggled.connect(self.redraw)
        self.xyz = label("", "tele")
        self.part = label("", "muted")
        row(layout, self.xyz, None, self.part)
        self.legend = label(
            "Frame axes   X  red     Y  green     Z  blue     ·     Drag to orbit",
            "muted",
        )
        layout.addWidget(self.legend)
        split.addWidget(left)
        self.tabs = W.QTabWidget()
        split.addWidget(self.tabs)
        split.setStretchFactor(0, 3)
        split.setStretchFactor(1, 2)
        split.setSizes([735, 485])
        self.make_program()
        self.make_jog()
        self.make_data()
        self.make_io()

        strip = W.QFrame(objectName="card")
        transport = W.QVBoxLayout(strip)
        transport.setContentsMargins(12, 8, 12, 8)
        self.run = button("▶  Run", lambda: self.start(False), "primary")
        self.step = button("Step 1 line", lambda: self.start(True))
        self.pause = button("Pause", self.hold)
        self.speed = W.QSlider(C.Qt.Orientation.Horizontal)
        self.speed.setRange(10, 100)
        self.speed.setValue(100)
        self.speed.setFixedWidth(105)
        self.pct = label("100%")
        self.speed.valueChanged.connect(self.set_speed)
        self.clock = label("", "tele")
        row(
            transport,
            self.run,
            self.step,
            self.pause,
            button("Reset", self.reset),
            None,
            label("Override"),
            self.speed,
            self.pct,
            None,
            self.clock,
        )
        body.addWidget(strip)
        self.log_btn = button("CSV folder", self.open_logs)
        self.statusBar().addPermanentWidget(self.log_btn)
        self.last_scene = None
        self.timer = C.QTimer(self)
        self.timer.setTimerType(C.Qt.TimerType.PreciseTimer)
        self.timer.timeout.connect(self.tick)
        self.sync()
        self.timer.start(round(DT * 1000))

    def panel(self, title, scroll=False):
        page = W.QWidget()
        if scroll:
            area = W.QScrollArea()
            area.setWidgetResizable(True)
            area.setFrameShape(W.QFrame.Shape.NoFrame)
            area.setWidget(page)
            self.tabs.addTab(area, title)
        else:
            self.tabs.addTab(page, title)
        layout = W.QVBoxLayout(page)
        layout.setContentsMargins(12, 12, 12, 12)
        layout.setSpacing(9)
        return layout

    def make_program(self):
        layout = self.panel("Program")
        self.location = label("MAIN", "muted")
        row(layout, label("TP editor", "section"), None, self.location)
        self.editor = Editor(self.cell.source)
        layout.addWidget(self.editor, 1)
        self.next_line = label("", "muted")
        layout.addWidget(self.next_line)
        self.open_tp_btn = button("Open…", self.load_tp)
        self.save_tp_btn = button("Save as…", self.save_tp)
        row(
            layout,
            label("! starts a comment", "muted"),
            None,
            self.open_tp_btn,
            self.save_tp_btn,
        )

    def make_jog(self):
        layout = self.panel("Jog", True)
        row(
            layout,
            label("Joint target", "section"),
            None,
            button("Read current", self.read_jog),
        )
        grid = W.QGridLayout()
        layout.addLayout(grid)
        self.joints, self.sliders, self.limits = [], [], []
        self.actual_j = []
        for col, title in enumerate(["Axis", "Target", "Degrees", "Range", "Actual"]):
            grid.addWidget(label(title, "muted"), 0, col)
        for i, (lo, hi) in enumerate(LIMIT_DEG):
            bar = W.QSlider(C.Qt.Orientation.Horizontal)
            bar.setRange(int(lo * 10), int(hi * 10))
            v = spin(lo, hi, dec=1)
            tag = label("", "muted")
            grid.addWidget(label(f"J{i + 1}"), i + 1, 0)
            grid.addWidget(bar, i + 1, 1)
            grid.addWidget(v, i + 1, 2)
            grid.addWidget(tag, i + 1, 3)
            actual = label("", "muted")
            self.actual_j.append(actual)
            grid.addWidget(actual, i + 1, 4)
            self.joints.append(v)
            self.sliders.append(bar)
            self.limits.append(tag)
            bar.valueChanged.connect(lambda val, n=i: self.joints[n].setValue(val / 10))
            v.valueChanged.connect(lambda val, n=i: self.joint_changed(n, val))
        self.go_j = button("Move joint target · J", self.joint_move)
        layout.addWidget(self.go_j)
        self.frame = W.QComboBox()
        self.frame.addItems(["World", "UFRAME 1"])
        row(layout, label("Cartesian target", "section"), None, self.frame)
        self.cart = []
        grid = W.QGridLayout()
        layout.addLayout(grid)
        for i, (n, unit) in enumerate(zip("XYZWPR", ["mm"] * 3 + ["°"] * 3)):
            v = spin(-4500 if i < 3 else -360, 4500 if i < 3 else 360)
            v.setSuffix(" " + unit)
            self.cart.append(v)
            r, c = divmod(i, 3)
            grid.addWidget(label(n), 2 * r, c)
            grid.addWidget(v, 2 * r + 1, c)
        self.frame.currentIndexChanged.connect(self.read_cart)
        self.mode = W.QComboBox()
        self.mode.addItems(["L", "J"])
        self.go_cart = button("Move Cartesian target", self.cart_move)
        row(layout, self.mode, self.go_cart, None)
        self.condition = label("", "muted")
        layout.addWidget(self.condition)
        hint = label(
            "Read current copies the live joints and TCP into both target panels.",
            "muted",
        )
        hint.setWordWrap(True)
        layout.addWidget(hint)
        layout.addStretch()
        self.read_jog()

    def make_data(self):
        layout = self.panel("Teach data")
        self.bank = W.QComboBox()
        self.bank.addItems(["P", "PR", "R"])
        row(layout, label("Pendant data", "section"), None, self.bank)
        self.table = W.QTableWidget()
        self.table.setSelectionBehavior(
            W.QAbstractItemView.SelectionBehavior.SelectRows
        )
        self.table.setSelectionMode(W.QAbstractItemView.SelectionMode.SingleSelection)
        self.table.setEditTriggers(W.QAbstractItemView.EditTrigger.NoEditTriggers)
        self.table.setAlternatingRowColors(True)
        self.table.verticalHeader().hide()
        self.table.cellDoubleClicked.connect(lambda *_: self.edit_row())
        layout.addWidget(self.table, 1)
        self.teach = button("Teach current pose", self.teach_row)
        self.edit = button("Edit row…", self.edit_row)
        row(layout, self.teach, self.edit, None)
        self.compare_btn = button("Compare J / L", self.compare)
        row(layout, self.compare_btn, button("Clear overlay", self.clear_compare), None)
        hint = label(
            "Compare draws both TCP paths from the current joints to the selected position. Pose columns use world mm and W/P/R degrees.",
            "muted",
        )
        hint.setWordWrap(True)
        layout.addWidget(hint)
        self.bank.currentTextChanged.connect(self.fill_table)
        self.fill_table()

    def make_io(self):
        layout = self.panel("I/O", True)
        layout.addWidget(label("Digital inputs", "section"))
        self.di_leds, self.do_leds = [], []
        for i, name in enumerate(DI, 1):
            if i <= 4:
                switch = W.QCheckBox(name)
                switch.setChecked(self.cell.inputs[i])
                switch.toggled.connect(lambda val, n=i: self.set_input(n, val))
            else:
                switch = label(name)
            led = label("")
            self.di_leds.append(led)
            row(layout, label(f"DI[{i}]", "muted"), switch, None, led)
        layout.addWidget(label("Digital outputs", "section"))
        for i, name in enumerate(DO, 1):
            led = label("")
            self.do_leds.append(led)
            row(layout, label(f"DO[{i}]", "muted"), label(name), None, led)
        layout.addWidget(label("Fault injection", "section"))
        pressure = W.QCheckBox("Drop brick / lose gripper pressure")
        timeout = W.QCheckBox("Sensor timeout · suppress grip and place feedback")
        pressure.toggled.connect(lambda val: self.inject("drop_fault", val))
        timeout.toggled.connect(lambda val: self.inject("timeout_fault", val))
        layout.addWidget(pressure)
        layout.addWidget(timeout)
        hint = label(
            "Checkboxes supply the virtual inputs. LEDs show the effective values read by TP.",
            "muted",
        )
        hint.setWordWrap(True)
        layout.addWidget(hint)
        layout.addStretch()

    def report(self, msg):
        self.cell.message = str(msg)
        self.sync()

    def start(self, single):
        try:
            if self.cell.programs is None:
                self.cell.source = self.editor.toPlainText()
            self.cell.begin(single)
        except ValueError as exc:
            self.report(exc)
        self.sync()

    def hold(self):
        self.cell.pause()
        self.sync()

    def reset(self):
        self.cell.reset()
        self.viewport.compare()
        self.legend.setText(
            "Frame axes   X  red     Y  green     Z  blue     ·     Drag to orbit"
        )
        self.read_jog()
        self.fill_table()
        self.sync()

    def toggle_stop(self, checked):
        self.cell.interlock(checked)
        self.estop.setText("Release interlock" if checked else "E-STOP / Interlock")
        self.recorder.offer(snapshot(self.cell))
        self.sync()

    def set_speed(self, n):
        self.cell.override = n / 100.0
        self.pct.setText(f"{n}%")

    def set_input(self, n, value):
        self.cell.inputs[n] = value
        self.cell.feedback()
        self.sync()

    def inject(self, attr, value):
        setattr(self.cell, attr, value)
        self.cell.feedback()
        self.sync()

    def joint_changed(self, i, val):
        self.sliders[i].setValue(round(val * 10))
        lo, hi = LIMIT_DEG[i]
        near = min(val - lo, hi - val) <= 2.0
        self.limits[i].setText("LIMIT" if near else f"{lo:g}…{hi:g}°")
        self.limits[i].setStyleSheet("color:#a54c32" if near else "")

    def read_cart(self):
        p = pose(fk(self.cell.q))
        if self.frame.currentIndex():
            p[:3] -= UFRAME
        for w, v in zip(self.cart, p):
            w.setValue(float(v))

    def read_jog(self):
        for i, (w, v) in enumerate(zip(self.joints, np.rad2deg(self.cell.q))):
            w.setValue(float(v))
            self.joint_changed(i, w.value())
        self.read_cart()

    def joint_move(self):
        try:
            self.cell.jog(np.deg2rad([w.value() for w in self.joints]), "J")
        except ValueError as exc:
            self.report(exc)
        self.sync()

    def cart_move(self):
        p = np.array([w.value() for w in self.cart])
        if self.frame.currentIndex():
            p[:3] += UFRAME
        try:
            target = solve(transform(p), self.cell.q)
            self.cell.jog(target, self.mode.currentText())
            if np.linalg.svd(jacobian(target), compute_uv=False)[-1] < 18:
                self.cell.message = (
                    "Target near singularity. Monitor joint rates and posture."
                )
        except ValueError as exc:
            self.report(exc)
        self.sync()

    def fill_table(self):
        bank = self.bank.currentText()
        old = max(0, self.table.currentRow())
        headings = (
            ["Address", "Value"]
            if bank == "R"
            else ["Address", "Name", "X", "Y", "Z", "W", "P", "R"]
        )
        self.table.setColumnCount(len(headings))
        self.table.setHorizontalHeaderLabels(headings)
        rows = []
        if bank == "R":
            rows = [[f"R[{i}]", f"{v:g}"] for i, v in enumerate(self.cell.reg[1:], 1)]
        else:
            for i, t in enumerate(self.cell.targets[bank], 1):
                data = ["—"] * 6 if t.q is None else [f"{v:.2f}" for v in pose(fk(t.q))]
                rows.append([f"{bank}[{i}]", t.name, *data])
        self.table.setRowCount(len(rows))
        for i, values in enumerate(rows):
            for j, value in enumerate(values):
                self.table.setItem(i, j, W.QTableWidgetItem(value))
        self.table.resizeColumnsToContents()
        self.table.selectRow(min(old, len(rows) - 1))
        self.teach.setVisible(bank != "R")
        self.compare_btn.setVisible(bank != "R")

    def teach_row(self):
        if self.cell.state != "Ready":
            return
        bank, i = self.bank.currentText(), self.table.currentRow()
        if bank == "R" or i < 0:
            return
        target = self.cell.targets[bank][i]
        target.q = self.cell.q.copy()
        if target.name == "Unused":
            target.name = "Taught"
        self.fill_table()
        self.report(f"Taught current joints and TCP to {bank}[{i + 1}].")

    def edit_row(self):
        if self.cell.state != "Ready":
            return
        i, bank = self.table.currentRow(), self.bank.currentText()
        if i < 0:
            return
        dlg = W.QDialog(self)
        dlg.setWindowTitle(f"Edit {bank}[{i + 1}]")
        form = W.QFormLayout(dlg)
        if bank == "R":
            value = W.QLineEdit(f"{self.cell.reg[i + 1]:.15g}")
            form.addRow("Numeric value", value)
        else:
            target = self.cell.targets[bank][i]
            name = W.QLineEdit(target.name)
            form.addRow("Position name", name)
            seed = self.cell.q if target.q is None else target.q
            fields = []
            for idx, (key, val) in enumerate(zip("XYZWPR", pose(fk(seed)))):
                f = spin(-5000 if idx < 3 else -360, 5000 if idx < 3 else 360, val, 3)
                form.addRow(key + (" (mm)" if idx < 3 else " (deg)"), f)
                fields.append(f)
        buttons = W.QDialogButtonBox(
            W.QDialogButtonBox.StandardButton.Ok
            | W.QDialogButtonBox.StandardButton.Cancel
        )
        form.addRow(buttons)
        buttons.accepted.connect(dlg.accept)
        buttons.rejected.connect(dlg.reject)
        if dlg.exec() != W.QDialog.DialogCode.Accepted:
            return
        try:
            if bank == "R":
                val = float(value.text())
                if not np.isfinite(val):
                    raise ValueError("Enter a finite register value.")
                self.cell.reg[i + 1] = val
            else:
                target.q = solve(transform([f.value() for f in fields]), seed)
                target.name = name.text().strip() or "Taught"
            self.fill_table()
            self.report(f"Updated {bank}[{i + 1}].")
        except ValueError as exc:
            self.report(exc)

    def compare(self):
        bank, i = self.bank.currentText(), self.table.currentRow()
        if bank == "R" or i < 0:
            return
        target = self.cell.targets[bank][i]
        if target.q is None:
            self.report("Teach a pose to this address first.")
            return
        # Preview is a separate Motion object operating only on copies.
        paths = []
        try:
            for kind in ("J", "L"):
                q = self.cell.q.copy()
                motion = Motion(kind, q, target.q)
                points = [fk(q)[:3, 3]]
                for _ in range(3000):
                    q, done = motion.advance(q, 1.0)
                    points.append(fk(q)[:3, 3])
                    if done:
                        break
                else:
                    raise ValueError("Preview exceeds 120 simulated seconds.")
                paths.append(points)
            self.viewport.compare(paths)
            self.legend.setText(
                "J  pink dashed     L  turquoise dotted     ·     Target "
                + f"{bank}[{i + 1}]  "
                + target.name
            )
            self.report(f"Compared J and L from the same start to {target.name}.")
        except ValueError as exc:
            self.clear_compare()
            self.report(exc)

    def clear_compare(self):
        self.viewport.compare()
        self.legend.setText(
            "Frame axes   X  red     Y  green     Z  blue     ·     Drag to orbit"
        )

    def load_tp(self):
        path, _ = W.QFileDialog.getOpenFileName(
            self,
            "Open teaching program",
            "",
            "Teaching text (*.txt *.tptext);;All files (*)",
        )
        if path:
            try:
                self.editor.setPlainText(Path(path).read_text(encoding="utf-8-sig"))
            except (OSError, UnicodeError) as exc:
                self.report(exc)

    def save_tp(self):
        path, _ = W.QFileDialog.getSaveFileName(
            self,
            "Save teaching program",
            "brick_cycle.tptext",
            "Teaching text (*.tptext);;Text (*.txt)",
        )
        if path:
            try:
                Path(path).write_text(self.editor.toPlainText(), encoding="utf-8")
            except OSError as exc:
                self.report(exc)

    def open_logs(self):
        folder = str(self.recorder.path.parent)
        if not G.QDesktopServices.openUrl(C.QUrl.fromLocalFile(folder)):
            self.report(folder)

    def redraw(self):
        self.viewport.show_frames = self.frame_cb.isChecked()
        self.viewport.show_trail = self.trail_cb.isChecked()
        self.viewport.update_cell(self.cell)

    def sync(self):
        c = self.cell
        ready = c.state == "Ready"
        self.state.setText(c.state)
        self.state.setStyleSheet(
            "background:#f4cebd;color:#832d1d"
            if c.state in ("Fault", "Interlocked")
            else ""
        )
        for w in (self.run, self.step):
            w.setEnabled(c.state in ("Ready", "Paused") and not c.estop)
        self.pause.setEnabled(c.state in ("Running", "Jogging"))
        for w in (
            self.go_j,
            self.go_cart,
            self.teach,
            self.edit,
            self.compare_btn,
            self.open_tp_btn,
        ):
            w.setEnabled(ready)
        self.save_tp_btn.setEnabled(c.state not in ("Running", "Jogging"))
        self.editor.setReadOnly(not ready)
        self.editor.mark(c.line)
        self.location.setText(f"Line {c.line}" if c.line else "MAIN")
        if c.programs and c.state in ("Running", "Paused"):
            op = c.programs[c.sub].code[c.pc]
            self.next_line.setText(
                f"{c.sub}  ·  Instruction at line {op.line}"
                + (f"  ·  WAIT {c.wait_ticks * DT:.2f} s" if c.wait_ticks else "")
            )
        else:
            self.next_line.setText(
                "Reset unlocks editing and restocks the pickup station."
            )
        self.clock.setText(f"Cycle {c.cycle:02d}   {c.cycle_ticks * DT:05.2f} s")
        for leds, values in [
            (self.di_leds, [c.di(i) for i in range(1, 7)]),
            (self.do_leds, c.outputs[1:]),
        ]:
            for led, on in zip(leds, values):
                text = "●  ON" if on else "○  OFF"
                if text != led.text():
                    led.setText(text)
                    led.setStyleSheet(
                        "color:#21704f;font-weight:bold" if on else "color:#788982"
                    )
        scene = (c.q.tobytes(), c.brick.tobytes(), c.held is not None, len(c.trail))
        if scene != self.last_scene:
            self.last_scene = scene
            self.redraw()
            for joint, val in zip(self.actual_j, np.rad2deg(c.q)):
                joint.setText(f"{val:.1f}°")
            xyz = fk(c.q)[:3, 3]
            self.xyz.setText(
                "TCP   "
                + "   ".join(f"{n} {v:.0f}" for n, v in zip("XYZ", xyz))
                + "  mm"
            )
            self.part.setText(
                "Brick held"
                if c.held is not None
                else ("Brick placed" if c.placed else "Brick free")
            )
            sigma = np.linalg.svd(jacobian(c.q), compute_uv=False)[-1]
            self.condition.setStyleSheet("color:#a54c32" if sigma < 18 else "")
            self.condition.setText(
                f"{'Near singularity' if sigma < 18 else 'Posture OK'}   ·   σ min {sigma:.1f} mm/rad"
            )
        if self.bank.currentText() == "R":
            for i, value in enumerate(c.reg[1:]):
                item = self.table.item(i, 1)
                if item and item.text() != f"{value:g}":
                    item.setText(f"{value:g}")
        self.log_btn.setToolTip(str(self.recorder.path))
        self.statusBar().showMessage(
            c.message
            if not self.recorder.error
            else "CSV error: " + self.recorder.error
        )

    def tick(self):
        self.cell.tick()
        self.recorder.offer(snapshot(self.cell))
        self.sync()

    def closeEvent(self, event):
        self.timer.stop()
        self.recorder.close()
        super().closeEvent(event)


def main():
    app = W.QApplication(sys.argv)
    app.setApplicationName("BrickCell")
    app.setOrganizationName("RobotArmLab")
    app.setStyle("Fusion")
    app.setStyleSheet(STYLE)
    window = Window()
    window.show()
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
