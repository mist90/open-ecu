#!/usr/bin/env python3
"""Open ECU Serial Monitor - PyQt6 + pyqtgraph real-time BLDC telemetry viewer."""

import sys
import time
import bisect
import serial
import numpy as np
from datetime import datetime
from serial.tools import list_ports

from PyQt6.QtCore import QObject, QSignalBlocker, QThread, QTimer, pyqtSignal, Qt
from PyQt6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QPushButton, QLabel, QLineEdit, QComboBox, QDoubleSpinBox, QTabWidget,
    QMessageBox, QFrame, QSlider, QGroupBox, QTextEdit, QCheckBox,
    QScrollArea
)
from PyQt6.QtGui import QColor, QTextCharFormat, QTextCursor, QFont

import pyqtgraph as pg

OSC_BUFFER_SIZE = 1024


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = (crc << 1) ^ 0x1021
            else:
                crc = crc << 1
            crc &= 0xFFFF
    return crc


def format_at_command(cmd: str) -> str:
    crc = crc16_ccitt(cmd.encode("ascii"))
    return f"{cmd}*{crc:04X}\r\n"


class SerialWorker(QObject):
    """Background thread that reads the serial port and emits parsed lines."""

    line_received = pyqtSignal(str)
    connection_status = pyqtSignal(bool, str)

    def __init__(self, port: str, baud: int):
        super().__init__()
        self.port = port
        self.baud = baud
        self.serial: serial.Serial | None = None
        self._running = False

    def start_connection(self) -> bool:
        try:
            self.serial = serial.Serial(
                port=self.port,
                baudrate=self.baud,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=0,
            )
            self._running = True
            self.connection_status.emit(True, f"Connected ({self.port})")
            return True
        except serial.SerialException as exc:
            self.connection_status.emit(False, f"Error: {exc}")
            return False

    def stop_connection(self):
        self._running = False
        if self.serial is not None:
            try:
                self.serial.close()
            except Exception:
                pass
            self.serial = None
        self.connection_status.emit(False, "Disconnected")

    def write(self, data: bytes):
        if self.serial is not None and self._running:
            try:
                self.serial.write(data)
            except (OSError, serial.SerialException) as exc:
                self._link_lost(exc)

    def _link_lost(self, exc):
        if self._running:
            self._running = False
            self.connection_status.emit(False, f"Disconnected: {exc}")

    def run(self):
        if self.serial is None:
            return
        buffer = ""
        while self._running:
            try:
                data = self.serial.read(self.serial.in_waiting or 1)
                if not data:
                    time.sleep(0.0005)
                    continue
                buffer += data.decode("ascii", errors="replace")
                while "\n" in buffer:
                    line, buffer = buffer.split("\n", 1)
                    stripped = line.strip()
                    self.line_received.emit(stripped if stripped else "")
            except Exception as exc:
                self._link_lost(exc)
                break


def _style_plot(plot_widget: pg.PlotWidget, title: str = "", bottom_label: str = ""):
    plot_widget.setBackground("#1e1e1e")
    plot_widget.showGrid(x=True, y=True, alpha=0.3)
    plot_widget.addLegend()
    plot_widget.setTitle(title, color="#ffffff", size="12pt")
    if bottom_label:
        plot_widget.setLabel("bottom", bottom_label)
    plot_widget.setLabel("left", color="#cccccc")
    plot_widget.setLabel("bottom", color="#cccccc")


class SpeedController(QWidget):
    """Speed regulator widget that sends AT+SPD commands."""

    def __init__(self, write_callback):
        super().__init__()
        self._write = write_callback
        self._suppress_signal = False
        self._init_ui()

    def _init_ui(self):
        group = QGroupBox("Speed Control")
        layout = QHBoxLayout(group)

        layout.addWidget(QLabel("Target Speed:"))

        self.slider = QSlider(Qt.Orientation.Horizontal)
        self.slider.setRange(0, 5000)
        self.slider.setValue(0)
        self.slider.setTickInterval(500)
        self.slider.setTickPosition(QSlider.TickPosition.TicksBelow)
        self.slider.valueChanged.connect(self._on_slider_changed)
        layout.addWidget(self.slider, stretch=2)

        self.spinbox = QDoubleSpinBox()
        self.spinbox.setRange(0, 50)
        self.spinbox.setDecimals(2)
        self.spinbox.setSingleStep(0.5)
        self.spinbox.setValue(0)
        self.spinbox.setSuffix(" RPS")
        self.spinbox.setMinimumWidth(100)
        self.spinbox.valueChanged.connect(self._on_spinbox_changed)
        layout.addWidget(self.spinbox)

        self.group = group
        outer = QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.addWidget(group)

    def set_enabled(self, enabled: bool):
        self.group.setEnabled(enabled)

    def set_value_from_firmware(self, value: float):
        self._suppress_signal = True
        self.spinbox.setValue(value)
        self.slider.setValue(int(value * 100))
        self._suppress_signal = False

    def _on_slider_changed(self, value: int):
        if self._suppress_signal:
            return
        self._suppress_signal = True
        self.spinbox.setValue(float(value) / 100.0)
        self._suppress_signal = False
        self._send_command()

    def _on_spinbox_changed(self, value: float):
        if self._suppress_signal:
            return
        self._suppress_signal = True
        self.slider.setValue(int(value * 100))
        self._suppress_signal = False
        self._send_command()

    def _send_command(self):
        speed = self.spinbox.value()
        cmd = format_at_command(f"AT+SPD={speed:.2f}")
        self._write(cmd.encode("ascii"))


class CurrentController(QWidget):
    """Current regulator widget that sends AT+CUR commands."""

    def __init__(self, write_callback):
        super().__init__()
        self._write = write_callback
        self._suppress_signal = False
        self._init_ui()

    def _init_ui(self):
        group = QGroupBox("Current Control")
        layout = QHBoxLayout(group)

        layout.addWidget(QLabel("Target Current:"))

        self.slider = QSlider(Qt.Orientation.Horizontal)
        self.slider.setRange(-60, 60)
        self.slider.setValue(0)
        self.slider.setTickInterval(5)
        self.slider.setTickPosition(QSlider.TickPosition.TicksBelow)
        self.slider.valueChanged.connect(self._on_slider_changed)
        layout.addWidget(self.slider, stretch=2)

        self.spinbox = QDoubleSpinBox()
        self.spinbox.setRange(-6.0, 6.0)
        self.spinbox.setDecimals(1)
        self.spinbox.setSingleStep(0.5)
        self.spinbox.setValue(0)
        self.spinbox.setSuffix(" A")
        self.spinbox.setMinimumWidth(100)
        self.spinbox.valueChanged.connect(self._on_spinbox_changed)
        layout.addWidget(self.spinbox)

        self.group = group
        outer = QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.addWidget(group)

    def set_enabled(self, enabled: bool):
        self.group.setEnabled(enabled)

    def set_value_from_firmware(self, value: float):
        self._suppress_signal = True
        self.spinbox.setValue(value)
        self.slider.setValue(int(value * 10))
        self._suppress_signal = False

    def _on_slider_changed(self, value: int):
        if self._suppress_signal:
            return
        self._suppress_signal = True
        self.spinbox.setValue(float(value) / 10.0)
        self._suppress_signal = False
        self._send_command()

    def _on_spinbox_changed(self, value: float):
        if self._suppress_signal:
            return
        self._suppress_signal = True
        self.slider.setValue(int(value * 10))
        self._suppress_signal = False
        self._send_command()

    def _send_command(self):
        current = self.spinbox.value()
        cmd = format_at_command(f"AT+CUR={current:.1f}")
        self._write(cmd.encode("ascii"))


class AccelerationController(QWidget):
    """Slew rate limit on the speed setpoint (AT+ACC), in RPS/s.

    Apply-on-button rather than on valueChanged, like the PID boxes: typing
    "12" into the spinbox passes through 1 on the way, and each intermediate
    value would otherwise be sent to the drive.
    """

    def __init__(self, write_callback):
        super().__init__()
        self._write = write_callback
        self._init_ui()

    def _init_ui(self):
        group = QGroupBox("Acceleration (AT+ACC)")
        layout = QHBoxLayout(group)

        layout.addWidget(QLabel("Ramp Rate:"))

        self.spinbox = QDoubleSpinBox()
        self.spinbox.setRange(0.0, 1000.0)
        self.spinbox.setDecimals(2)
        self.spinbox.setSingleStep(0.5)
        self.spinbox.setValue(0)
        self.spinbox.setSuffix(" RPS/s")
        self.spinbox.setMinimumWidth(110)
        layout.addWidget(self.spinbox, stretch=1)

        self.btn_apply = QPushButton("Apply")
        self.btn_apply.setFixedWidth(60)
        self.btn_apply.clicked.connect(self._on_apply)
        layout.addWidget(self.btn_apply)

        self.group = group
        outer = QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.addWidget(group)

    def set_enabled(self, enabled: bool):
        self.group.setEnabled(enabled)

    def set_value_from_firmware(self, value: float):
        self.spinbox.setValue(value)

    def _on_apply(self):
        cmd = format_at_command(f"AT+ACC={self.spinbox.value():.2f}")
        self._write(cmd.encode("ascii"))


class PiTuningWidget(QWidget):

    def __init__(self, label: str, at_command: str, write_callback,
                 fields: tuple = ("Kp", "Ki"), max_value: float = 100.0):
        super().__init__()
        self._write = write_callback
        self._at_command = at_command
        # AT+FPID takes only kp,ki, and its gains are in volts per amp - ki is
        # around 2067 on MOTOR_1, which does not fit the 0..100 range the
        # speed loops use. CPID also needs a larger range for Ki=200 on JK42BLS01.
        self._fields = fields
        self._init_ui(label, max_value)

    def _init_ui(self, label: str, max_value: float):
        group = QGroupBox(label)
        row = QHBoxLayout(group)

        for name in self._fields:
            row.addWidget(QLabel(f"{name}:"))
            spin = QDoubleSpinBox()
            spin.setDecimals(4)
            spin.setRange(0.0, max_value)
            spin.setSingleStep(0.001)
            spin.setMinimumWidth(80)
            setattr(self, f"spin_{name.lower()}", spin)
            row.addWidget(spin)

        btn = QPushButton("Apply")
        btn.setFixedWidth(60)
        btn.clicked.connect(self._on_apply)
        row.addWidget(btn)

        self.group = group
        outer = QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.addWidget(group)

    def set_values(self, kp: float, ki: float):
        self.spin_kp.setValue(kp)
        self.spin_ki.setValue(ki)

    def _on_apply(self):
        vals = [getattr(self, f"spin_{n.lower()}").value() for n in self._fields]
        args = ",".join(f"{v:.4f}" for v in vals)
        cmd = format_at_command(f"{self._at_command}={args}")
        self._write(cmd.encode("ascii"))


class ControlPanel(QWidget):
    """Control panel widget with speed/current controllers and mode selectors."""

    def __init__(self, write_callback):
        super().__init__()
        self._write = write_callback
        self._suppress_mode_signal = False
        self._init_ui()

    def _init_ui(self):
        group = QGroupBox("Control Panel")
        layout = QVBoxLayout(group)

        self.speed_ctrl = SpeedController(self._write)
        layout.addWidget(self.speed_ctrl)

        self.current_ctrl = CurrentController(self._write)
        layout.addWidget(self.current_ctrl)

        # The velocity loop ramps speed. Open loop commands field speed and current directly.
        self.accel_ctrl = AccelerationController(self._write)
        layout.addWidget(self.accel_ctrl)

        # Electrical algorithm selector (AT+ALGO). Orthogonal to control mode:
        # this picks how the bridge is driven, the modes below pick what is
        # being regulated.
        algo_layout = QHBoxLayout()
        algo_layout.addWidget(QLabel("Traction Algorithm:"))
        self.algorithm_combo = QComboBox()
        self.algorithm_combo.addItems(["6-STEP", "FOC (SVPWM)"])
        self.algorithm_combo.setCurrentIndex(1)  # FOC is the firmware default
        self.algorithm_combo.currentIndexChanged.connect(self._on_algorithm_changed)
        algo_layout.addWidget(self.algorithm_combo)
        layout.addLayout(algo_layout)

        # Control mode selector
        ctrl_mode_layout = QHBoxLayout()
        ctrl_mode_layout.addWidget(QLabel("Control Mode:"))
        self.control_mode_combo = QComboBox()
        self.control_mode_combo.addItems(["OPEN_LOOP", "VELOCITY", "TORQUE"])
        self.control_mode_combo.setCurrentIndex(1)  # VELOCITY
        self.control_mode_combo.currentIndexChanged.connect(self._on_control_mode_changed)
        ctrl_mode_layout.addWidget(self.control_mode_combo)
        layout.addLayout(ctrl_mode_layout)

        # Drive mode selector
        drive_mode_layout = QHBoxLayout()
        drive_mode_layout.addWidget(QLabel("Requested Drive Mode:"))
        self.drive_mode_combo = QComboBox()
        self.drive_mode_combo.addItems(["FORWARD", "REVERSE", "NEUTRAL", "PARKING"])
        self.drive_mode_combo.setCurrentIndex(2)  # NEUTRAL until the board replies
        self._last_drive_mode = self.drive_mode_combo.currentIndex()
        # A suspended drive can require the user to request the same direction again.
        self.drive_mode_combo.activated.connect(self._on_drive_mode_changed)
        drive_mode_layout.addWidget(self.drive_mode_combo)
        layout.addLayout(drive_mode_layout)

        self.spid_widget = PiTuningWidget("Speed PI (AT+SPID)", "AT+SPID", self._write)
        layout.addWidget(self.spid_widget)

        # One current-loop box per algorithm, and only the active one is shown.
        # They are not interchangeable: CPID outputs duty and sees two phases in
        # series, FPID outputs volts and sees one, so on MOTOR_1 the gains are
        # 0.141/132 and 2.20/2067 respectively. Showing both at once invites
        # someone to type one set into the other.
        self.cpid_widget = PiTuningWidget("Current PI (AT+CPID, 6-step)", "AT+CPID",
                                         self._write, max_value=1000.0)
        layout.addWidget(self.cpid_widget)

        self.fpid_widget = PiTuningWidget("FOC d/q Current PI (AT+FPID, V/A)", "AT+FPID",
                                           self._write, fields=("Kp", "Ki"),
                                           max_value=1_000_000.0)
        layout.addWidget(self.fpid_widget)

        self.group = group
        outer = QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.addWidget(group)
        self._update_algorithm_widgets()
        self._update_enabled_states()

    def set_enabled(self, enabled: bool):
        self.setEnabled(enabled)

    def set_max_speed(self, max_rps: float):
        ctrl = self.speed_ctrl
        with QSignalBlocker(ctrl.slider), QSignalBlocker(ctrl.spinbox):
            ctrl.slider.setRange(0, int(max_rps * 100))
            ctrl.spinbox.setRange(0, max_rps)

    def set_current_limits(self, min_a: float, max_a: float):
        # The binary drive may have a higher positive rail; AT+CUR accepts +/-6 A.
        lo, hi = max(-6.0, min_a), min(6.0, max_a)
        ctrl = self.current_ctrl
        with QSignalBlocker(ctrl.slider), QSignalBlocker(ctrl.spinbox):
            ctrl.slider.setRange(int(lo * 10), int(hi * 10))
            ctrl.spinbox.setRange(lo, hi)

    def _on_control_mode_changed(self, index: int):
        if self._suppress_mode_signal:
            return
        cmd = format_at_command(f"AT+MODE={index}")
        self._write(cmd.encode("ascii"))
        self._update_enabled_states()
        self._query_pid_params()

    def _on_algorithm_changed(self, index: int):
        if self._suppress_mode_signal:
            return
        self._write(format_at_command(f"AT+ALGO={index}").encode("ascii"))
        self._update_algorithm_widgets()
        self._query_pid_params()

    def _update_algorithm_widgets(self):
        foc = self.algorithm_combo.currentIndex() == 1
        self.cpid_widget.setVisible(not foc)
        self.fpid_widget.setVisible(foc)

    def _set_algorithm_from_firmware(self, index: int):
        self._suppress_mode_signal = True
        self.algorithm_combo.setCurrentIndex(index)
        self._update_algorithm_widgets()
        self._suppress_mode_signal = False

    def _set_fpid_from_firmware(self, kp: float, ki: float):
        self.fpid_widget.set_values(kp, ki)

    def _on_drive_mode_changed(self, index: int):
        if index == 3:
            # Show PARKING only after readback; older firmware rejects it and keeps driving.
            self.drive_mode_combo.setCurrentIndex(self._last_drive_mode)
        else:
            self._last_drive_mode = index
        cmd = format_at_command(f"AT+DMODE={index}")
        self._write(cmd.encode("ascii"))
        if index == 3:
            self._write(format_at_command("AT+DMODE?").encode("ascii"))
        self._update_enabled_states()

    def _update_enabled_states(self):
        control_mode = self.control_mode_combo.currentIndex()
        traction = self.drive_mode_combo.currentIndex() in (0, 1)

        # OPEN_LOOP (0) uses speed for the rotating field and current for its torque.
        self.speed_ctrl.set_enabled(traction and control_mode in (0, 1))
        self.current_ctrl.set_enabled(traction and control_mode in (0, 2))
        self.accel_ctrl.set_enabled(control_mode == 1)

    def _query_pid_params(self):
        self._write(format_at_command("AT+SPID?").encode("ascii"))
        self._write(format_at_command("AT+CPID?").encode("ascii"))
        self._write(format_at_command("AT+FPID?").encode("ascii"))

    def _set_control_mode_from_firmware(self, index: int):
        self._suppress_mode_signal = True
        self.control_mode_combo.setCurrentIndex(index)
        self._update_enabled_states()
        self._suppress_mode_signal = False

    def _set_drive_mode_from_firmware(self, index: int):
        self._last_drive_mode = index
        self.drive_mode_combo.setCurrentIndex(index)
        self._update_enabled_states()

    def _set_target_speed_from_firmware(self, value: float):
        self.speed_ctrl.set_value_from_firmware(value)

    def _set_target_current_from_firmware(self, value: float):
        self.current_ctrl.set_value_from_firmware(value)

    def _set_acceleration_from_firmware(self, value: float):
        self.accel_ctrl.set_value_from_firmware(value)

    def _set_spid_from_firmware(self, kp: float, ki: float):
        self.spid_widget.set_values(kp, ki)

    def _set_cpid_from_firmware(self, kp: float, ki: float):
        self.cpid_widget.set_values(kp, ki)


class ContinuousTab(QWidget):

    UPDATE_INTERVAL_MS = 16
    CONTROL_FREQ_HZ = 100

    def __init__(self):
        super().__init__()
        self._buffer_size = 5.0
        self._dirty = False
        self._sample_count = 0

        self.t_data = []
        self.bus_voltage = []
        self.target_speed = []
        self.current_speed = []
        self.duty_cycle = []
        self.target_current = []
        self.measured_current = []
        self.current_step = []
        self.next_step = []
        self.pll_step = []
        self.temperature = []

        self._update_timer = QTimer(self)
        self._update_timer.timeout.connect(self._update_plots)
        self._update_timer.start(self.UPDATE_INTERVAL_MS)

        self._init_ui()

    def _init_ui(self):
        layout = QVBoxLayout(self)

        ctrl = QHBoxLayout()
        ctrl.addWidget(QLabel("Time Window (sec):"))
        self.window_spin = QDoubleSpinBox()
        self.window_spin.setRange(1, 60)
        self.window_spin.setSingleStep(0.5)
        self.window_spin.setValue(5)
        self.window_spin.valueChanged.connect(self._on_window_changed)
        ctrl.addWidget(self.window_spin)
        ctrl.addStretch()
        layout.addLayout(ctrl)

        scroll = QScrollArea()
        scroll.setVerticalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAsNeeded)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        scroll.setWidgetResizable(True)

        container = QWidget()
        plot_layout = QVBoxLayout(container)

        self.plot_speeds = pg.PlotWidget()
        self.plot_speeds.setMinimumHeight(250)
        _style_plot(self.plot_speeds, "Speed", bottom_label="Time (s)")
        self.plot_speeds.enableAutoRange(x=False)
        self.curve_spd_tgt  = self.plot_speeds.plot(name="target_speed",  pen=pg.mkPen("#ff0088", width=2))
        self.curve_spd_cur  = self.plot_speeds.plot(name="current_speed", pen=pg.mkPen("#ff4444", width=2))

        self.plot_currents = pg.PlotWidget()
        self.plot_currents.setMinimumHeight(250)
        _style_plot(self.plot_currents, "Current", bottom_label="Time (s)")
        self.plot_currents.enableAutoRange(x=False)
        self.curve_cur_tgt  = self.plot_currents.plot(name="target_current",   pen=pg.mkPen("#aa00ff", width=2))
        self.curve_cur_meas = self.plot_currents.plot(name="measured_current", pen=pg.mkPen("#00ffff", width=2))

        self.plot_duty = pg.PlotWidget()
        self.plot_duty.setMinimumHeight(180)
        _style_plot(self.plot_duty, "Duty Cycle", bottom_label="Time (s)")
        self.plot_duty.setYRange(0, 1)
        self.plot_duty.enableAutoRange(x=False, y=False)
        self.curve_duty = self.plot_duty.plot(name="duty_cycle", pen=pg.mkPen("#ffff00", width=2))

        self.plot_voltage = pg.PlotWidget()
        self.plot_voltage.setMinimumHeight(180)
        _style_plot(self.plot_voltage, "Bus Voltage", bottom_label="Time (s)")
        self.plot_voltage.enableAutoRange(x=False)
        self.curve_bus_volt = self.plot_voltage.plot(name="bus_voltage", pen=pg.mkPen("#ffaa00", width=2))

        self.plot_steps = pg.PlotWidget()
        self.plot_steps.setMinimumHeight(180)
        _style_plot(self.plot_steps, "Commutation Step", bottom_label="Time (s)")
        self.plot_steps.setYRange(0, 5)
        self.plot_steps.enableAutoRange(x=False, y=False)
        self.curve_cur_step  = self.plot_steps.plot(name="current_step", pen=pg.mkPen("#00ff88", width=2))
        self.curve_next_step = self.plot_steps.plot(name="next_step",    pen=pg.mkPen("#ff8800", width=2))
        self.curve_pll_step  = self.plot_steps.plot(name="PLL step",     pen=pg.mkPen("#ff4444", width=2))

        self.plot_temperature = pg.PlotWidget()
        self.plot_temperature.setMinimumHeight(180)
        _style_plot(self.plot_temperature, "Temperature", bottom_label="Time (s)")
        self.plot_temperature.setLabel("left", "NTC (deg C)")
        self.plot_temperature.enableAutoRange(x=False)
        # connect="finite" so the invalid-sensor gaps (see add_sample) break the
        # trace instead of drawing a line across them.
        self.curve_temperature = self.plot_temperature.plot(
            name="temperature", pen=pg.mkPen("#ff66cc", width=2), connect="finite")
        # Thermal cut-out from +MAXVALS. Drawn rather than left to be
        # remembered: this trace crossing the line is the drive dropping to
        # NEUTRAL, and that is worth seeing coming.
        self.line_temp_limit = pg.InfiniteLine(
            angle=0, movable=False,
            pen=pg.mkPen("#ff4444", width=1, style=Qt.PenStyle.DashLine))
        self.line_temp_limit.setVisible(False)
        self.plot_temperature.addItem(self.line_temp_limit)

        plot_layout.addWidget(self.plot_speeds)
        plot_layout.addWidget(self.plot_currents)
        plot_layout.addWidget(self.plot_duty)
        plot_layout.addWidget(self.plot_voltage)
        plot_layout.addWidget(self.plot_steps)
        plot_layout.addWidget(self.plot_temperature)

        scroll.setWidget(container)
        layout.addWidget(scroll, stretch=1)

    def _on_window_changed(self, value: float):
        self._buffer_size = value
        self._trim_buffer()

    def set_temp_limit(self, limit_c: float):
        """Show the firmware's thermal cut-out as a dashed line."""
        self.line_temp_limit.setPos(limit_c)
        self.line_temp_limit.setVisible(True)

    def reset(self):
        self._sample_count = 0
        self.t_data.clear()
        self.bus_voltage.clear()
        self.target_speed.clear()
        self.current_speed.clear()
        self.duty_cycle.clear()
        self.target_current.clear()
        self.measured_current.clear()
        self.current_step.clear()
        self.next_step.clear()
        self.pll_step.clear()
        self.temperature.clear()
        self._dirty = True
        self.plot_speeds.setXRange(0, self._buffer_size)
        self.plot_currents.setXRange(0, self._buffer_size)
        self.plot_duty.setXRange(0, self._buffer_size)
        self.plot_voltage.setXRange(0, self._buffer_size)
        self.plot_steps.setXRange(0, self._buffer_size)
        self.plot_temperature.setXRange(0, self._buffer_size)

    def add_sample(self, fields: list[str]):
        # ">=", not "==": temperature was appended as field 9, and +TM may grow
        # again. Pre-temperature firmware still plots everything else.
        if len(fields) < 9:
            return
        try:
            if fields[0].startswith("+TM:"):
                fields[0] = fields[0][4:]
            cur_step = int(fields[0])
            nxt_step = int(fields[1])
            ts = float(fields[2])
            cs = float(fields[3])
            dc = float(fields[4])
            tc = float(fields[5])
            mc = float(fields[6])
            bv = float(fields[7])
            pll_step = int(float(fields[8]))
            # NaN, not the raw -273 sentinel the firmware sends for an open or
            # unread sensor: plotted as-is it would flatten the whole trace
            # against the top of the axis. NaN leaves a visible gap instead.
            temp = float(fields[9]) if len(fields) > 9 else float("nan")
            if temp < -200.0:
                temp = float("nan")
        except ValueError:
            return

        rel_t = self._sample_count / self.CONTROL_FREQ_HZ

        self._sample_count += 1

        self.t_data.append(rel_t)
        self.bus_voltage.append(bv)
        self.target_speed.append(ts)
        self.current_speed.append(cs)
        self.duty_cycle.append(dc)
        self.target_current.append(tc)
        self.measured_current.append(mc)
        self.current_step.append(cur_step)
        self.next_step.append(nxt_step)
        self.pll_step.append(pll_step)
        self.temperature.append(temp)
        self._dirty = True

        self._trim_buffer()

    def _trim_buffer(self):
        if len(self.t_data) < 256:
            return
        cutoff = self.t_data[-1] - self._buffer_size
        idx = bisect.bisect_left(self.t_data, cutoff)
        if idx > 0:
            self.t_data = self.t_data[idx:]
            self.bus_voltage = self.bus_voltage[idx:]
            self.target_speed = self.target_speed[idx:]
            self.current_speed = self.current_speed[idx:]
            self.duty_cycle = self.duty_cycle[idx:]
            self.target_current = self.target_current[idx:]
            self.measured_current = self.measured_current[idx:]
            self.current_step = self.current_step[idx:]
            self.next_step = self.next_step[idx:]
            self.pll_step = self.pll_step[idx:]
            self.temperature = self.temperature[idx:]

    def _update_plots(self):
        if not self._dirty:
            return
        self._dirty = False

        if not self.t_data:
            self.curve_spd_tgt.setData([], [])
            self.curve_spd_cur.setData([], [])
            self.curve_cur_tgt.setData([], [])
            self.curve_cur_meas.setData([], [])
            self.curve_bus_volt.setData([], [])
            self.curve_duty.setData([], [])
            self.curve_cur_step.setData([], [])
            self.curve_next_step.setData([], [])
            self.curve_pll_step.setData([], [])
            self.curve_temperature.setData([], [])
            return

        tn = np.array(self.t_data, dtype=np.float64)
        self.curve_spd_tgt.setData(tn, np.array(self.target_speed, dtype=np.float64))
        self.curve_spd_cur.setData(tn, np.array(self.current_speed, dtype=np.float64))
        self.curve_cur_tgt.setData(tn, np.array(self.target_current, dtype=np.float64))
        self.curve_cur_meas.setData(tn, np.array(self.measured_current, dtype=np.float64))
        self.curve_bus_volt.setData(tn, np.array(self.bus_voltage, dtype=np.float64))
        self.curve_duty.setData(tn, np.array(self.duty_cycle, dtype=np.float64))
        self.curve_cur_step.setData(tn, np.array(self.current_step, dtype=np.float64))
        self.curve_next_step.setData(tn, np.array(self.next_step, dtype=np.float64))
        self.curve_pll_step.setData(tn, np.array(self.pll_step, dtype=np.float64))
        self.curve_temperature.setData(tn, np.array(self.temperature, dtype=np.float64))

        t_max = max(self._buffer_size, self.t_data[-1] + 0.5)
        t_min = t_max - self._buffer_size
        self.plot_speeds.setXRange(t_min, t_max)
        self.plot_currents.setXRange(t_min, t_max)
        self.plot_duty.setXRange(t_min, t_max)
        self.plot_voltage.setXRange(t_min, t_max)
        self.plot_steps.setXRange(t_min, t_max)
        self.plot_temperature.setXRange(t_min, t_max)


class CurrentWaveformTab(QWidget):
    """Captures +OSC bursts from AT oscilloscope output."""

    # (index, meas_mA, tgt_mA, duty%, position, id_mA, iq_mA, angle_deg_e)
    def __init__(self, write_callback=None):
        super().__init__()
        self._osc_samples: dict[int, tuple[int, ...]] = {}
        self._osc_bad_lines = 0
        self._osc_duplicates = 0
        self._osc_incomplete_bursts = 0
        self._osc_active = False
        self._write = write_callback
        self._init_ui()

    def _init_ui(self):
        layout = QVBoxLayout(self)

        ctrl = QHBoxLayout()
        self.btn_capture = QPushButton("Start OSC")
        self.btn_capture.clicked.connect(self._toggle_capture)
        ctrl.addWidget(self.btn_capture)
        ctrl.addWidget(QLabel("Oscilloscope burst from +OSC stream (20 kHz)"))
        ctrl.addStretch()
        layout.addLayout(ctrl)

        scroll = QScrollArea()
        scroll.setVerticalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAsNeeded)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        scroll.setWidgetResizable(True)
        container = QWidget()
        plots = QVBoxLayout(container)

        # All four currents share one plot: they are the same quantity in
        # amperes, and the whole point of looking at Id/Iq next to the measured
        # current is comparing their scale and ripple directly. Id and Iq are 0
        # in six-step mode, which is itself informative.
        self.plot_currents = pg.PlotWidget()
        _style_plot(self.plot_currents, "Currents (A)", bottom_label="Sample Index")
        self.plot_currents.enableAutoRange(x=False)
        self.plot_currents.setLabel("left", "Current (A)")
        self.curve_meas_cur = self.plot_currents.plot(name="measured", pen=pg.mkPen("#00ffff", width=2))
        self.curve_tgt_cur = self.plot_currents.plot(name="target", pen=pg.mkPen("#aa00ff", width=2))
        self.curve_id = self.plot_currents.plot(name="Id", pen=pg.mkPen("#ffaa00", width=2))
        self.curve_iq = self.plot_currents.plot(name="Iq", pen=pg.mkPen("#44ff44", width=2))
        self.plot_currents.setMinimumHeight(300)
        plots.addWidget(self.plot_currents)

        # Electrical angle gets its own plot - it is degrees, not amps, and it
        # sawtooths 0..360 which would flatten everything else if shared.
        self.plot_angle = pg.PlotWidget()
        _style_plot(self.plot_angle, "Electrical Angle", bottom_label="Sample Index")
        self.plot_angle.enableAutoRange(x=False, y=False)
        self.plot_angle.setYRange(0, 360)
        self.plot_angle.setLabel("left", "angle_e (deg)")
        self.curve_angle = self.plot_angle.plot(name="angle_e", pen=pg.mkPen("#ff8800", width=2))
        self.plot_angle.setMinimumHeight(220)
        plots.addWidget(self.plot_angle)

        self.plot_duty = pg.PlotWidget()
        _style_plot(self.plot_duty, "Duty Cycle", bottom_label="Sample Index")
        self.plot_duty.enableAutoRange(x=False, y=False)
        self.curve_duty = self.plot_duty.plot(name="duty_cycle", pen=pg.mkPen("#ffff00", width=2))
        self.plot_duty.setMinimumHeight(180)
        plots.addWidget(self.plot_duty)

        self.plot_position = pg.PlotWidget()
        _style_plot(self.plot_position, "Hall Position", bottom_label="Sample Index")
        self.plot_position.enableAutoRange(x=False, y=False)
        self.plot_position.setYRange(0, 5)
        self.curve_position = self.plot_position.plot(name="position", pen=pg.mkPen("#4a9eff", width=2))
        self.plot_position.setMinimumHeight(180)
        plots.addWidget(self.plot_position)

        scroll.setWidget(container)
        layout.addWidget(scroll, stretch=1)

        self.label_status = QLabel("Waiting for +OSC burst...")
        self.label_status.setWordWrap(True)
        self.label_status.setStyleSheet("color: #888;")
        layout.addWidget(self.label_status, alignment=Qt.AlignmentFlag.AlignCenter)

    def _toggle_capture(self):
        # OSC=0 abandons an unfinished firmware burst without a terminator.
        self._clear_burst()
        if not self._osc_active:
            self._osc_active = True
            self.btn_capture.setText("Stop OSC")
            self.btn_capture.setStyleSheet("background-color: #ff4444; color: white;")
            self.label_status.setText("Capturing oscilloscope...")
            if self._write is not None:
                cmd = format_at_command("AT+OSC=1")
                self._write(cmd.encode("ascii"))
        else:
            self._osc_active = False
            self.btn_capture.setText("Start OSC")
            self.btn_capture.setStyleSheet("")
            if self._write is not None:
                cmd = format_at_command("AT+OSC=0")
                self._write(cmd.encode("ascii"))


    def _clear_burst(self):
        self._osc_samples.clear()
        self._osc_bad_lines = 0
        self._osc_duplicates = 0

    def reset(self):
        self._clear_burst()
        self._osc_incomplete_bursts = 0
        for curve in (self.curve_meas_cur, self.curve_tgt_cur, self.curve_id,
                      self.curve_iq, self.curve_angle, self.curve_duty,
                      self.curve_position):
            curve.setData([], [])
        self.label_status.setText("Waiting for +OSC burst...")
        self.label_status.setStyleSheet("color: #888;")

    def add_data(self, sample_idx: int, meas_cur: int, tgt_cur: int, duty: int,
                 position: int, i_d: int = 0, i_q: int = 0, angle_e: int = 0):
        if not 0 <= sample_idx < OSC_BUFFER_SIZE:
            self._osc_bad_lines += 1
            return
        if self._osc_samples and sample_idx < next(reversed(self._osc_samples)):
            # The terminator (or OSC=0) may have cut off the previous burst.
            # Never sort samples from two acquisitions into one waveform.
            self.finish_burst(terminated=False)
        if sample_idx in self._osc_samples:
            self._osc_duplicates += 1
            return
        self._osc_samples[sample_idx] = (meas_cur, tgt_cur, duty, position,
                                       i_d, i_q, angle_e)

    @staticmethod
    def _missing_ranges(indices):
        ranges = []
        for index in indices:
            if ranges and index == ranges[-1][1] + 1:
                ranges[-1][1] = index
            else:
                ranges.append([index, index])
        labels = [str(a) if a == b else f"{a}–{b}" for a, b in ranges[:6]]
        if len(ranges) > 6:
            labels.append("…")
        return ", ".join(labels)

    def finish_burst(self, terminated=True):
        if not self._osc_samples:
            if self._osc_bad_lines:
                self.label_status.setText(f"Invalid OSC burst: {self._osc_bad_lines} malformed lines")
                self.label_status.setStyleSheet("color: #ff8844;")
            self._clear_burst()
            return

        n = len(self._osc_samples)
        missing = [i for i in range(OSC_BUFFER_SIZE) if i not in self._osc_samples]
        # A sparse x array joins the two sides of a lost UART chunk with a
        # plausible-looking straight line. Keep the sample clock and put holes
        # in every channel instead; pyqtgraph must not bridge those NaNs.
        x = np.arange(OSC_BUFFER_SIZE, dtype=np.float64)
        values = np.full((OSC_BUFFER_SIZE, 7), np.nan)
        for index, sample in self._osc_samples.items():
            values[index] = sample
        values /= np.array([1000, 1000, 100, 1, 1000, 1000, 1])
        meas_cur, tgt_cur, duty, position, i_d, i_q, angle_e = values.T

        for curve, channel in (
            (self.curve_meas_cur, meas_cur), (self.curve_tgt_cur, tgt_cur),
            (self.curve_id, i_d), (self.curve_iq, i_q),
            (self.curve_duty, duty), (self.curve_position, position),
            (self.curve_angle, angle_e),
        ):
            curve.setData(x, channel, connect="finite")

        x_range = (0, OSC_BUFFER_SIZE - 1 + 10)
        for plot in (self.plot_currents, self.plot_angle, self.plot_duty,
                     self.plot_position):
            plot.setXRange(*x_range)

        problems = []
        if missing:
            problems.append(f"missing {len(missing)} ({self._missing_ranges(missing)})")
        if self._osc_bad_lines:
            problems.append(f"malformed {self._osc_bad_lines}")
        if self._osc_duplicates:
            problems.append(f"duplicates {self._osc_duplicates}")
        if not terminated:
            problems.append("missing end marker")
        self._clear_burst()
        if problems:
            self._osc_incomplete_bursts += 1
            self.label_status.setText(
                f"Incomplete OSC: {n}/{OSC_BUFFER_SIZE} samples | "
                + " | ".join(problems) + " | statistics unavailable"
            )
            self.label_status.setStyleSheet("color: #ff8844;")
            return

        # Ripple is the number worth reading off this view, so put it in the
        # status line rather than making people eyeball it.
        sd = float(np.std(meas_cur))
        error_rms = float(np.sqrt(np.mean((meas_cur - tgt_cur) ** 2)))
        extra = ""
        if np.any(i_q != 0.0):
            extra = (f" | Id {i_d.mean():+.3f} A  Iq {i_q.mean():+.3f} A"
                     f" (sd {float(np.std(i_q)):.4f})")
        self.label_status.setText(
            f"OSC burst: {n}/{OSC_BUFFER_SIZE} samples | measured {meas_cur.mean():+.3f} A "
            f"sd {sd:.4f} A | error RMS {error_rms:.4f} A{extra}"
            f" | incomplete bursts: {self._osc_incomplete_bursts}")
        self.label_status.setStyleSheet("color: #888;")

    def add_line(self, line: str):
        if line in ("", "+OSC:"):
            self.finish_burst()
            return
        if line.startswith("+OSC:"):
            rest = line[5:]
            parts = rest.split(",")
            # 5 fields is pre-FOC firmware; 8 adds Id, Iq and the electrical
            # angle. Accept either so an older board still plots.
            if len(parts) not in (5, 8):
                self._osc_bad_lines += 1
                return
            try:
                vals = [int(p) for p in parts]
            except ValueError:
                self._osc_bad_lines += 1
                return
            vals += [0] * (8 - len(vals))
            self.add_data(*vals)


class ATConsoleTab(QWidget):
    _COLOR_SENT = "#4a9eff"      # TX — blue
    _COLOR_RECV = "#44ff44"      # RX — green
    _COLOR_ERR  = "#ff4444"      # RX ERROR — red

    MAX_LINES = 2000

    def __init__(self, write_callback):
        super().__init__()
        self._write = write_callback
        self._logging = False
        self._init_ui()

    def _init_ui(self):
        layout = QVBoxLayout(self)

        toolbar = QHBoxLayout()
        self.btn_log = QPushButton("Log: OFF")
        self.btn_log.setFixedWidth(90)
        self.btn_log.setCheckable(True)
        self.btn_log.setChecked(False)
        self.btn_log.clicked.connect(self._on_log_toggled)
        toolbar.addWidget(self.btn_log)
        self.chk_autoscroll = QCheckBox("Auto-scroll")
        self.chk_autoscroll.setChecked(True)
        toolbar.addWidget(self.chk_autoscroll)
        self.btn_clear = QPushButton("Clear")
        self.btn_clear.setFixedWidth(70)
        self.btn_clear.clicked.connect(self._clear)
        toolbar.addWidget(self.btn_clear)
        toolbar.addStretch()
        layout.addLayout(toolbar)

        self.log = QTextEdit()
        self.log.setReadOnly(True)
        # Qt trims complete oldest paragraphs, including wrapped/multiline logs.
        self.log.document().setMaximumBlockCount(self.MAX_LINES)
        self.log.setFont(QFont("Monospace", 9))
        self.log.setStyleSheet(
            "QTextEdit { background: #1a1a1a; color: #cccccc; border: 1px solid #444; }"
        )
        layout.addWidget(self.log, stretch=1)

        send_layout = QHBoxLayout()
        self.input = QLineEdit()
        self.input.setPlaceholderText("AT command (e.g. AT+SPD=10.0 — CRC appended automatically)")
        self.input.setFont(QFont("Monospace", 9))
        self.input.returnPressed.connect(self._on_send)
        send_layout.addWidget(self.input, stretch=1)
        self.btn_send = QPushButton("Send")
        self.btn_send.setFixedWidth(70)
        self.btn_send.clicked.connect(self._on_send)
        send_layout.addWidget(self.btn_send)
        layout.addLayout(send_layout)

    def set_enabled(self, enabled: bool):
        self.input.setEnabled(enabled)
        self.btn_send.setEnabled(enabled)

    def log_sent(self, text: str):
        if not self._logging:
            return
        ts = datetime.now().strftime("%H:%M:%S.%f")
        self._append(f"[{ts}] TX: {text.strip()}", self._COLOR_SENT)

    def log_received(self, line: str):
        if not self._logging or not line:
            return
        ts = datetime.now().strftime("%H:%M:%S.%f")
        color = self._COLOR_ERR if line.startswith("ERROR") else self._COLOR_RECV
        self._append(f"[{ts}] RX: {line}", color)

    def _on_log_toggled(self, checked: bool):
        self._logging = checked
        if checked:
            self.btn_log.setText("Log: ON")
            self.btn_log.setStyleSheet("background-color: #44aa44; color: white;")
        else:
            self.btn_log.setText("Log: OFF")
            self.btn_log.setStyleSheet("")

    def _append(self, text: str, color: str):
        cursor = self.log.textCursor()
        cursor.movePosition(QTextCursor.MoveOperation.End)
        if not self.log.document().isEmpty():
            cursor.insertBlock()
        fmt = QTextCharFormat()
        fmt.setForeground(QColor(color))
        cursor.setCharFormat(fmt)
        cursor.insertText(text)
        if self.chk_autoscroll.isChecked():
            sb = self.log.verticalScrollBar()
            sb.setValue(sb.maximum())

    def _on_send(self):
        raw = self.input.text().strip()
        if not raw:
            return
        cmd = format_at_command(raw)
        self.log_sent(cmd)
        self._write(cmd.encode("ascii"))
        self.input.clear()

    def _clear(self):
        self.log.clear()


class MonitorWindow(QMainWindow):

    def __init__(self):
        super().__init__()
        self.setWindowTitle("Open ECU Monitor")
        self.resize(1400, 900)

        self.worker_thread: QThread | None = None
        self.worker: SerialWorker | None = None
        self._connected = False
        self.control_panel: ControlPanel | None = None
        self._maxvals_received = False
        self._sync_target_speed = True
        self._max_speed = 50.0
        self._max_current = 6.0
        self._min_current = -6.0
        self._maxvals_timer: QTimer | None = None

        self.tab_continuous = ContinuousTab()
        self.tab_waveform = CurrentWaveformTab(self._send_data)
        self.tab_at_console = ATConsoleTab(self._send_data)

        self._init_ui()
        self._populate_ports()
        self.control_panel.set_enabled(False)
        self.tab_at_console.set_enabled(False)
        self.tab_waveform.btn_capture.setEnabled(False)

    def _init_ui(self):
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)

        top_bar = QHBoxLayout()
        top_bar.addWidget(QLabel("Port:"))
        self.port_input = QLineEdit("/dev/ttyACM0")
        self.port_input.setMinimumWidth(140)
        top_bar.addWidget(self.port_input)

        self.port_combo = QComboBox()
        self.port_combo.setEditable(True)
        self.port_combo.setMinimumWidth(200)
        self.port_combo.currentTextChanged.connect(self._on_port_selected)
        top_bar.addWidget(self.port_combo)

        top_bar.addWidget(QLabel("Baud:"))
        self.baud_input = QLineEdit("2000000")
        self.baud_input.setFixedWidth(100)
        top_bar.addWidget(self.baud_input)

        self.btn_connect = QPushButton("Start")
        self.btn_connect.setFixedWidth(100)
        self.btn_connect.clicked.connect(self._toggle_connection)
        top_bar.addWidget(self.btn_connect)

        self.status_label = QLabel("Disconnected")
        self.status_label.setStyleSheet("color: #888;")
        top_bar.addWidget(self.status_label)

        top_bar.addStretch()
        root.addLayout(top_bar)

        sep = QFrame()
        sep.setFrameShape(QFrame.Shape.HLine)
        sep.setFrameShadow(QFrame.Shadow.Sunken)
        root.addWidget(sep)

        content_layout = QHBoxLayout()

        tabs = QTabWidget()
        tabs.addTab(self.tab_continuous, "Continuous")
        tabs.addTab(self.tab_waveform, "Current Waveform")
        tabs.addTab(self.tab_at_console, "AT Console")
        content_layout.addWidget(tabs, stretch=3)

        separator = QFrame()
        separator.setFrameShape(QFrame.Shape.VLine)
        separator.setFrameShadow(QFrame.Shadow.Sunken)
        content_layout.addWidget(separator)

        self.control_panel = ControlPanel(self._send_data)
        self.control_panel.setMinimumWidth(250)
        content_layout.addWidget(self.control_panel, stretch=1)

        root.addLayout(content_layout)

    def _send_data(self, data: bytes):
        if self.worker is not None:
            self.worker.write(data)
            self.tab_at_console.log_sent(data.decode("ascii", errors="replace"))

    def _populate_ports(self):
        p = self.port_input.text()
        ports = sorted(p.device for p in list_ports.comports())
        if not ports:
            ports = ["/dev/ttyACM0"]
        if p and p not in ports:
            ports.insert(0, p)
        # Refreshing the list must not discard a manually selected port on reconnect.
        with QSignalBlocker(self.port_combo):
            self.port_combo.clear()
            self.port_combo.addItems(ports)
            self.port_combo.setCurrentText(p or ports[0])
        self.port_input.setText(self.port_combo.currentText())

    def _on_port_selected(self, text: str):
        self.port_input.setText(text)

    def _toggle_connection(self):
        if self._connected:
            self._stop()
        else:
            self._start()

    def _start(self):
        port = self.port_input.text().strip()
        if not port:
            QMessageBox.critical(self, "Error", "Port name is empty.")
            return

        try:
            baud = int(self.baud_input.text().strip())
        except ValueError:
            QMessageBox.critical(self, "Error", "Invalid baud rate.")
            return

        self.worker_thread = QThread()
        self.worker = SerialWorker(port, baud)
        self.worker.moveToThread(self.worker_thread)

        self.worker.line_received.connect(self._on_line)
        self.worker.connection_status.connect(self._on_status)
        self.worker_thread.finished.connect(self.worker.deleteLater)
        self.worker_thread.finished.connect(self.worker_thread.deleteLater)

        if not self.worker.start_connection():
            self._cleanup_thread()
            QMessageBox.critical(self, "Serial Error",
                                 f"Could not open {port}.\n\nCheck permissions and cable.")
            return

        self.worker_thread.started.connect(self.worker.run)
        self.worker_thread.start()

        self._connected = True
        self.btn_connect.setText("Stop")
        self.btn_connect.setStyleSheet("background-color: #ff4444; color: white;")
        self.tab_continuous.reset()
        self.tab_waveform.reset()
        self.tab_waveform.btn_capture.setEnabled(True)
        self.tab_at_console.set_enabled(True)
        if self.control_panel is not None:
            self.control_panel.set_enabled(True)
        self._populate_ports()

        self._maxvals_received = False
        self._send_data(format_at_command("AT+MAXVALS?").encode("ascii"))
        self._maxvals_timer = QTimer(self)
        self._maxvals_timer.setSingleShot(True)
        self._maxvals_timer.timeout.connect(self._on_maxvals_timeout)
        self._maxvals_timer.start(5000)

        self._send_data(format_at_command("AT+STATUS?").encode("ascii"))
        self._send_data(format_at_command("AT+DMODE?").encode("ascii"))
        self._sync_target_speed = True
        self._send_data(format_at_command("AT+ACC?").encode("ascii"))
        self._send_data(format_at_command("AT+SPID?").encode("ascii"))
        self._send_data(format_at_command("AT+CPID?").encode("ascii"))
        self._send_data(format_at_command("AT+ALGO?").encode("ascii"))
        self._send_data(format_at_command("AT+FPID?").encode("ascii"))

    def _stop(self):
        self._connected = False
        if self._maxvals_timer is not None:
            self._maxvals_timer.stop()
            self._maxvals_timer.deleteLater()
            self._maxvals_timer = None
        if self.worker is not None:
            self.worker.stop_connection()
        self._cleanup_thread()
        self.btn_connect.setText("Start")
        self.btn_connect.setStyleSheet("")
        self.status_label.setText("Disconnected")
        self.status_label.setStyleSheet("color: #888;")
        self.tab_at_console.set_enabled(False)
        if self.control_panel is not None:
            self.control_panel.set_enabled(False)
        self.tab_waveform._osc_active = False
        self.tab_waveform.btn_capture.setText("Start OSC")
        self.tab_waveform.btn_capture.setStyleSheet("")
        self.tab_waveform.btn_capture.setEnabled(False)

    def _cleanup_thread(self):
        if self.worker_thread is not None:
            self.worker_thread.quit()
            self.worker_thread.wait(2000)
            self.worker_thread = None
        self.worker = None

    def _on_status(self, connected: bool, text: str):
        if not connected and self._connected:
            self._stop()
        self.status_label.setText(text)
        if connected:
            self.status_label.setStyleSheet("color: #44ff44;")
        else:
            self.status_label.setStyleSheet("color: #888;")

    def _on_line(self, line: str):
        self.tab_at_console.log_received(line)
        if line.startswith("+TM:") or ("+TM:" in line and ";" in line):
            fields = line.split(";")
            self.tab_continuous.add_sample(fields)
            if self._sync_target_speed and len(fields) >= 9:
                try:
                    self._apply_target_speed(float(fields[2]))
                except ValueError:
                    pass
                else:
                    self._sync_target_speed = False
        elif line.startswith("+OSC:"):
            if line == "+OSC:":
                self.tab_waveform.add_line("")
            else:
                self.tab_waveform.add_line(line)
        elif line.startswith("+MAXVALS:"):
            self._parse_maxvals(line)
        elif line.startswith("+STATUS:"):
            self._parse_status(line)
        elif line.startswith("+CUR:"):
            self._parse_float_response(line, "+CUR:", self._apply_target_current)
        elif line.startswith("+ACC:"):
            self._parse_float_response(line, "+ACC:", self._apply_acceleration)
        elif line.startswith("+MODE:"):
            self._handle_mode_prefix(line, "MODE")
        elif line.startswith("+DMODE:"):
            self._handle_mode_prefix(line, "DMODE")
        elif line.startswith("+SPID:"):
            self._parse_pid_response(line, "+SPID:", self._apply_spid)
        elif line.startswith("+CPID:"):
            self._parse_pid_response(line, "+CPID:", self._apply_cpid)
        elif line.startswith("+FPID:"):
            self._parse_pid_response(line, "+FPID:", self._apply_fpid)
        elif line.startswith("+ALGO:"):
            self._handle_algo(line)

    def _parse_float_response(self, line: str, prefix: str, apply) -> None:
        try:
            apply(float(line[len(prefix):]))
        except ValueError:
            pass

    def _apply_target_speed(self, value: float) -> None:
        if self.control_panel is not None:
            self.control_panel._set_target_speed_from_firmware(value)

    def _apply_target_current(self, value: float) -> None:
        if self.control_panel is not None:
            self.control_panel._set_target_current_from_firmware(value)

    def _apply_acceleration(self, value: float) -> None:
        if self.control_panel is not None:
            self.control_panel._set_acceleration_from_firmware(value)

    def _parse_status(self, line: str) -> None:
        try:
            rest = line[len("+STATUS:"):]
            parts = rest.split(",")
            if len(parts) < 3:
                return
            control_mode = int(parts[0])
            # Field 1 is reserved; field 2 is measured speed. Neither is a control input.
            target_current = float(parts[3]) if len(parts) > 3 else 0.0
            # Field 6 (algorithm) exists only on FOC-era firmware.
            algo = int(parts[6]) if len(parts) > 6 else None
            if self.control_panel is not None:
                self.control_panel._set_control_mode_from_firmware(control_mode)
                self.control_panel._set_target_current_from_firmware(target_current)
                if algo in (0, 1):
                    self.control_panel._set_algorithm_from_firmware(algo)
        except (ValueError, IndexError):
            pass

    def _handle_mode_prefix(self, line: str, prefix: str) -> None:
        """Handle +MODE:N or +DMODE:N responses from firmware query."""
        try:
            val = int(line.split(":")[1])
            if self.control_panel is not None:
                if prefix == "MODE":
                    self.control_panel._set_control_mode_from_firmware(val)
                elif prefix == "DMODE":
                    self.control_panel._set_drive_mode_from_firmware(val)
        except (ValueError, IndexError):
            pass


    def _parse_pid_response(self, line: str, prefix: str, apply) -> None:
        try:
            parts = line[len(prefix):].split(",")
            # Legacy PID firmware also reports a third, zero derivative gain.
            if len(parts) == 2 or (len(parts) == 3 and float(parts[2]) == 0.0):
                apply(float(parts[0]), float(parts[1]))
        except ValueError:
            pass

    def _apply_spid(self, kp: float, ki: float) -> None:
        if self.control_panel is not None:
            self.control_panel._set_spid_from_firmware(kp, ki)

    def _apply_cpid(self, kp: float, ki: float) -> None:
        if self.control_panel is not None:
            self.control_panel._set_cpid_from_firmware(kp, ki)

    def _apply_fpid(self, kp: float, ki: float) -> None:
        if self.control_panel is not None:
            self.control_panel._set_fpid_from_firmware(kp, ki)

    def _handle_algo(self, line: str) -> None:
        try:
            val = int(line[len("+ALGO:"):])
        except ValueError:
            return
        if self.control_panel is not None and val in (0, 1):
            self.control_panel._set_algorithm_from_firmware(val)

    def _parse_maxvals(self, line: str) -> None:
        """Parse +MAXVALS:max_spd,min_cur,max_cur,max_volt,max_duty[,max_temp]."""
        try:
            prefix = "+MAXVALS:"
            if not line.startswith(prefix):
                return
            rest = line[len(prefix):]
            parts = rest.split(",")
            # ">=", not "==": max_temp was appended as field 5. An exact match
            # here would have silently rejected the whole response - and with
            # it the slider ranges - the moment the firmware grew a field.
            if len(parts) < 5:
                return
            self._max_speed = float(parts[0])
            self._min_current = float(parts[1])
            self._max_current = float(parts[2])
            # parts[3] = max_voltage, parts[4] = max_duty (stored but not used for sliders)
            if len(parts) > 5:
                self.tab_continuous.set_temp_limit(float(parts[5]))
            if self.control_panel is not None:
                self.control_panel.set_max_speed(self._max_speed)
                self.control_panel.set_current_limits(self._min_current, self._max_current)
            self._maxvals_received = True
            if self._maxvals_timer is not None:
                self._maxvals_timer.stop()
        except (ValueError, IndexError) as exc:
            # Silently use defaults on parse failure
            pass

    def _on_maxvals_timeout(self) -> None:
        """Fallback to default max values if firmware doesn't respond."""
        if not self._maxvals_received:
            # Defaults already set in __init__, just log (no print needed)
            if self.control_panel is not None:
                self.control_panel.set_max_speed(self._max_speed)
                self.control_panel.set_current_limits(self._min_current, self._max_current)

def main():
    # Antialiased noisy paths can hold the GIL for tens of milliseconds, starving
    # SerialWorker even in its QThread and overflowing the 2-Mbaud receive path.
    # Opaque width-2 pens use pyqtgraph's fast segmented drawing without AA.
    pg.setConfigOptions(antialias=False, leftButtonPan=False)
    pg.setConfigOption("background", "#1e1e1e")
    pg.setConfigOption("foreground", "#cccccc")

    app = QApplication(sys.argv)
    app.setStyleSheet("""
        QTabWidget::pane { border: 1px solid #444; }
        QTabBar::tab { padding: 6px 16px; background: #333; color: #ccc; }
        QTabBar::tab:selected { background: #555; color: #fff; }
        QLineEdit, QSpinBox { background: #2a2a2a; color: #eee; border: 1px solid #555; }
        QComboBox { background: #2a2a2a; color: #eee; border: 1px solid #555; }
        QComboBox::drop-down { border: none; }
        QLabel { color: #ccc; }
        QSlider::groove:horizontal { border: 1px solid #555; height: 8px; background: #2a2a2a; border-radius: 4px; }
        QSlider::handle:horizontal { background: #4a9eff; width: 18px; margin-top: -6px; margin-bottom: -6px; border-radius: 9px; }
        QGroupBox { color: #ccc; border: 1px solid #555; margin-top: 6px; }
        QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 4px; }
    """)
    window = MonitorWindow()
    window.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
