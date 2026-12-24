import re
import sys
from PyQt6.QtCore import QIODevice, Qt, QTimer
from PyQt6.QtGui import QFont, QKeyEvent
from PyQt6.QtSerialPort import QSerialPort, QSerialPortInfo
from PyQt6.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QMessageBox,
    QProgressBar,
    QPushButton,
    QSlider,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)

TELEM_RE = re.compile(
    r"MODE=(\w+)\s*\|\s*TRACK=(\d+)\s*\((\d)(\d)(\d)\)\s*\|\s*DIST=([^|\s]+)\s*\|\s*AVOID=(\w+)\s*\|\s*SPD=(\d+)"
)

MODE_STYLE = {
    "AUTO": ("自动循迹 (AUTO)", "#15803d", "#dcfce7"),
    "AVOID": ("自动避障绕行 (AVOID)", "#b45309", "#fef3c7"),
    "UTURN": ("180° 掉头寻线 (UTURN)", "#6d28d9", "#ede9fe"),
    "MANUAL": ("手动控制 (MANUAL)", "#1d4ed8", "#dbeafe"),
}


class CarControlWindow(QMainWindow):
    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("STM32 智能小车上位机 (Qt6 / PyQt6)")
        self.resize(780, 620)
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)

        self.serial = QSerialPort(self)
        self.serial.readyRead.connect(self._on_ready_read)
        self.serial.errorOccurred.connect(self._on_serial_error)
        self._rx_buf = ""
        self._avoid_on = True

        self._build_ui()
        self.refresh_ports()

    def _build_ui(self) -> None:
        root = QWidget(self)
        self.setCentralWidget(root)
        main_layout = QVBoxLayout(root)
        main_layout.setSpacing(10)

        # 1. 串口连接栏
        conn_box = QGroupBox("串口连接（USB 串口默认 115200 / 蓝牙默认 9600）")
        conn_lay = QHBoxLayout(conn_box)
        self.port_combo = QComboBox()
        self.port_combo.setMinimumWidth(240)
        self.baud_combo = QComboBox()
        self.baud_combo.addItems(["115200", "9600"])
        self.btn_refresh = QPushButton("刷新串口")
        self.btn_connect = QPushButton("打开串口")
        self.btn_connect.setStyleSheet("font-weight: bold; padding: 5px 14px;")
        self.btn_refresh.clicked.connect(self.refresh_ports)
        self.btn_connect.clicked.connect(self.toggle_connection)

        conn_lay.addWidget(QLabel("端口:"))
        conn_lay.addWidget(self.port_combo, 1)
        conn_lay.addWidget(QLabel("波特率:"))
        conn_lay.addWidget(self.baud_combo)
        conn_lay.addWidget(self.btn_refresh)
        conn_lay.addWidget(self.btn_connect)
        main_layout.addWidget(conn_box)

        # 2. 实时状态看板
        status_box = QGroupBox("实时状态与传感器监控")
        status_lay = QHBoxLayout(status_box)

        self.mode_badge = QLabel("未连接")
        self.mode_badge.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.mode_badge.setMinimumSize(195, 58)
        self.mode_badge.setFont(QFont("Microsoft YaHei UI", 12, QFont.Weight.Bold))
        self.mode_badge.setStyleSheet(
            "background-color: #e5e7eb; color: #374151; border-radius: 8px; border: 1px solid #cbd5e1;"
        )
        status_lay.addWidget(self.mode_badge)

        # 3 路红外探头指示灯
        track_panel = QVBoxLayout()
        track_title = QLabel("3 路红外循迹 (左 PA4 / 中 PA5 / 右 PB1)")
        track_title.setAlignment(Qt.AlignmentFlag.AlignCenter)
        track_panel.addWidget(track_title)
        leds_row = QHBoxLayout()
        self.ir_labels = []
        for name in ("左", "中", "右"):
            lbl = QLabel(f"{name}\n0")
            lbl.setAlignment(Qt.AlignmentFlag.AlignCenter)
            lbl.setFixedSize(56, 48)
            lbl.setStyleSheet(self._ir_style(False))
            self.ir_labels.append(lbl)
            leds_row.addWidget(lbl)
        self.track_val_lbl = QLabel("状态值: -")
        self.track_val_lbl.setAlignment(Qt.AlignmentFlag.AlignCenter)
        track_panel.addLayout(leds_row)
        track_panel.addWidget(self.track_val_lbl)
        status_lay.addLayout(track_panel)

        # 超声波距离显示
        dist_panel = QVBoxLayout()
        self.dist_lbl = QLabel("障碍距离: ---")
        self.dist_lbl.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.dist_lbl.setFont(QFont("Microsoft YaHei UI", 11, QFont.Weight.Bold))
        self.dist_bar = QProgressBar()
        self.dist_bar.setRange(0, 100)
        self.dist_bar.setValue(0)
        self.dist_bar.setFormat("%v cm")
        self.avoid_lbl = QLabel("避障功能: 开启")
        self.avoid_lbl.setAlignment(Qt.AlignmentFlag.AlignCenter)
        dist_panel.addWidget(self.dist_lbl)
        dist_panel.addWidget(self.dist_bar)
        dist_panel.addWidget(self.avoid_lbl)
        status_lay.addLayout(dist_panel, 1)

        main_layout.addWidget(status_box)

        # 3. 模式切换与遥控面板
        ctrl_row = QHBoxLayout()

        mode_box = QGroupBox("模式切换（答辩演示一键触发）")
        mode_lay = QGridLayout(mode_box)
        self.btn_auto = QPushButton("自动循迹 (A)")
        self.btn_manual = QPushButton("手动控制 (M)")
        self.btn_uturn = QPushButton("180° 掉头寻线 (U)")
        self.btn_avoid = QPushButton("避障开关 (O)")
        self.btn_stop = QPushButton("紧急停车 (S)")
        self.btn_auto.setStyleSheet("background:#dcfce7; color:#166534; font-weight:bold; padding:10px;")
        self.btn_manual.setStyleSheet("background:#dbeafe; color:#1e40af; font-weight:bold; padding:10px;")
        self.btn_uturn.setStyleSheet("background:#ede9fe; color:#5b21b6; font-weight:bold; padding:10px;")
        self.btn_avoid.setStyleSheet("background:#fef3c7; color:#92400e; font-weight:bold; padding:10px;")
        self.btn_stop.setStyleSheet("background:#fee2e2; color:#991b1b; font-weight:bold; padding:10px;")

        self.btn_auto.clicked.connect(lambda: self.send_cmd("A"))
        self.btn_manual.clicked.connect(lambda: self.send_cmd("M"))
        self.btn_uturn.clicked.connect(lambda: self.send_cmd("U"))
        self.btn_avoid.clicked.connect(lambda: self.send_cmd("O"))
        self.btn_stop.clicked.connect(lambda: self.send_cmd("S"))

        mode_lay.addWidget(self.btn_auto, 0, 0)
        mode_lay.addWidget(self.btn_manual, 0, 1)
        mode_lay.addWidget(self.btn_uturn, 1, 0)
        mode_lay.addWidget(self.btn_avoid, 1, 1)
        mode_lay.addWidget(self.btn_stop, 2, 0, 1, 2)
        ctrl_row.addWidget(mode_box, 1)

        dir_box = QGroupBox("手动方向遥控（支持键盘 W/A/S/D 与空格急停）")
        dir_lay = QGridLayout(dir_box)
        self.btn_fwd = QPushButton("前进 (W)")
        self.btn_left = QPushButton("左转 (L)")
        self.btn_center_stop = QPushButton("停止 (S)")
        self.btn_right = QPushButton("右转 (R)")
        self.btn_back = QPushButton("后退 (X)")
        for b in (self.btn_fwd, self.btn_left, self.btn_center_stop, self.btn_right, self.btn_back):
            b.setMinimumHeight(40)
            b.setFont(QFont("Microsoft YaHei UI", 10, QFont.Weight.Bold))

        self.chk_release_stop = QCheckBox("松开按钮自动停车")
        self.chk_release_stop.setChecked(False)

        self._bind_move_btn(self.btn_fwd, "W")
        self._bind_move_btn(self.btn_left, "L")
        self._bind_move_btn(self.btn_right, "R")
        self._bind_move_btn(self.btn_back, "X")
        self.btn_center_stop.clicked.connect(lambda: self.send_cmd("S"))

        speed_row = QHBoxLayout()
        speed_row.addWidget(QLabel("速度档位:"))
        self.speed_slider = QSlider(Qt.Orientation.Horizontal)
        self.speed_slider.setRange(1, 9)
        self.speed_slider.setValue(4)
        self.speed_val_lbl = QLabel("60%")
        self.speed_slider.valueChanged.connect(self._on_speed_changed)
        speed_row.addWidget(self.speed_slider, 1)
        speed_row.addWidget(self.speed_val_lbl)

        dir_lay.addWidget(self.btn_fwd, 0, 1)
        dir_lay.addWidget(self.btn_left, 1, 0)
        dir_lay.addWidget(self.btn_center_stop, 1, 1)
        dir_lay.addWidget(self.btn_right, 1, 2)
        dir_lay.addWidget(self.btn_back, 2, 1)
        dir_lay.addWidget(self.chk_release_stop, 3, 0, 1, 3)
        dir_lay.addLayout(speed_row, 4, 0, 1, 3)
        ctrl_row.addWidget(dir_box, 1)

        main_layout.addLayout(ctrl_row)

        # 4. 实时日志窗
        log_box = QGroupBox("实时串口收发日志")
        log_lay = QVBoxLayout(log_box)
        self.log_view = QTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setFont(QFont("Consolas", 9))
        log_tools = QHBoxLayout()
        btn_clear = QPushButton("清空日志")
        btn_query = QPushButton("查询状态 (?)")
        btn_clear.clicked.connect(self.log_view.clear)
        btn_query.clicked.connect(lambda: self.send_cmd("?"))
        log_tools.addWidget(btn_query)
        log_tools.addStretch(1)
        log_tools.addWidget(btn_clear)
        log_lay.addWidget(self.log_view)
        log_lay.addLayout(log_tools)
        main_layout.addWidget(log_box, 1)

    @staticmethod
    def _ir_style(on_black: bool) -> str:
        if on_black:
            return "background:#111827; color:#f9fafb; border-radius:6px; font-weight:bold;"
        return "background:#f8fafc; color:#475569; border-radius:6px; border:1px solid #cbd5e1;"

    def _bind_move_btn(self, btn: QPushButton, cmd: str) -> None:
        btn.pressed.connect(lambda c=cmd: self.send_cmd(c))
        btn.released.connect(self._on_move_released)

    def _on_move_released(self) -> None:
        if self.chk_release_stop.isChecked():
            self.send_cmd("S")

    def _on_speed_changed(self, gear: int) -> None:
        pct = min(95, 35 + ((gear - 1) * 75) // 10)
        self.speed_val_lbl.setText(f"{pct}%")
        if self.serial.isOpen():
            self.send_cmd(str(gear))

    def refresh_ports(self) -> None:
        prev = self.port_combo.currentData()
        self.port_combo.clear()
        ports = QSerialPortInfo.availablePorts()
        for info in ports:
            desc = f"{info.portName()} - {info.description()}"
            self.port_combo.addItem(desc, info.portName())
        if prev:
            idx = self.port_combo.findData(prev)
            if idx >= 0:
                self.port_combo.setCurrentIndex(idx)
        if not ports:
            self.port_combo.addItem("(未检测到串口)", "")

    def toggle_connection(self) -> None:
        if self.serial.isOpen():
            self.serial.close()
            self.btn_connect.setText("打开串口")
            self.mode_badge.setText("已断开")
            self.mode_badge.setStyleSheet(
                "background-color: #e5e7eb; color: #374151; border-radius: 8px; border: 1px solid #cbd5e1;"
            )
            self._append_log("[LOCAL] 串口已关闭")
            return

        port_name = self.port_combo.currentData()
        if not port_name:
            QMessageBox.warning(self, "提示", "请先插入 USB 转 TTL 或蓝牙模块并点击“刷新串口”。")
            return

        self.serial.setPortName(port_name)
        self.serial.setBaudRate(int(self.baud_combo.currentText()))
        self.serial.setDataBits(QSerialPort.DataBits.Data8)
        self.serial.setParity(QSerialPort.Parity.NoParity)
        self.serial.setStopBits(QSerialPort.StopBits.OneStop)
        self.serial.setFlowControl(QSerialPort.FlowControl.NoFlowControl)

        if self.serial.open(QIODevice.OpenModeFlag.ReadWrite):
            self.btn_connect.setText("关闭串口")
            self._append_log(f"[LOCAL] 已打开 {port_name} ({self.baud_combo.currentText()} 8N1)")
            QTimer.singleShot(150, lambda: self.send_cmd("?"))
        else:
            QMessageBox.critical(self, "打开失败", f"无法打开 {port_name}: {self.serial.errorString()}")

    def send_cmd(self, cmd: str) -> None:
        if not self.serial.isOpen():
            self._append_log(f"[未连接] 跳过指令: {cmd}")
            return
        payload = cmd.encode("ascii", errors="ignore")
        self.serial.write(payload)
        self._append_log(f"[TX] {cmd}")

    def _on_ready_read(self) -> None:
        chunk = bytes(self.serial.readAll()).decode("utf-8", errors="replace")
        self._rx_buf += chunk
        while "\n" in self._rx_buf:
            line, self._rx_buf = self._rx_buf.split("\n", 1)
            line = line.strip()
            if line:
                self._handle_line(line)

    def _handle_line(self, line: str) -> None:
        self._append_log(f"[RX] {line}")
        m = TELEM_RE.search(line)
        if not m:
            return

        mode_key, t_val, b2, b1, b0, dist_txt, avoid_txt, spd_txt = m.groups()
        label_txt, fg, bg = MODE_STYLE.get(mode_key, (mode_key, "#374151", "#e5e7eb"))
        self.mode_badge.setText(label_txt)
        self.mode_badge.setStyleSheet(
            f"background-color: {bg}; color: {fg}; border-radius: 8px; border: 1px solid {fg};"
        )

        bits = [b2 == "1", b1 == "1", b0 == "1"]
        names = ("左", "中", "右")
        for lbl, nm, hit in zip(self.ir_labels, names, bits):
            lbl.setText(f"{nm}\n{'1' if hit else '0'}")
            lbl.setStyleSheet(self._ir_style(hit))
        self.track_val_lbl.setText(f"状态值: {t_val} ({b2}{b1}{b0})")

        if dist_txt == "---":
            self.dist_lbl.setText("障碍距离: 超量程 / 未接")
            self.dist_bar.setValue(0)
            self.dist_bar.setFormat("---")
            self.dist_bar.setStyleSheet("")
        else:
            self.dist_lbl.setText(f"障碍距离: {dist_txt}")
            try:
                cm = float(dist_txt.replace("cm", ""))
            except ValueError:
                cm = 0.0
            val = max(0, min(100, int(round(cm))))
            self.dist_bar.setValue(val)
            self.dist_bar.setFormat(dist_txt)
            if cm < 22.0:
                self.dist_bar.setStyleSheet("QProgressBar::chunk { background-color: #ef4444; }")
            else:
                self.dist_bar.setStyleSheet("QProgressBar::chunk { background-color: #22c55e; }")

        self._avoid_on = avoid_txt.upper() == "ON"
        self.avoid_lbl.setText(f"避障功能: {'开启' if self._avoid_on else '关闭'} | 速度: {spd_txt}%")

    def _on_serial_error(self, err: QSerialPort.SerialPortError) -> None:
        if err == QSerialPort.SerialPortError.NoError:
            return
        if self.serial.isOpen() and err == QSerialPort.SerialPortError.ResourceError:
            self._append_log(f"[ERR] 串口断开: {self.serial.errorString()}")
            self.toggle_connection()

    def _append_log(self, text: str) -> None:
        self.log_view.append(text)
        doc = self.log_view.document()
        if doc.blockCount() > 260:
            cursor = self.log_view.textCursor()
            cursor.movePosition(cursor.MoveOperation.Start)
            cursor.select(cursor.SelectionType.BlockUnderCursor)
            cursor.removeSelectedText()
            cursor.deleteChar()

    def keyPressEvent(self, event: QKeyEvent) -> None:
        if event.isAutoRepeat():
            return
        key_map = {
            Qt.Key.Key_W: "W",
            Qt.Key.Key_S: "X",
            Qt.Key.Key_X: "X",
            Qt.Key.Key_A: "L",
            Qt.Key.Key_D: "R",
            Qt.Key.Key_Space: "S",
            Qt.Key.Key_U: "U",
            Qt.Key.Key_O: "O",
            Qt.Key.Key_M: "M",
        }
        cmd = key_map.get(event.key())
        if cmd:
            self.send_cmd(cmd)
        else:
            super().keyPressEvent(event)


def main() -> int:
    app = QApplication(sys.argv)
    win = CarControlWindow()
    win.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
