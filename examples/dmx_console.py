# SPDX-License-Identifier: GPL-3.0-only
"""심플 DMX 송신 콘솔 + COM6 실시간 비주얼라이저 (PySide6, 자동 그라데이션 포함).

실행 예:
    pip install PySide6 pyserial
    python dmx_console.py --tx COM5 --rx COM6 --channels 64
    python dmx_console.py --tx COM5 --rx COM6 --channels 512
"""

import argparse
import math
import os
import sys
import threading
import time

sys.path.insert(
    0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "python")
)
from dmx_ft232 import Dmx  # noqa: E402

try:
    import serial
except ImportError:
    sys.exit("pyserial 이 필요합니다:  pip install pyserial")

from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QColor, QFont, QPainter
from PySide6.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QScrollArea,
    QSlider,
    QSpinBox,
    QVBoxLayout,
    QWidget,
)


# --------------------------------------------------------------------------- RX 수신 스레드
class RxStreamReader(threading.Thread):
    """COM6(250000 8N2)에서 프레임을 추출해 최신 채널 배열(길이 n)을 갱신한다."""

    def __init__(self, port_name: str, channel_count: int):
        super().__init__(daemon=True)
        self.port_name = port_name
        self.channel_count = channel_count
        self.stop_flag = threading.Event()
        self.lock = threading.Lock()

        self.ser = None
        self.connected = False
        self.last_error = ""

        self.latest_channels = bytearray(channel_count)
        self.latest_raw_preview = b""
        self.total_bytes = 0
        self.total_frames = 0
        self._buf = bytearray()

    def run(self):
        try:
            self.ser = serial.Serial(
                self.port_name,
                250000,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_TWO,
                timeout=0.05,
            )
            self.ser.reset_input_buffer()
            with self.lock:
                self.connected = True
                self.last_error = ""
        except Exception as exc:
            with self.lock:
                self.connected = False
                self.last_error = str(exc)
            return

        n = self.channel_count
        frame_total_len = 1 + n  # Start Code(0x00) + n channels

        while not self.stop_flag.is_set():
            try:
                waiting = self.ser.in_waiting
                data = self.ser.read(max(1, waiting))
            except Exception as exc:
                if self.stop_flag.is_set():
                    break
                with self.lock:
                    self.last_error = str(exc)
                time.sleep(0.02)
                continue

            if not data:
                continue

            with self.lock:
                self.total_bytes += len(data)
                self._buf += data

                while len(self._buf) >= frame_total_len:
                    if (
                        len(self._buf) > frame_total_len
                        and self._buf[0] == 0x00
                        and self._buf[1] == 0x00
                    ):
                        del self._buf[0]
                        continue

                    sc_idx = 0
                    if self._buf[0] != 0x00:
                        found = self._buf.find(b"\x00")
                        if found < 0:
                            self._buf.clear()
                            break
                        sc_idx = found
                        if len(self._buf) - sc_idx < frame_total_len:
                            del self._buf[:sc_idx]
                            break

                    start = sc_idx
                    end = start + frame_total_len
                    chans = bytes(self._buf[start + 1 : end])
                    raw = bytes(self._buf[start : min(len(self._buf), end + 1)])
                    del self._buf[:end]

                    self.latest_channels[:] = chans
                    self.latest_raw_preview = raw[:24]
                    self.total_frames += 1

        try:
            if self.ser and self.ser.is_open:
                self.ser.close()
        except Exception:
            pass

    def snapshot(self):
        with self.lock:
            return (
                self.connected,
                self.last_error,
                bytes(self.latest_channels),
                self.latest_raw_preview,
                self.total_bytes,
                self.total_frames,
            )

    def stop(self):
        self.stop_flag.set()
        self.join(timeout=1.5)


# --------------------------------------------------------------------------- RX 비주얼라이저 위젯
class DmxVisualizerWidget(QWidget):
    """1..N 채널 레벨을 바 + 컬러 히트맵으로 그리는 커스텀 위젯."""

    def __init__(self, channel_count: int, parent=None):
        super().__init__(parent)
        self.channel_count = channel_count
        self.values = [0] * channel_count
        self.setMinimumHeight(220)

    def set_values(self, data: bytes):
        if len(data) != self.channel_count:
            self.channel_count = len(data)
            self.values = [0] * self.channel_count
        for i, v in enumerate(data):
            self.values[i] = v
        self.update()

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing, False)

        w = self.width()
        h = self.height()
        painter.fillRect(0, 0, w, h, QColor("#12151c"))

        n = max(1, len(self.values))
        pad_x = 8
        pad_top = 8
        pad_bottom = 22
        plot_w = max(10, w - pad_x * 2)
        plot_h = max(20, h - pad_top - pad_bottom)

        painter.setPen(QColor("#262c3a"))
        painter.drawLine(pad_x, pad_top, pad_x + plot_w, pad_top)
        painter.drawLine(
            pad_x, pad_top + plot_h // 2, pad_x + plot_w, pad_top + plot_h // 2
        )
        painter.drawLine(pad_x, pad_top + plot_h, pad_x + plot_w, pad_top + plot_h)

        col_w = plot_w / n
        for idx, val in enumerate(self.values):
            x = int(pad_x + idx * col_w)
            next_x = int(pad_x + (idx + 1) * col_w)
            bar_w = max(1, next_x - x - (1 if col_w >= 4 else 0))

            ratio = val / 255.0
            bar_h = int(ratio * plot_h)
            y = pad_top + plot_h - bar_h

            if val == 0:
                color = QColor("#1d222d")
            else:
                hue = int(200 - ratio * 160)
                color = QColor.fromHsv(max(0, hue), 215, int(90 + ratio * 165))

            if bar_h > 0:
                painter.fillRect(x, y, bar_w, bar_h, color)

            painter.fillRect(x, pad_top + plot_h + 4, bar_w, 6, color)

        painter.setPen(QColor("#9aa4b8"))
        font = QFont("Consolas", 9)
        painter.setFont(font)
        painter.drawText(
            pad_x,
            h - 3,
            f"CH 1 .. {n}   |   MAX: {max(self.values) if self.values else 0}   |   ACTIVE(>0): {sum(1 for v in self.values if v > 0)}",
        )


# --------------------------------------------------------------------------- 메인 윈도우
class ConsoleVisualizerWindow(QMainWindow):
    def __init__(
        self,
        tx_port: str,
        rx_port: str,
        channels: int,
        fps: int,
        lib_path: str | None,
    ):
        super().__init__()
        self.tx_port = tx_port
        self.rx_port = rx_port
        self.channels = channels
        self.fps = fps
        self.lib_path = lib_path

        self.dmx: Dmx | None = None
        self.rx_reader: RxStreamReader | None = None
        self.base_values = [0] * channels
        self.master_level = 255
        self._block_slider_sync = False

        # 자동 그라데이션 상태
        self.auto_phase = 0.0
        self._last_anim_time = time.perf_counter()

        self._last_rx_frames = 0
        self._last_rx_time = time.perf_counter()
        self._cur_rx_fps = 0.0

        self.setWindowTitle(
            f"DMX 심플 콘솔 & 비주얼라이저 (TX: {tx_port} / RX: {rx_port}, {channels}ch)"
        )
        self.resize(1160, 780)
        self._build_ui()
        self._open_devices()

        self.ui_timer = QTimer(self)
        self.ui_timer.setInterval(33)  # ~30 Hz 애니메이션 + RX UI 갱신
        self.ui_timer.timeout.connect(self._on_ui_tick)
        self.ui_timer.start()

    def _build_ui(self):
        root = QWidget()
        self.setCentralWidget(root)
        main_layout = QVBoxLayout(root)

        # 상단 연결/전송 제어 바
        top_bar = QHBoxLayout()
        self.btn_connect = QPushButton("연결 재시작")
        self.btn_connect.clicked.connect(self._restart_devices)

        self.chk_pause = QCheckBox("TX 일시정지 (Pause)")
        self.chk_pause.toggled.connect(self._on_pause_toggled)

        self.btn_blackout = QPushButton("Blackout (0)")
        self.btn_blackout.clicked.connect(self._on_blackout)

        self.btn_full = QPushButton("All Full (255)")
        self.btn_full.clicked.connect(self._on_all_full)

        self.btn_ramp = QPushButton("고정 그라데이션")
        self.btn_ramp.clicked.connect(self._on_gradient)

        self.chk_auto_grad = QCheckBox("자동 그라데이션")
        self.chk_auto_grad.toggled.connect(self._on_auto_grad_toggled)

        self.cmb_wave = QComboBox()
        self.cmb_wave.addItems(["톱니파 (Saw)", "삼각파 (Triangle)", "사인파 (Sine)"])

        self.spin_speed = QSpinBox()
        self.spin_speed.setRange(-240, 240)
        self.spin_speed.setValue(32)
        self.spin_speed.setSuffix(" ch/s")
        self.spin_speed.setToolTip("양수: 오른쪽 이동, 음수: 왼쪽 이동, 0: 정지")

        top_bar.addWidget(QLabel(f"<b>TX:</b> {self.tx_port}"))
        top_bar.addWidget(QLabel(f"<b>RX:</b> {self.rx_port}"))
        top_bar.addWidget(self.btn_connect)
        top_bar.addWidget(self.chk_pause)
        top_bar.addWidget(self.btn_blackout)
        top_bar.addWidget(self.btn_full)
        top_bar.addWidget(self.btn_ramp)
        top_bar.addWidget(self.chk_auto_grad)
        top_bar.addWidget(self.cmb_wave)
        top_bar.addWidget(self.spin_speed)
        top_bar.addStretch()

        top_bar.addWidget(QLabel("FPS:"))
        self.spin_fps = QSpinBox()
        self.spin_fps.setRange(1, 44)
        self.spin_fps.setValue(self.fps)
        self.spin_fps.valueChanged.connect(self._on_fps_changed)
        top_bar.addWidget(self.spin_fps)

        main_layout.addLayout(top_bar)

        # 마스터 디머
        master_box = QGroupBox("마스터 디머 (Master)")
        master_layout = QHBoxLayout(master_box)
        self.lbl_master = QLabel("255")
        self.lbl_master.setMinimumWidth(36)
        self.slider_master = QSlider(Qt.Horizontal)
        self.slider_master.setRange(0, 255)
        self.slider_master.setValue(255)
        self.slider_master.valueChanged.connect(self._on_master_changed)
        master_layout.addWidget(self.slider_master)
        master_layout.addWidget(self.lbl_master)
        main_layout.addWidget(master_box)

        # 채널 페이더 그리드 (스크롤 가능)
        fader_box = QGroupBox(f"채널 페이더 (CH 1 .. {self.channels})")
        fader_outer = QVBoxLayout(fader_box)

        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        fader_container = QWidget()
        grid = QGridLayout(fader_container)
        grid.setSpacing(6)

        self.sliders: list[QSlider] = []
        self.val_labels: list[QLabel] = []

        cols = 16
        for ch_idx in range(self.channels):
            cell = QVBoxLayout()
            cell.setContentsMargins(2, 2, 2, 2)
            cell.setSpacing(2)

            lbl_ch = QLabel(f"{ch_idx + 1}")
            lbl_ch.setAlignment(Qt.AlignCenter)
            lbl_ch.setStyleSheet("color: #666; font-size: 10px;")

            sld = QSlider(Qt.Vertical)
            sld.setRange(0, 255)
            sld.setValue(0)
            sld.setMinimumHeight(110)
            sld.valueChanged.connect(
                lambda v, idx=ch_idx: self._on_channel_changed(idx, v)
            )

            lbl_val = QLabel("0")
            lbl_val.setAlignment(Qt.AlignCenter)
            lbl_val.setStyleSheet("font-family: Consolas; font-size: 11px;")

            cell.addWidget(lbl_ch)
            cell.addWidget(sld, alignment=Qt.AlignHCenter)
            cell.addWidget(lbl_val)

            row = ch_idx // cols
            col = ch_idx % cols
            grid.addLayout(cell, row, col)

            self.sliders.append(sld)
            self.val_labels.append(lbl_val)

        scroll.setWidget(fader_container)
        fader_outer.addWidget(scroll)
        main_layout.addWidget(fader_box, stretch=3)

        # RX 비주얼라이저 영역
        rx_box = QGroupBox(f"RX 비주얼라이저 ({self.rx_port} 실시간 수신)")
        rx_layout = QVBoxLayout(rx_box)

        rx_stat_row = QHBoxLayout()
        self.lbl_rx_status = QLabel("RX: 대기 중")
        self.lbl_rx_fps = QLabel("RX FPS: 0.0")
        self.lbl_rx_frames = QLabel("Frames: 0")
        self.lbl_rx_bytes = QLabel("Bytes: 0")
        self.lbl_tx_stats = QLabel("TX Stats: -")
        self.lbl_rx_hex = QLabel("Preview: -")
        self.lbl_rx_hex.setStyleSheet("font-family: Consolas; color: #444;")

        rx_stat_row.addWidget(self.lbl_rx_status)
        rx_stat_row.addWidget(self.lbl_rx_fps)
        rx_stat_row.addWidget(self.lbl_rx_frames)
        rx_stat_row.addWidget(self.lbl_rx_bytes)
        rx_stat_row.addWidget(self.lbl_tx_stats)
        rx_stat_row.addStretch()
        rx_stat_row.addWidget(self.lbl_rx_hex)

        self.visualizer = DmxVisualizerWidget(self.channels)
        rx_layout.addLayout(rx_stat_row)
        rx_layout.addWidget(self.visualizer)
        main_layout.addWidget(rx_box, stretch=2)

    def _open_devices(self):
        self._close_devices()

        try:
            d = Dmx(self.tx_port, self.channels, lib_path=self.lib_path)
            interval_us = max(23000, int(1_000_000 / self.spin_fps.value()))
            d.set_timing(120, 16, interval_us)
            d.blackout()
            d.start()
            self.dmx = d
        except Exception as exc:
            self.dmx = None
            QMessageBox.warning(
                self, "TX 포트 오류", f"{self.tx_port} 오픈 실패:\n{exc}"
            )

        reader = RxStreamReader(self.rx_port, self.channels)
        reader.start()
        self.rx_reader = reader
        self._last_rx_frames = 0
        self._last_rx_time = time.perf_counter()
        self._last_anim_time = time.perf_counter()

        self._push_scaled_frame()

    def _close_devices(self):
        if self.rx_reader is not None:
            self.rx_reader.stop()
            self.rx_reader = None
        if self.dmx is not None:
            try:
                self.dmx.stop()
            except Exception:
                pass
            try:
                self.dmx.close()
            except Exception:
                pass
            self.dmx = None

    def _restart_devices(self):
        self._open_devices()

    def _push_scaled_frame(self):
        scale = self.master_level / 255.0
        out = bytes(int(round(v * scale)) for v in self.base_values)
        if self.dmx is not None:
            try:
                self.dmx.set_channels(1, out)
            except Exception:
                pass

    def _set_all_base_values(self, values: list[int], sync_sliders: bool = True):
        self.base_values = [
            max(0, min(255, int(v))) for v in values[: self.channels]
        ]
        if sync_sliders:
            self._block_slider_sync = True
            try:
                for idx, v in enumerate(self.base_values):
                    self.sliders[idx].setValue(v)
                    self.val_labels[idx].setText(str(v))
            finally:
                self._block_slider_sync = False
        else:
            for idx, v in enumerate(self.base_values):
                self.val_labels[idx].setText(str(v))
        self._push_scaled_frame()

    def _compute_gradient_frame(self, phase: float) -> list[int]:
        span = max(1, self.channels)
        mode = self.cmb_wave.currentIndex()
        vals: list[int] = []
        for i in range(self.channels):
            # phase 가 증가할 때 패턴이 오른쪽으로 흐르도록 위상 차감
            pos = ((i - phase) % span) / span
            if mode == 0:  # 톱니파
                level = pos
            elif mode == 1:  # 삼각파
                level = 1.0 - abs(2.0 * pos - 1.0)
            else:  # 사인파
                level = 0.5 + 0.5 * math.sin(2.0 * math.pi * pos - math.pi / 2.0)
            vals.append(int(round(level * 255.0)))
        return vals

    def _step_auto_gradient(self, dt: float):
        speed = self.spin_speed.value()
        span = max(1, self.channels)
        self.auto_phase = (self.auto_phase + speed * dt) % span
        vals = self._compute_gradient_frame(self.auto_phase)
        # 채널 수가 많을 때 매 틱마다 전체 QSlider 위젯을 다시 그리는 부하를 피하려면
        # 128채널 이하일 때만 슬라이더 핸들까지 동기화
        self._set_all_base_values(vals, sync_sliders=(self.channels <= 128))

    def _on_auto_grad_toggled(self, checked: bool):
        self._last_anim_time = time.perf_counter()
        if checked:
            self._step_auto_gradient(0.0)

    def _on_channel_changed(self, idx: int, val: int):
        self.val_labels[idx].setText(str(val))
        if self._block_slider_sync:
            return
        if self.chk_auto_grad.isChecked():
            self.chk_auto_grad.setChecked(False)
        self.base_values[idx] = val
        self._push_scaled_frame()

    def _on_master_changed(self, val: int):
        self.master_level = val
        self.lbl_master.setText(str(val))
        self._push_scaled_frame()

    def _on_pause_toggled(self, checked: bool):
        if self.dmx is not None:
            try:
                self.dmx.set_paused(checked)
            except Exception:
                pass

    def _on_blackout(self):
        if self.chk_auto_grad.isChecked():
            self.chk_auto_grad.setChecked(False)
        self._set_all_base_values([0] * self.channels, sync_sliders=True)
        if self.dmx is not None:
            try:
                self.dmx.blackout()
            except Exception:
                pass

    def _on_all_full(self):
        if self.chk_auto_grad.isChecked():
            self.chk_auto_grad.setChecked(False)
        self._set_all_base_values([255] * self.channels, sync_sliders=True)

    def _on_gradient(self):
        if self.chk_auto_grad.isChecked():
            self.chk_auto_grad.setChecked(False)
        n = max(1, self.channels - 1)
        vals = [int(round((i / n) * 255)) for i in range(self.channels)]
        self._set_all_base_values(vals, sync_sliders=True)

    def _on_fps_changed(self, fps: int):
        if self.dmx is not None:
            interval_us = max(23000, int(1_000_000 / max(1, fps)))
            try:
                self.dmx.set_timing(120, 16, interval_us)
            except Exception:
                pass

    def _on_ui_tick(self):
        now = time.perf_counter()
        anim_dt = max(0.0, min(0.25, now - self._last_anim_time))
        self._last_anim_time = now

        if self.chk_auto_grad.isChecked() and not self.chk_pause.isChecked():
            self._step_auto_gradient(anim_dt)

        if self.rx_reader is not None:
            connected, err, chans, preview, total_b, total_f = self.rx_reader.snapshot()
            dt = now - self._last_rx_time
            if dt >= 0.25:
                self._cur_rx_fps = (total_f - self._last_rx_frames) / dt
                self._last_rx_frames = total_f
                self._last_rx_time = now

            if connected:
                self.lbl_rx_status.setText("RX: 연결됨")
                self.lbl_rx_status.setStyleSheet("color: #1b7f3b; font-weight: bold;")
            else:
                self.lbl_rx_status.setText(
                    f"RX: 오류 ({err[:30]})" if err else "RX: 끊김"
                )
                self.lbl_rx_status.setStyleSheet("color: #b42318; font-weight: bold;")

            self.lbl_rx_fps.setText(f"RX FPS: {self._cur_rx_fps:.1f}")
            self.lbl_rx_frames.setText(f"Frames: {total_f}")
            self.lbl_rx_bytes.setText(f"Bytes: {total_b}")
            self.lbl_rx_hex.setText(f"Hex: {preview.hex(' ') if preview else '-'}")
            self.visualizer.set_values(chans)

        if self.dmx is not None:
            try:
                tx_f, tx_e = self.dmx.stats()
                self.lbl_tx_stats.setText(f"TX: {tx_f}f / err={tx_e}")
            except Exception:
                self.lbl_tx_stats.setText("TX: -")

    def closeEvent(self, event):
        self.ui_timer.stop()
        self._close_devices()
        super().closeEvent(event)


def main():
    ap = argparse.ArgumentParser(
        description="DMX 심플 콘솔 & COM6 비주얼라이저 (PySide6)"
    )
    ap.add_argument("--tx", required=True, help="송신 포트 (예: COM5)")
    ap.add_argument("--rx", required=True, help="수신 포트 (예: COM6)")
    ap.add_argument(
        "--channels", type=int, default=64, help="채널 수 1..512 (기본: 64)"
    )
    ap.add_argument("--fps", type=int, default=40, help="송신 목표 FPS (기본: 40)")
    ap.add_argument("--lib", help="공유 라이브러리 경로 (선택)")
    args = ap.parse_args()

    if not 1 <= args.channels <= 512:
        sys.exit("--channels 는 1..512")

    app = QApplication(sys.argv)
    win = ConsoleVisualizerWindow(
        tx_port=args.tx,
        rx_port=args.rx,
        channels=args.channels,
        fps=args.fps,
        lib_path=args.lib,
    )
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()