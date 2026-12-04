"""Main window: 3D view in the middle, control panel on the right, status bar below."""
from __future__ import annotations

import datetime as _dt
import json
import math
import os
import threading
import time

import numpy as np
from PySide6.QtCore import QObject, Qt, QTimer, Signal
from PySide6.QtGui import QAction, QKeySequence
from PySide6.QtWidgets import (
    QCheckBox, QComboBox, QDialog, QDialogButtonBox, QDoubleSpinBox, QFileDialog, QFormLayout,
    QGroupBox, QHBoxLayout, QLabel, QLineEdit, QListWidget, QListWidgetItem, QMainWindow, QMessageBox,
    QPushButton, QScrollArea, QSlider, QSplitter, QVBoxLayout, QWidget,
)

from .. import protocol as P
from ..cloud import PointRing
from ..config import Config
from ..device import ControlClient, DeviceError, DeviceStatus, discover
from ..export import export as export_points
from ..lvx2 import Lvx2Device, Lvx2Writer
from ..sim import FakeLidar
from ..source import FileSource, LiveSource, Source, SourceError
from .cloud_view import CloudView

VIEWER_DIR = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
MODES = [("live", "라이다"), ("sim", "가상 라이다"), ("file", "LVX2 파일")]
COLOR_LABELS = [("reflectivity", "반사도"), ("distance", "거리"), ("height", "높이"), ("single", "단색")]
WINDOW_STEPS = [0.1, 0.2, 0.3, 0.5, 0.75, 1.0, 1.5, 2.0, 3.0, 4.0, 5.0, 7.0, 10.0]


class _Bridge(QObject):
    done = Signal(object, object, object)  # callback, result, error


class MainWindow(QMainWindow):
    def __init__(self, cfg: Config, config_path: str | None = None):
        super().__init__()
        self.cfg = cfg
        self.config_path = config_path
        self.setWindowTitle("Livox Mid-360 뷰어")
        self.resize(1440, 900)

        self.ring = PointRing()
        self.view = CloudView(self.ring)
        self.view.window_s = cfg.window_s
        self.view.color_mode = cfg.color_mode
        self.view.point_size = cfg.point_size
        self.view.hide_tagged = cfg.hide_tagged

        self.source: Source | None = None
        self.mode = "live"
        self.control: ControlClient | None = None
        self.sim: FakeLidar | None = None
        self.recorder: Lvx2Writer | None = None
        self.record_started = 0.0
        self.status = DeviceStatus()
        self.last_imu: P.ImuSample | None = None
        self.paused = False
        self._bridge = _Bridge()
        self._bridge.done.connect(self._on_bg_done)
        self._busy = 0
        self._last_panel_update = 0.0
        self._last_status_query = 0.0

        self._build_ui()
        self._build_menus()

        self.timer = QTimer(self)
        self.timer.setTimerType(Qt.TimerType.PreciseTimer)  # the default coarse timer ticks at ~15.6 ms steps on Windows
        self.timer.setInterval(16)
        self.timer.timeout.connect(self._tick)
        self.timer.start()

    # ================================================================ UI construction
    def _build_ui(self):
        panel = QWidget()
        lay = QVBoxLayout(panel)
        lay.addWidget(self._group_connection())
        lay.addWidget(self._group_display())
        lay.addWidget(self._group_status())
        lay.addWidget(self._group_record())
        lay.addWidget(self._group_playback())
        lay.addStretch(1)
        scroll = QScrollArea()
        scroll.setWidget(panel)
        scroll.setWidgetResizable(True)
        scroll.setMinimumWidth(340)
        split = QSplitter(Qt.Orientation.Horizontal)
        split.addWidget(self.view)
        split.addWidget(scroll)
        split.setStretchFactor(0, 1)
        split.setSizes([1080, 360])
        self.setCentralWidget(split)
        self.info_label = QLabel()
        self.statusBar().addPermanentWidget(self.info_label)
        self.view.fpsChanged.connect(lambda _f: None)

    def _group_connection(self):
        g = QGroupBox("연결")
        f = QFormLayout(g)
        self.mode_box = QComboBox()
        for key, label in MODES:
            self.mode_box.addItem(label, key)
        f.addRow("데이터 출처", self.mode_box)
        self.lidar_ip_edit = QLineEdit(self.cfg.lidar_ip)
        self.host_ip_edit = QLineEdit(self.cfg.host_ip)
        f.addRow("라이다 IP", self.lidar_ip_edit)
        f.addRow("PC IP", self.host_ip_edit)
        row = QHBoxLayout()
        self.connect_btn = QPushButton("연결")
        self.connect_btn.clicked.connect(self._toggle_connect)
        self.discover_btn = QPushButton("장치 찾기")
        self.discover_btn.clicked.connect(self._discover)
        row.addWidget(self.connect_btn)
        row.addWidget(self.discover_btn)
        f.addRow(row)
        self.device_list = QListWidget()
        self.device_list.setMaximumHeight(70)
        self.device_list.itemClicked.connect(self._pick_device)
        f.addRow(self.device_list)
        return g

    def _group_display(self):
        g = QGroupBox("표시")
        f = QFormLayout(g)
        self.window_slider = QSlider(Qt.Orientation.Horizontal)
        self.window_slider.setRange(0, len(WINDOW_STEPS) - 1)
        self.window_slider.setValue(min(range(len(WINDOW_STEPS)), key=lambda i: abs(WINDOW_STEPS[i] - self.cfg.window_s)))
        self.window_label = QLabel()
        self.window_slider.valueChanged.connect(self._window_changed)
        row = QHBoxLayout()
        row.addWidget(self.window_slider, 1)
        row.addWidget(self.window_label)
        f.addRow("누적 시간", row)
        self.color_box = QComboBox()
        for key, label in COLOR_LABELS:
            self.color_box.addItem(label, key)
        self.color_box.setCurrentIndex([k for k, _ in COLOR_LABELS].index(self.cfg.color_mode)
                                       if self.cfg.color_mode in dict(COLOR_LABELS) else 0)
        self.color_box.currentIndexChanged.connect(self._display_changed)
        f.addRow("색상 기준", self.color_box)
        self.size_spin = QDoubleSpinBox()
        self.size_spin.setRange(1.0, 8.0)
        self.size_spin.setSingleStep(0.5)
        self.size_spin.setValue(self.cfg.point_size)
        self.size_spin.valueChanged.connect(self._display_changed)
        f.addRow("점 크기", self.size_spin)
        self.grid_z_spin = QDoubleSpinBox()
        self.grid_z_spin.setRange(-5.0, 5.0)
        self.grid_z_spin.setSingleStep(0.1)
        self.grid_z_spin.setSuffix(" m")
        self.grid_z_spin.valueChanged.connect(lambda v: self.view.set_ground(v))
        f.addRow("격자 높이", self.grid_z_spin)
        self.hide_tag_check = QCheckBox("잡음 태그 점 숨기기")
        self.hide_tag_check.setChecked(self.cfg.hide_tagged)
        self.hide_tag_check.toggled.connect(self._display_changed)
        self.grid_check = QCheckBox("격자 표시")
        self.grid_check.setChecked(True)
        self.grid_check.toggled.connect(self._display_changed)
        f.addRow(self.hide_tag_check)
        f.addRow(self.grid_check)
        row2 = QHBoxLayout()
        self.pause_btn = QPushButton("화면 멈춤")
        self.pause_btn.setCheckable(True)
        self.pause_btn.toggled.connect(self._toggle_pause)
        clear_btn = QPushButton("지우기")
        clear_btn.clicked.connect(self._clear)
        reset_btn = QPushButton("시점 초기화")
        reset_btn.clicked.connect(self.view.reset_view)
        row2.addWidget(self.pause_btn)
        row2.addWidget(clear_btn)
        row2.addWidget(reset_btn)
        f.addRow(row2)
        self._window_changed(self.window_slider.value())
        return g

    def _group_status(self):
        g = QGroupBox("장치 상태")
        f = QFormLayout(g)
        self.st = {}
        for key, label in [("sn", "시리얼"), ("model", "기종·펌웨어"), ("ip", "라이다 IP"), ("dest", "점군 전송 대상"),
                           ("state", "동작 상태"), ("temp", "내부 온도"), ("rate", "수신"), ("lost", "손실 패킷"),
                           ("acc", "가속도 (g)"), ("gyro", "각속도 (rad/s)")]:
            lab = QLabel("-")
            lab.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
            lab.setWordWrap(True)
            self.st[key] = lab
            f.addRow(label, lab)
        return g

    def _group_record(self):
        g = QGroupBox("녹화")
        v = QVBoxLayout(g)
        self.record_btn = QPushButton("녹화 시작")
        self.record_btn.clicked.connect(self._toggle_record)
        self.record_label = QLabel("LVX2 형식으로 저장합니다")
        self.record_label.setWordWrap(True)
        v.addWidget(self.record_btn)
        v.addWidget(self.record_label)
        return g

    def _group_playback(self):
        g = QGroupBox("재생")
        v = QVBoxLayout(g)
        open_btn = QPushButton("LVX2 파일 열기…")
        open_btn.clicked.connect(self._open_file_dialog)
        v.addWidget(open_btn)
        row = QHBoxLayout()
        self.play_btn = QPushButton("일시정지")
        self.play_btn.clicked.connect(self._toggle_play)
        self.speed_box = QComboBox()
        for s in (0.5, 1.0, 2.0):
            self.speed_box.addItem(f"{s:g}배", s)
        self.speed_box.setCurrentIndex(1)
        self.speed_box.currentIndexChanged.connect(self._speed_changed)
        self.loop_check = QCheckBox("반복")
        self.loop_check.setChecked(True)
        self.loop_check.toggled.connect(self._loop_changed)
        row.addWidget(self.play_btn)
        row.addWidget(self.speed_box)
        row.addWidget(self.loop_check)
        v.addLayout(row)
        self.seek_slider = QSlider(Qt.Orientation.Horizontal)
        self.seek_slider.sliderReleased.connect(self._seek)
        self.seek_label = QLabel("-")
        v.addWidget(self.seek_slider)
        v.addWidget(self.seek_label)
        self.playback_widgets = [self.play_btn, self.speed_box, self.loop_check, self.seek_slider]
        for w in self.playback_widgets:
            w.setEnabled(False)
        return g

    def _build_menus(self):
        m = self.menuBar().addMenu("파일")
        self._action(m, "LVX2 열기…", self._open_file_dialog, QKeySequence.StandardKey.Open)
        self._action(m, "현재 점군 내보내기 (PCD/PLY)…", self._export)
        self._action(m, "화면 저장 (PNG)…", self._save_screenshot)
        m.addSeparator()
        self._action(m, "종료", self.close, QKeySequence.StandardKey.Quit)
        d = self.menuBar().addMenu("장치")
        self._action(d, "측정 시작", lambda: self._set_work_mode(P.WORK_MODE_SAMPLING))
        self._action(d, "대기 (측정 중지)", lambda: self._set_work_mode(P.WORK_MODE_IDLE))
        d.addSeparator()
        self._action(d, "IP 설정…", self._ip_dialog)
        self._action(d, "재부팅…", self._reboot)
        vm = self.menuBar().addMenu("보기")
        self._action(vm, "시점 초기화", self.view.reset_view, "R")

    def _action(self, menu, text, slot, shortcut=None):
        a = QAction(text, self)
        a.triggered.connect(slot)
        if shortcut:
            a.setShortcut(shortcut)
        menu.addAction(a)
        return a

    # ================================================================ background work
    def run_bg(self, fn, on_done, *args):
        """Run blocking device I/O off the GUI thread; on_done(result, error) runs on the GUI thread."""
        self._busy += 1

        def work():
            try:
                res, err = fn(*args), None
            except Exception as e:
                res, err = None, e
            self._bridge.done.emit(on_done, res, err)
        threading.Thread(target=work, daemon=True).start()

    def _on_bg_done(self, cb, res, err):
        self._busy -= 1
        cb(res, err)

    def message(self, text: str, ms: int = 8000):
        self.statusBar().showMessage(text, ms)

    # ================================================================ connection
    def _toggle_connect(self):
        if self.source is not None:
            self.disconnect_source()
            return
        mode = self.mode_box.currentData()
        if mode == "file":
            self._open_file_dialog()
        elif mode == "sim":
            self.connect_sim()
        else:
            self.connect_live()

    def _apply_ip_fields(self):
        self.cfg.lidar_ip = self.lidar_ip_edit.text().strip()
        self.cfg.host_ip = self.host_ip_edit.text().strip()

    def connect_live(self):
        self._apply_ip_fields()
        self.disconnect_source()
        try:
            src = LiveSource(self.cfg.host_ip, self.cfg.lidar_ip, push_bind_ip="")
        except SourceError as e:
            self._error("연결 실패", str(e))
            return
        try:
            self.control = ControlClient(self.cfg.lidar_ip, host_ip=self.cfg.host_ip)
        except OSError as e:
            self.control = None
            self.message(f"제어 채널을 열 수 없습니다: {e}")
        self._start_source(src, "live", f"라이다 {self.cfg.lidar_ip} 수신 대기 중")
        self._query_status()

    def connect_sim(self):
        self.disconnect_source()
        if self.sim is None:
            try:
                self.sim = FakeLidar().start()
            except OSError as e:
                self._error("가상 라이다 시작 실패", str(e))
                return
        try:
            src = LiveSource("127.0.0.1", "127.0.0.1", push_bind_ip="127.0.0.1")
        except SourceError as e:
            self._error("연결 실패", str(e))
            return
        self.control = ControlClient("127.0.0.1", host_ip="127.0.0.1")
        self._start_source(src, "sim", "가상 라이다 연결됨 (127.0.0.1)")
        self.mode_box.setCurrentIndex(1)
        self._query_status()

    def open_file(self, path: str):
        self.disconnect_source()
        try:
            src = FileSource(path, speed=self.speed_box.currentData(), loop=self.loop_check.isChecked())
        except Exception as e:
            self._error("파일을 열 수 없습니다", str(e))
            return
        self.cfg.last_open_dir = os.path.dirname(path)
        self.status = src.status
        self.seek_slider.setRange(0, src.frame_count - 1)
        self._start_source(src, "file", f"{os.path.basename(path)}: {src.frame_count} 프레임, {src.reader.duration_s:.1f}초")
        self.mode_box.setCurrentIndex(2)
        for w in self.playback_widgets:
            w.setEnabled(True)
        self.play_btn.setText("일시정지")

    def _start_source(self, src: Source, mode: str, msg: str):
        self.ring.clear()
        self.source = src.start()
        self.mode = mode
        self.status = getattr(src, "status", DeviceStatus())
        self.connect_btn.setText("끊기")
        self.record_btn.setEnabled(mode in ("live", "sim"))
        self.message(msg)

    def disconnect_source(self):
        if self.recorder:
            self._stop_record()
        if self.source is not None:
            self.source.stop()
            self.source = None
        if self.control is not None:
            self.control.close()
            self.control = None
        for w in self.playback_widgets:
            w.setEnabled(False)
        self.connect_btn.setText("연결")

    def _discover(self):
        self.discover_btn.setEnabled(False)
        self.device_list.clear()
        if self.mode_box.currentData() == "sim":
            if self.sim is None:
                self.sim = FakeLidar().start()
            job = lambda: discover(1.0, interfaces=["127.0.0.1"], targets=[("127.0.0.1", P.DISCOVERY_PORT)])
        else:
            job = lambda: discover(1.5)
        self.run_bg(job, self._discover_done)

    def _discover_done(self, devices, err):
        self.discover_btn.setEnabled(True)
        if err:
            self.message(f"장치 찾기 실패: {err}")
            return
        if not devices:
            self.message("찾은 장치가 없습니다. 전원과 케이블, 방화벽을 확인하세요.")
        for d in devices:
            item = QListWidgetItem(f"{d.model}  {d.sn}  {d.ip}")
            item.setData(Qt.ItemDataRole.UserRole, d.ip)
            self.device_list.addItem(item)
        if devices:
            self.message(f"장치 {len(devices)}대를 찾았습니다. 목록에서 고르면 라이다 IP가 채워집니다.")

    def _pick_device(self, item):
        self.lidar_ip_edit.setText(item.data(Qt.ItemDataRole.UserRole))

    # ================================================================ device control
    def _require_control(self) -> ControlClient | None:
        if self.control is None:
            self.message("라이다(또는 가상 라이다)에 연결된 상태에서만 쓸 수 있습니다.")
        return self.control

    def _query_status(self):
        c = self.control
        if c is None:
            return
        self._last_status_query = time.monotonic()
        self.run_bg(c.status, self._status_done)

    def _status_done(self, st, err):
        if err:
            self.message(str(err))
            return
        self.status = st

    def _set_work_mode(self, mode):
        c = self._require_control()
        if c is None:
            return
        name = "측정 시작" if mode == P.WORK_MODE_SAMPLING else "대기"
        self.run_bg(c.set_work_mode, lambda _r, e: self.message(f"{name} 실패: {e}" if e else f"{name} 명령을 보냈습니다"), mode)

    def _ip_dialog(self):
        c = self._require_control()
        if c is None:
            return
        cur = self.status.lidar_ip or P.LidarIpCfg(self.cfg.lidar_ip, "255.255.255.0", "192.168.1.1")
        dlg = QDialog(self)
        dlg.setWindowTitle("라이다 IP 설정")
        f = QFormLayout(dlg)
        ip, mask, gw = QLineEdit(cur.ip), QLineEdit(cur.mask), QLineEdit(cur.gateway)
        host_check = QCheckBox("점군 전송 대상(PC IP)도 바꾸기")
        host = QLineEdit(self.status.point_host.ip if self.status.point_host else self.cfg.host_ip)
        host.setEnabled(False)
        host_check.toggled.connect(host.setEnabled)
        f.addRow("라이다 IP", ip)
        f.addRow("서브넷 마스크", mask)
        f.addRow("게이트웨이", gw)
        f.addRow(host_check)
        f.addRow("전송 대상 PC IP", host)
        f.addRow(QLabel("저장 후 라이다를 재부팅합니다."))
        bb = QDialogButtonBox(QDialogButtonBox.StandardButton.Ok | QDialogButtonBox.StandardButton.Cancel)
        bb.accepted.connect(dlg.accept)
        bb.rejected.connect(dlg.reject)
        f.addRow(bb)
        if dlg.exec() != QDialog.DialogCode.Accepted:
            return
        try:
            new = P.LidarIpCfg(*(P.ip_str(P.ip_bytes(w.text().strip())) for w in (ip, mask, gw)))
            new_host = P.ip_str(P.ip_bytes(host.text().strip())) if host_check.isChecked() else None
        except OSError:
            self._error("IP 형식 오류", "IP 주소 형식이 올바르지 않습니다.")
            return
        lines = [f"라이다 IP: {cur.ip} → {new.ip}", f"서브넷 마스크: {cur.mask} → {new.mask}",
                 f"게이트웨이: {cur.gateway} → {new.gateway}"]
        if new_host:
            old_host = self.status.point_host.ip if self.status.point_host else "?"
            lines.append(f"점군 전송 대상: {old_host} → {new_host}")
        ok = QMessageBox.question(
            self, "IP 변경 확인",
            "\n".join(lines) + "\n\n라이다에 저장하고 재부팅합니다. 값이 틀리면 연결이 끊길 수 있습니다. 계속할까요?")
        if ok != QMessageBox.StandardButton.Yes:
            return

        def job():
            c.set_lidar_ip(new)
            if new_host:
                c.set_host_ip(new_host)
            c.reboot()

        def done(_r, e):
            if e:
                self._error("IP 변경 실패", str(e))
                return
            self.lidar_ip_edit.setText(new.ip)
            if new_host:
                self.host_ip_edit.setText(new_host)
            self._apply_ip_fields()
            self._save_config()
            self.message(f"IP를 {new.ip}로 바꾸고 재부팅했습니다. 부팅 후 다시 연결하세요.", 15000)
        self.run_bg(job, done)

    def _reboot(self):
        c = self._require_control()
        if c is None:
            return
        if QMessageBox.question(self, "재부팅 확인", "라이다를 재부팅할까요? 수십 초 동안 데이터가 끊깁니다.") \
                != QMessageBox.StandardButton.Yes:
            return
        self.run_bg(c.reboot, lambda _r, e: self.message(f"재부팅 실패: {e}" if e else "재부팅 명령을 보냈습니다"))

    # ================================================================ display controls
    def _window_changed(self, i):
        w = WINDOW_STEPS[i]
        self.view.window_s = w
        self.cfg.window_s = w
        self.window_label.setText(f"{w:g}초")
        self.view.update()

    def _display_changed(self, *_):
        self.view.color_mode = self.color_box.currentData()
        self.view.point_size = self.size_spin.value()
        self.view.hide_tagged = self.hide_tag_check.isChecked()
        self.view.grid_visible = self.grid_check.isChecked()
        self.cfg.color_mode = self.view.color_mode
        self.cfg.point_size = self.view.point_size
        self.cfg.hide_tagged = self.view.hide_tagged
        self.view.update()

    def _toggle_pause(self, on):
        self.paused = on
        self.pause_btn.setText("다시 표시" if on else "화면 멈춤")

    def _clear(self):
        self.ring.clear()
        self.view.update()

    # ================================================================ recording
    def _toggle_record(self):
        if self.recorder:
            self._stop_record()
        else:
            self._start_record()

    def _start_record(self):
        src = self.source
        if not isinstance(src, LiveSource):
            self.message("라이다나 가상 라이다에 연결된 상태에서만 녹화할 수 있습니다.")
            return
        folder = self.cfg.record_dir or os.path.join(VIEWER_DIR, "recordings")
        os.makedirs(folder, exist_ok=True)
        path = os.path.join(folder, _dt.datetime.now().strftime("%Y%m%d_%H%M%S") + ".lvx2")
        dev = Lvx2Device(self.status.sn or "unknown", src.recorder_lidar_id, device_type=9)
        try:
            self.recorder = Lvx2Writer(path, [dev])
        except OSError as e:
            self._error("녹화 실패", str(e))
            return
        src.recorder = self.recorder
        self.record_started = time.monotonic()
        self.record_btn.setText("녹화 중지")

    def _stop_record(self):
        rec, self.recorder = self.recorder, None
        if isinstance(self.source, LiveSource):
            self.source.recorder = None
        if rec is None:
            return
        try:
            rec.close()
        except Exception as e:
            self._error("녹화 저장 실패", str(e))
        self.record_btn.setText("녹화 시작")
        secs = time.monotonic() - self.record_started
        self.record_label.setText(f"저장함: {rec.path}\n{secs:.1f}초, {rec.frames_written} 프레임, "
                                  f"{rec.bytes_written / 1e6:.1f} MB")
        self.last_recording = rec.path

    # ================================================================ playback
    def _open_file_dialog(self):
        start = self.cfg.last_open_dir or os.path.join(VIEWER_DIR, "recordings")
        path, _ = QFileDialog.getOpenFileName(self, "LVX2 파일 열기", start, "LVX2 (*.lvx2);;모든 파일 (*)")
        if path:
            self.open_file(path)

    def _toggle_play(self):
        if isinstance(self.source, FileSource):
            self.source.paused = not self.source.paused
            if self.source.finished:
                self.source.seek(0)
                self.source.paused = False
            self.play_btn.setText("재생" if self.source.paused else "일시정지")

    def _speed_changed(self):
        if isinstance(self.source, FileSource):
            self.source.speed = self.speed_box.currentData()

    def _loop_changed(self, on):
        if isinstance(self.source, FileSource):
            self.source.loop = on

    def _seek(self):
        if isinstance(self.source, FileSource):
            self.source.seek(self.seek_slider.value())

    # ================================================================ export / screenshot
    def _export(self):
        snap = self.ring.snapshot(self.view.window_s, self.view.hide_tagged)
        if len(snap.xyz) == 0:
            self.message("내보낼 점이 없습니다.")
            return
        default = os.path.join(self.cfg.last_open_dir or VIEWER_DIR,
                               _dt.datetime.now().strftime("cloud_%Y%m%d_%H%M%S.pcd"))
        path, _ = QFileDialog.getSaveFileName(self, "점군 내보내기", default, "PCD (*.pcd);;PLY (*.ply)")
        if not path:
            return
        n = export_points(path, snap.xyz, snap.refl)
        self.message(f"{n:,}개 점을 {path}에 저장했습니다.")

    def save_screenshot(self, path: str) -> bool:
        img = self.view.grabFramebuffer()
        return img.save(path)

    def _save_screenshot(self):
        default = os.path.join(VIEWER_DIR, _dt.datetime.now().strftime("view_%Y%m%d_%H%M%S.png"))
        path, _ = QFileDialog.getSaveFileName(self, "화면 저장", default, "PNG (*.png)")
        if path and self.save_screenshot(path):
            self.message(f"{path}에 저장했습니다.")

    # ================================================================ per-frame update
    def _tick(self):
        if self.view.gl_error:
            err, self.view.gl_error = self.view.gl_error, None
            self._error("화면 오류", err)
        src = self.source
        if src is not None:
            u = src.poll()
            if not self.paused:
                for b in u.batches:
                    self.view.mark_dirty(self.ring.append(b))
            if u.imu is not None:
                self.last_imu = u.imu
            if u.status is not None:
                self.status.update(u.status)
            for e in u.errors:
                self.message(f"수신 오류: {e}")
            if self.mode in ("live", "sim") and self.control and time.monotonic() - self._last_status_query > 10 \
                    and not self._busy:
                self._query_status()  # the lidar only pushes state by broadcast; also poll now and then
        self.view.update()
        now = time.monotonic()
        if now - self._last_panel_update > 0.25:
            self._last_panel_update = now
            self._update_panel()

    def _update_panel(self):
        st, src = self.status, self.source
        self.st["sn"].setText(st.sn or "-")
        model = st.product.split(" ")[0].replace("DevType:", "") if st.product else "-"
        self.st["model"].setText(f"{model} · {st.firmware}" if st.firmware else model)
        if st.lidar_ip:
            self.st["ip"].setText(f"{st.lidar_ip.ip} / {st.lidar_ip.mask}")
        dest = st.point_host.ip if st.point_host else None
        if dest:
            mismatch = self.mode == "live" and dest != self.cfg.host_ip
            self.st["dest"].setText(f"{dest}:{st.point_host.host_port}" + ("  (PC IP와 다름!)" if mismatch else ""))
            self.st["dest"].setStyleSheet("color: #e0a030" if mismatch else "")
        self.st["state"].setText(st.work_state_text)
        self.st["temp"].setText(f"{st.core_temp_c:.1f} °C (단위 추정)" if st.core_temp_c is not None else "-")
        imu = self.last_imu
        if imu:
            a = imu.acc
            self.st["acc"].setText(f"{a[0]:+.3f} {a[1]:+.3f} {a[2]:+.3f}  |a|={math.sqrt(sum(x * x for x in a)):.3f}")
            self.st["gyro"].setText("{:+.4f} {:+.4f} {:+.4f}".format(*imu.gyro))
        if src is not None:
            s = src.stats
            self.st["rate"].setText(f"{s.pkt_rate:,.0f} 패킷/s · {s.pt_rate:,.0f} 점/s")
            self.st["lost"].setText(f"{s.lost:,}" + (f" (깨진 패킷 {s.bad_packets})" if s.bad_packets else ""))
            if self.mode in ("live", "sim") and time.monotonic() - max(s.last_point_time, 0) > 2.0:
                hint = ""
                if dest and dest != self.cfg.host_ip:
                    hint = f" 라이다는 {dest}로 보내고 있고 PC IP 설정은 {self.cfg.host_ip}입니다."
                self.statusBar().showMessage("데이터 없음: 2초 넘게 점군이 들어오지 않았습니다." + hint, 1000)
            if isinstance(src, FileSource):
                if not self.seek_slider.isSliderDown():
                    self.seek_slider.setValue(src.position)
                fd = src.reader.frame_duration_ms / 1000
                self.seek_label.setText(f"{src.position * fd:6.1f} / {src.frame_count * fd:.1f}초")
        if self.recorder:
            secs = time.monotonic() - self.record_started
            self.record_label.setText(f"녹화 중 {secs:.0f}초 · {self.recorder.bytes_written / 1e6:.1f} MB")
        visible = self.ring.visible_count(self.view.window_s, self.view.hide_tagged)
        self.info_label.setText(f"화면 점 {visible:,} · {self.view.fps:.0f} fps")
        self.visible_points = visible

    # ================================================================ misc
    def _error(self, title: str, text: str):
        self.message(text, 15000)
        QMessageBox.warning(self, title, text)

    def _save_config(self):
        if self.config_path:
            try:
                self.cfg.save(self.config_path)
            except OSError:
                pass

    def closeEvent(self, e):
        self._apply_ip_fields()
        self.disconnect_source()
        if self.sim:
            self.sim.stop()
            self.sim = None
        self._save_config()
        super().closeEvent(e)

    def stats_json(self) -> str:
        s = self.source.stats if self.source else None
        return json.dumps({
            "mode": self.mode,
            "fps": round(self.view.fps, 1),
            "visible_points": int(getattr(self, "visible_points", 0)),
            "ring_total": self.ring.total,
            "pkt_rate": round(s.pkt_rate, 1) if s else 0,
            "pt_rate": round(s.pt_rate, 1) if s else 0,
            "packets": s.packets if s else 0,
            "lost": s.lost if s else 0,
            "bad": s.bad_packets if s else 0,
            "status": {"sn": self.status.sn, "fw": self.status.firmware, "state": self.status.work_state_text,
                       "dest": self.status.point_host.ip if self.status.point_host else None,
                       "temp": self.status.core_temp_c},
            "imu_acc": list(self.last_imu.acc) if self.last_imu else None,
            "gl_upload_mb": round(self.view.upload_bytes / 1e6, 1),
        }, ensure_ascii=False)
