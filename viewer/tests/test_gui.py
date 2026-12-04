"""Opens the real window (needs a desktop OpenGL 3.3 context) against the fake lidar."""
import os
import time

import numpy as np
import pytest

pytest.importorskip("PySide6")

from PySide6.QtCore import QCoreApplication  # noqa: E402
from PySide6.QtGui import QSurfaceFormat  # noqa: E402
from PySide6.QtWidgets import QApplication  # noqa: E402

from livoxview.config import Config  # noqa: E402
from livoxview.gui.main_window import MainWindow  # noqa: E402


@pytest.fixture(scope="module")
def app():
    fmt = QSurfaceFormat()
    fmt.setVersion(3, 3)
    fmt.setProfile(QSurfaceFormat.OpenGLContextProfile.CoreProfile)
    fmt.setDepthBufferSize(24)
    QSurfaceFormat.setDefaultFormat(fmt)
    a = QApplication.instance() or QApplication([])
    yield a


def pump(seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        QCoreApplication.processEvents()
        time.sleep(0.005)


def test_window_shows_sim_points_and_records(app, tmp_path):
    cfg = Config(record_dir=str(tmp_path), window_s=2.0)
    win = MainWindow(cfg, config_path=None)
    win.show()
    try:
        win.connect_sim()
        pump(2.5)
        assert win.view.gl_error is None
        assert win.ring.total > 200_000
        win._update_panel()
        assert win.visible_points > 100_000
        assert win.status.sn == "SIM360000000001"
        assert win.last_imu is not None

        shot = tmp_path / "shot.png"
        assert win.save_screenshot(str(shot))
        img = win.view.grabFramebuffer()
        arr = np.frombuffer(img.constBits(), np.uint8, img.sizeInBytes()).reshape(img.height(), -1)
        background = np.array([18, 19, 22])  # clear colour, rgb ~ (0.07, 0.075, 0.085)
        rgb = arr[:, : img.width() * 4].reshape(img.height(), img.width(), 4)[..., :3]
        lit = np.abs(rgb.astype(int) - background).sum(-1) > 60
        assert lit.mean() > 0.05, f"only {lit.mean():.3f} of the frame shows points"

        win._start_record()
        pump(1.2)
        win._stop_record()
        assert os.path.exists(win.last_recording) and os.path.getsize(win.last_recording) > 1_000_000

        win.open_file(win.last_recording)
        pump(0.8)
        assert win.mode == "file" and win.ring.total > 10_000
    finally:
        win.close()
