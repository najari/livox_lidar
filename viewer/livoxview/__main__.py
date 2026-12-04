"""python -m livoxview [--sim | --file X.lvx2] [--config PATH]

Test hooks (used by the automated checks):
  --after SEC --screenshot PNG   save the 3D view after SEC seconds, print stats as JSON, exit
  --window SEC                   accumulation window at start
  --bench                        time each frame on the GPU (adds glFinish)
  --record SEC                   record SEC seconds to LVX2 right after connecting (live/sim)
"""
from __future__ import annotations

import argparse
import os
import sys


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="livoxview", description="Livox Mid-360 뷰어")
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--sim", action="store_true", help="가상 라이다로 시작")
    g.add_argument("--file", help="LVX2 파일을 열어 재생")
    g.add_argument("--live", action="store_true", help="실제 라이다에 바로 연결")
    ap.add_argument("--config", help="설정 파일 경로 (기본: viewer/config.json)")
    ap.add_argument("--window", type=float)
    ap.add_argument("--color", choices=["reflectivity", "distance", "height", "single"])
    ap.add_argument("--after", type=float)
    ap.add_argument("--screenshot")
    ap.add_argument("--bench", action="store_true")
    ap.add_argument("--record", type=float)
    args = ap.parse_args(argv)

    from PySide6.QtCore import QTimer
    from PySide6.QtGui import QSurfaceFormat
    from PySide6.QtWidgets import QApplication

    from .config import DEFAULT_PATH, Config
    from .gui.main_window import WINDOW_STEPS, MainWindow

    fmt = QSurfaceFormat()
    fmt.setVersion(3, 3)
    fmt.setProfile(QSurfaceFormat.OpenGLContextProfile.CoreProfile)
    fmt.setDepthBufferSize(24)
    QSurfaceFormat.setDefaultFormat(fmt)

    app = QApplication(sys.argv[:1])
    app.setApplicationName("Livox Mid-360 뷰어")
    cfg_path = args.config or DEFAULT_PATH
    cfg = Config.load(cfg_path)
    if args.window:
        cfg.window_s = args.window
    if args.color:
        cfg.color_mode = args.color
    win = MainWindow(cfg, config_path=None if args.after else cfg_path)  # test runs never overwrite settings
    if args.window:
        win.window_slider.setValue(min(range(len(WINDOW_STEPS)), key=lambda i: abs(WINDOW_STEPS[i] - args.window)))
    if args.color:
        win.color_box.setCurrentIndex(["reflectivity", "distance", "height", "single"].index(args.color))
    win.view.bench = args.bench
    win.show()

    if args.sim:
        win.connect_sim()
    elif args.file:
        win.open_file(os.path.abspath(args.file))
    elif args.live:
        win.connect_live()

    if args.record:
        QTimer.singleShot(300, win._start_record)
        QTimer.singleShot(int((0.3 + args.record) * 1000), win._stop_record)

    if args.after:
        def finish():
            if args.screenshot:
                win.save_screenshot(args.screenshot)
            win._update_panel()
            import json
            out = json.loads(win.stats_json())
            if win.view.paint_ms:
                ms = sorted(win.view.paint_ms[len(win.view.paint_ms) // 2:])  # second half: steady state
                out["paint_ms_median"] = round(ms[len(ms) // 2], 2)
                out["paint_ms_p95"] = round(ms[int(len(ms) * 0.95)], 2)
            out["recording"] = getattr(win, "last_recording", None)
            print(json.dumps(out, ensure_ascii=False), flush=True)
            win.close()
            app.quit()
        QTimer.singleShot(int(args.after * 1000), finish)
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
