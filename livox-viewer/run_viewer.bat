@echo off
rem Livox Mid-360 viewer (Rust + egui). Builds the release binary on first run.
rem Options: --live (real lidar), --sim (simulated lidar), --file X.lvx2
cd /d "%~dp0"
if not exist "target\release\livox-viewer.exe" cargo build --release || exit /b 1
start "" "target\release\livox-viewer.exe" %*
