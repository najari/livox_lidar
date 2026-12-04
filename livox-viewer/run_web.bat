@echo off
rem Livox Mid-360 web viewer: starts the bridge (UDP -> WebSocket) and opens the browser.
rem Options: --sim (simulated lidar), --lan (let other PCs on the network watch), --port N
cd /d "%~dp0"
if not exist "web\dist\livox_web_bg.wasm" powershell -NoProfile -ExecutionPolicy Bypass -File web\build.ps1 || exit /b 1
if not exist "target\release\livox-web.exe" cargo build --release --bin livox-web || exit /b 1
start "Livox web bridge" "target\release\livox-web.exe" %*
