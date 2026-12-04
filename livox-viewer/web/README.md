# Livox Mid-360 web viewer (wasm)

The desktop viewer's point ring, renderer (WebGL2), LVX2 reader and simulated scene,
compiled to WebAssembly. A browser cannot receive UDP, so `livox-web.exe` (src/bin/livox-web.rs)
receives the lidar packets, forwards them unchanged over a WebSocket and serves this page.

Run: `run_web.bat` (opens http://127.0.0.1:8080/). Options: `--sim`, `--lan`, `--port N`.
It uses the same UDP ports as the desktop viewer and Livox Viewer 2: run one at a time.

Page URL options: `?mode=live|sim|file&file=NAME&window=SEC&color=reflectivity|distance|height|single`.
Without a bridge (e.g. the page hosted as static files) it starts the in-browser simulator,
and LVX2 files can still be opened or dropped onto the page.

Build: `powershell -File web\build.ps1` -> web/dist. Needs
`rustup target add wasm32-unknown-unknown` and wasm-bindgen CLI of the same version as the
`wasm-bindgen` crate in Cargo.lock (0.2.130 now; prebuilt from the wasm-bindgen GitHub releases).

Font: Noto Sans KR (SIL OFL 1.1, assets/NotoSansKR-OFL.txt), subset to ASCII, common symbols
and the 2,350 KS X 1001 Hangul syllables (assets/NotoSansKR-subset.ttf).
