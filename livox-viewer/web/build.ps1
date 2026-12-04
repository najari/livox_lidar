# Build the browser viewer into web/dist (wasm + JS glue + index.html).
# Needs: rustup target add wasm32-unknown-unknown, and wasm-bindgen CLI matching the
# wasm-bindgen version in Cargo.lock (see web/README.md).
$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $PSScriptRoot
Push-Location $root
try {
    cargo build -p livox-web --target wasm32-unknown-unknown --release
    if ($LASTEXITCODE -ne 0) { throw "cargo build failed" }
    $dist = Join-Path $PSScriptRoot "dist"
    New-Item -ItemType Directory -Force $dist | Out-Null
    wasm-bindgen --target web --no-typescript --out-dir $dist "target\wasm32-unknown-unknown\release\livox_web.wasm"
    if ($LASTEXITCODE -ne 0) { throw "wasm-bindgen failed" }
    Copy-Item (Join-Path $PSScriptRoot "static\*") $dist -Force
    Copy-Item (Join-Path $PSScriptRoot "assets\NotoSansKR-OFL.txt") $dist -Force
    Get-ChildItem $dist | Format-Table Name, Length -AutoSize
} finally {
    Pop-Location
}
