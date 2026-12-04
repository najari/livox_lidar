# Livox Mid-360 viewer

Livox Mid-360 라이다용 자체 점군 뷰어입니다. 공식 Livox Viewer 2나 Livox-SDK2 없이, 공개된 통신 규격대로 UDP 패킷을 직접 해독합니다.

## 구성

| 경로 | 내용 |
| --- | --- |
| [`livox-viewer/`](livox-viewer/) | 데스크톱 뷰어 (Rust + egui). 실시간 표시, 장치 상태·설정, LVX2 녹화·재생, PCD/PLY 내보내기, 가상 라이다 |
| [`livox-viewer/web/`](livox-viewer/web/) | 웹 뷰어 (wasm, WebGL2)와 `livox-web` 브리지 (UDP → WebSocket) |
| [`viewer/`](viewer/) | 처음 만든 Python 시험판 (PySide6 + pyqtgraph). 참조용 |
| [`tools/`](tools/) | 장치 탐색·점검 스크립트, PC IP 설정 스크립트 |
| [`docs/`](docs/) | [타당성 검토](docs/01-feasibility-review.md), [개발 지시서](docs/02-development-spec.md) |

## 네트워크

라이다 192.168.1.3, PC 192.168.1.5/24 (유선 어댑터에 고정 IP 추가). 기본값은 `livox-viewer/config.json`에 있습니다. `tools/setup_host_ip.ps1`을 관리자 권한으로 실행하면 IP를 추가하고 UDP 포트(56000–56501)를 엽니다.

## 실행

```bat
rem 데스크톱 뷰어 (처음 실행 시 릴리스 빌드)
livox-viewer\run_viewer.bat [--live | --sim | --file X.lvx2]

rem 웹 뷰어: 브리지를 띄우고 http://127.0.0.1:8080/ 을 엽니다
livox-viewer\run_web.bat [--sim] [--lan] [--port N]
```

데스크톱 뷰어, 웹 브리지, Livox Viewer 2는 같은 UDP 포트를 쓰므로 한 번에 하나만 실행합니다.

## 빌드와 테스트

```bat
cd livox-viewer
cargo build --release
cargo test --release --workspace
powershell -File web\build.ps1   rem wasm → web\dist (wasm32-unknown-unknown, wasm-bindgen CLI 필요)
```

## 저장소에 없는 것

- Livox Viewer 2 설치 파일, 공식 샘플 `.lvx2` (200 MB 이상): [Mid-360 다운로드 페이지](https://www.livoxtech.com/mid-360/downloads)에서 받아 `download/`, `samples/`에 둡니다. 웹 브리지는 `samples/`의 파일을 목록에 보여 줍니다.
- 녹화 파일(`*.lvx2`)과 빌드 결과물(`target/`, `web/dist/`).

## 라이선스

웹 뷰어에 포함된 Noto Sans KR 서브셋은 SIL Open Font License 1.1을 따릅니다 (`livox-viewer/web/assets/NotoSansKR-OFL.txt`).
