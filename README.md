# Livox Mid-360 viewer

Livox Mid-360 라이다용 자체 점군 뷰어입니다. 공식 Livox Viewer 2나 Livox-SDK2 없이, 공개된 통신 규격대로 UDP 패킷을 직접 해독합니다.

## 구성

| 경로 | 내용 |
| --- | --- |
| [`livox-viewer/`](livox-viewer/) | 데스크톱 뷰어 (Rust + egui). 실시간 표시, 장치 상태·설정(FOV, 설치 자세, 감지 모드, IMU, 진단), IMU 회전 보정, 바닥 분리, LVX2·MCAP(ROS 2 bag) 녹화, LVX2 재생, PCD/PLY 내보내기, 가상 라이다 |
| [`livox-viewer/web/`](livox-viewer/web/) | 웹 뷰어 (wasm, WebGL2)와 `livox-web` 브리지 (UDP → WebSocket) |
| [`viewer/`](viewer/) | 처음 만든 Python 시험판 (PySide6 + pyqtgraph). 참조용 |
| [`tools/`](tools/) | 장치 탐색·점검 스크립트, PC IP 설정 스크립트, [`tools/slam/`](tools/slam/) FAST-LIO(ROS 2, WSL2) 실행 스크립트 |
| [`docs/`](docs/) | [타당성 검토](docs/01-feasibility-review.md), [개발 지시서](docs/02-development-spec.md) |

## 네트워크

라이다 192.168.1.3, PC 192.168.1.5/24 (유선 어댑터에 고정 IP 추가). 기본값은 `livox-viewer/config.json`에 있습니다. `tools/setup_host_ip.ps1`을 관리자 권한으로 실행하면 IP를 추가하고 UDP 포트(56000–56501)를 엽니다. 어댑터는 자동으로 고르며(Wi-Fi·가상·테더링 제외), 여러 개면 `-InterfaceAlias "이더넷 2"`처럼 지정합니다.

Hyper-V/WSL이 켜진 PC에서는 WinNAT가 부팅 때 UDP 포트 묶음을 예약해 Livox 포트(56000, 56101, 56201, 56301, 56401)를 막을 수 있습니다(`WinError 10013`, 장치 상태가 안 나옴). `tools/reserve_livox_ports.ps1`을 관리자 권한으로 한 번 실행하면 이 포트들을 영구 예약해 둡니다. 확인: `netsh int ipv4 show excludedportrange protocol=udp`.

## 실행

```bat
rem 데스크톱 뷰어 (처음 실행 시 릴리스 빌드)
livox-viewer\run_viewer.bat [--live | --sim | --file X.lvx2]

rem 웹 뷰어: 브리지를 띄우고 http://127.0.0.1:8080/ 을 엽니다
livox-viewer\run_web.bat [--sim] [--lan] [--port N]
```

데스크톱 뷰어, 웹 브리지, Livox Viewer 2는 같은 UDP 포트를 쓰므로 한 번에 하나만 실행합니다.

데스크톱 뷰어의 추가 옵션입니다. 화면의 같은 항목은 `config.json`에 저장됩니다.

| 옵션 | 뜻 |
| --- | --- |
| `--deskew` | IMU 회전 보정을 켭니다. 자이로로 자세를 따라가며 점을 고정 좌표에 놓습니다. 위치 이동은 보정하지 않습니다. |
| `--record-format mcap` | 녹화를 MCAP(ROS 2 bag)으로 합니다. `/livox/lidar`(PointCloud2, 10 Hz)와 `/livox/imu`(Imu)가 들어갑니다. |
| `--convert IN.lvx2 OUT.mcap` | LVX2를 MCAP으로 바꾸고 끝냅니다. LVX2에는 IMU가 없어 점 토픽만 들어갑니다. |
| `--sim-pattern mid360.csv` | 가상 라이다가 Livox 스캔 패턴표([livox_laser_simulation](https://github.com/Livox-SDK/livox_laser_simulation) `scan_mode/mid360.csv`)를 따릅니다. 파일은 따로 받습니다. |
| `--sim-rotate 30` | 가상 라이다가 Z축으로 초당 30도 돕니다. 회전 보정 시험용입니다. |
| `--sim-move circle,1.2,0.5` | 가상 라이다가 3초 멈춰 있다가 2초에 걸쳐 속도를 올려, 반지름 1.2 m 원을 0.5 m/s로 돕니다(진행 방향을 바라봄). `line,2,0.5`는 x축을 따라 ±2 m 왕복(방향 고정)입니다. IMU 가속도·각속도도 그 움직임대로 나오고, 높이를 잡을 수 있게 천장이 막힙니다. SLAM 이동 시험용이며, 정답 경로와의 비교는 [`tools/slam`](tools/slam/)을 보세요. |
| `--ground dim` | 바닥 평면을 찾아 바닥 점을 회색으로(`dim`) 칠하거나 숨깁니다(`hide`). 끄려면 `off`입니다. |
| `--mcap-points custom` | MCAP의 `/livox/lidar`를 livox_ros_driver2 CustomMsg로 씁니다. FAST-LIO의 Mid-360 설정이 이 형식을 받습니다. 기본은 PointCloud2입니다. |

MCAP 파일 요약은 `cargo run --example mcap_info -- FILE.mcap`, LVX2의 높이 분포와 바닥 평면은 `cargo run --example z_hist -- FILE.lvx2`로 봅니다.

## 빌드와 테스트

```bat
cd livox-viewer
cargo build --release
cargo test --release --workspace
powershell -File web\build.ps1   rem wasm → web\dist (wasm32-unknown-unknown, wasm-bindgen CLI 필요)
```

## 저장소에 없는 것

- Livox Viewer 2 설치 파일, 공식 샘플 `.lvx2` (200 MB 이상): [Mid-360 다운로드 페이지](https://www.livoxtech.com/mid-360/downloads)에서 받아 `download/`, `samples/`에 둡니다. 웹 브리지는 `samples/`의 파일을 목록에 보여 줍니다.
- 녹화 파일(`*.lvx2`, `*.mcap`)과 빌드 결과물(`target/`, `web/dist/`).

## 라이선스

웹 뷰어에 포함된 Noto Sans KR 서브셋은 SIL Open Font License 1.1을 따릅니다 (`livox-viewer/web/assets/NotoSansKR-OFL.txt`).
