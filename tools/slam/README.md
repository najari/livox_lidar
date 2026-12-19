# tools/slam — 뷰어 녹화로 FAST-LIO 돌리기 (WSL2 + ROS 2 Humble)

뷰어가 녹화한 MCAP 파일(`/livox/lidar` + `/livox/imu`)을 WSL2의 ROS 2 Humble에서
[FAST-LIO](https://github.com/hku-mars/FAST_LIO)(ROS2 브랜치)로 재생해 주행 경로와 지도를 얻는 스크립트입니다.

| 파일 | 하는 일 | 실행 권한 |
|---|---|---|
| `install_ros2_humble.sh` | ROS 2 Humble ros-base, MCAP 저장소 플러그인, pcl_ros, ros-dev-tools 설치 | root |
| `build_slam.sh` | `~/livox_ws`에 Livox-SDK2(→ /usr/local), livox_ros_driver2, FAST_LIO를 받아 빌드 | root (빌드는 사용자 `nvidia`로) |
| `run_fastlio.sh BAG.mcap [sim]` | FAST-LIO 실행 → bag 재생 → 경로 기록 → 지도 저장. 가상 라이다 녹화에는 `sim`을 붙임 | 일반 사용자 |
| `odom_log.py OUT.csv [idle_s]` | `/Odometry`를 받아 CSV로 저장하고 총 회전각·위치 드리프트를 출력 | (run_fastlio.sh가 호출) |

## 전제

- Ubuntu 22.04 WSL2 배포판. 스크립트는 사용자 이름 `nvidia`, 작업 공간 `/home/nvidia/livox_ws`를 가정합니다
  (`build_slam.sh` 맨 위의 `U=`를 바꾸면 다른 사용자도 됩니다).
- **네트워크**: PC의 라이다용 유선 랜(192.168.1.5)에는 인터넷이 없어서, WSL 기본 NAT 모드에서는 apt·git이 시간 초과로 실패했습니다.
  `%UserProfile%\.wslconfig`의 `[wsl2]`에 `networkingMode=mirrored`를 넣고 `wsl --shutdown` 후 다시 시작하면 해결됩니다.
- **DDS**: 이 WSL에서는 기본 FastDDS로는 프로세스끼리 서로를 찾지 못했습니다. CycloneDDS를 씁니다.
  ```bash
  sudo apt install -y ros-humble-rmw-cyclonedds-cpp
  echo 'source /opt/ros/humble/setup.bash'              >> ~/.bashrc
  echo 'export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp'   >> ~/.bashrc
  ```
- livox_ros_driver2 빌드에 `libapr1-dev libaprutil1-dev`가 필요할 수 있습니다(rosdep이 못 잡는 경우).

## 1. 설치와 빌드 (한 번만)

Windows 쪽 저장소를 WSL에서 `/mnt/c/...` 경로로 그대로 씁니다.

```bash
cd /mnt/c/Users/<사용자>/claude/livox-lidar/tools/slam
sudo bash install_ros2_humble.sh
sudo bash build_slam.sh
```

`build_slam.sh` 참고 사항:
- livox_ros_driver2는 ROS 1/2 파일을 함께 두고 있어서, `package_ROS2.xml`→`package.xml`, `launch_ROS2/`→`launch/`로 복사한 뒤 빌드합니다.
- 현재 드라이버는 `-DDISTRO_ROS=humble`을 씁니다(예전 문서의 `HUMBLE_ROS`가 아님).
- `colcon build --paths src/*`로 Livox-SDK2 폴더가 패키지로 잡히지 않게 합니다.
- `rosdep install`은 root로 돌므로 `rosdep update`도 root로 해 둡니다.

## 2. 녹화 (Windows 뷰어)

FAST-LIO는 점 형식으로 `livox_ros_driver2/msg/CustomMsg`를 받으므로 **MCAP + custom**으로 녹화합니다.
GUI에서는 녹화 형식을 MCAP, "MCAP 점 형식"을 CustomMsg로 고르면 되고, 명령줄로는:

```powershell
cd livox-viewer
# 실제 라이다 20초 녹화
cargo run --release -- --live --record-format mcap --mcap-points custom --record 20
# 가상 라이다로 시험: 원 경로(반지름 1.2 m, 0.5 m/s) 32초, 35초 뒤 뷰어 종료
cargo run --release -- --sim --sim-move circle,1.2,0.5 --record-format mcap --mcap-points custom --record 32 --after 35
```

녹화 파일은 `livox-viewer/recordings/<날짜_시각>.mcap`에 생깁니다(설정의 녹화 폴더를 바꿨다면 그곳).
이미 있는 LVX2 파일은 `--convert IN.lvx2 OUT.mcap --mcap-points custom`으로 바꿀 수 있습니다(LVX2에는 IMU가 없어 `/livox/imu`가 빠짐).

## 3. 실행

```bash
bash run_fastlio.sh /mnt/c/Users/<사용자>/claude/livox-lidar/livox-viewer/recordings/<파일>.mcap        # 실제 라이다
bash run_fastlio.sh /mnt/c/Users/<사용자>/claude/livox-lidar/livox-viewer/recordings/<파일>.mcap sim    # 가상 라이다
```

**`sim`을 붙이는 이유**: FAST-LIO의 `mid360.yaml`은 IMU–라이다 위치 차이(extrinsic)를 달리면서 추정합니다(`extrinsic_est_en: true`).
가만히 있거나 천천히 움직이면 이 값을 알아낼 수 없어서, 라이다 위치는 맞는데 FAST-LIO가 내보내는 IMU 위치가 떠돕니다.
가상 라이다를 15초 세워 둔 시험에서 이 때문에 0.2 m가 움직였습니다. 가상 라이다는 IMU가 라이다 원점에 있으므로,
`sim`은 설치된 `mid360.yaml`을 복사해 `extrinsic_T`를 0으로, 추정을 끔으로 바꾼 설정(`/tmp/fastlio_cfg/mid360_sim.yaml`)으로 띄웁니다.
실제 라이다는 원래 설정 그대로 씁니다.

- FAST-LIO의 `mid360.yaml` 설정(토픽 `/livox/lidar`, `/livox/imu`)으로 띄우고 rviz는 끕니다.
- 재생이 끝나 `/Odometry`가 6초 동안 오지 않으면 기록을 멈추고 `/map_save` 서비스를 불러 지도를 저장합니다.
- 결과(이 폴더에 생기며 git에서는 제외됨):
  - `fastlio_odom.csv` — 시각, x, y, z, yaw(rad)
  - `fastlio_map.pcd` — FAST-LIO 지도
- FAST-LIO 로그는 `/tmp/fastlio.log`에 남습니다.

## 4. 정답 경로와 비교 (가상 라이다)

가상 라이다의 움직임은 시각만으로 정해지므로, FAST-LIO 경로(`fastlio_odom.csv`)를 정답과 바로 비교할 수 있습니다.

```powershell
cd livox-viewer
cargo run --release --example sim_truth -- ..\tools\slam\fastlio_odom.csv --move circle,1.2,0.5 --ext 0,0,0
```

`--move`·`--rotate`는 녹화 때와 같게 줍니다. `--ext`는 FAST-LIO 설정의 `extrinsic_T`이며, `sim` 실행이면 `0,0,0`입니다(생략하면 `mid360.yaml` 값).

## 확인된 결과 (가상 라이다)

2026-12-19, `sim` 설정, 32초 녹화(처음 3초 정지 + 2초 가속):

| 경로 | 실제 거리 | FAST-LIO 거리 | 수평 오차 RMSE / 최대 | 높이 오차 | 방향 오차 RMSE |
|---|---|---|---|---|---|
| 원 `circle,1.2,0.5` (1.6바퀴) | 14.00 m | 14.03 m | 6 mm / 10 mm | −3.2 cm 일정 | 0.04° |
| 직선 `line,2,0.5` (±2 m 왕복) | 9.31 m | 9.36 m | 6 mm / 10 mm | −3.4 cm 일정 | 0.03° |
| 정지 15초 | 0 m | — | 7 mm / 8 mm | −3.2 cm 일정 | 0.08° |

- 높이 오차는 시작 1초 안에 생긴 뒤 더 커지지 않습니다(표준편차 4~7 mm). 원인은 아직 모릅니다.
- 같은 녹화를 `mid360.yaml` 그대로 돌리면 수평 오차가 0.1~0.2 m였고, 대부분 움직이기 전 정지 구간에서 생겼습니다(위 `sim` 설명).
- 천장을 막기 전에는 높이가 0.25 m까지 떠올랐습니다. 가상 방은 바닥이 시야(아래 7°)에 거의 안 들어오고 벽은 높이를 못 잡기 때문입니다. 그래서 이동 경로가 있으면 천장을 막습니다.

2026-12-18, 제자리 회전(초당 20°, 20초, 원래 설정): 총 회전 393.0°(실제 391.8°), 위치는 최대 0.162 m 흔들림.

실제 라이다를 들고 움직인 녹화로는 아직 시험하지 않았습니다.

## 문제 해결

- `ros2 topic echo`가 아무것도 출력하지 않을 때가 있었습니다(원인 미확인). rclpy 구독(`odom_log.py`)으로는 정상 수신됩니다.
- 스크립트가 `$'\r': command not found`로 실패하면 줄바꿈이 CRLF로 바뀐 것입니다.
  저장소의 `.gitattributes`가 `*.sh`, `*.py`를 LF로 고정하니 `git checkout -- tools/slam`으로 다시 받으세요.
