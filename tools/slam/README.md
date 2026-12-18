# tools/slam — 뷰어 녹화로 FAST-LIO 돌리기 (WSL2 + ROS 2 Humble)

뷰어가 녹화한 MCAP 파일(`/livox/lidar` + `/livox/imu`)을 WSL2의 ROS 2 Humble에서
[FAST-LIO](https://github.com/hku-mars/FAST_LIO)(ROS2 브랜치)로 재생해 주행 경로와 지도를 얻는 스크립트입니다.

| 파일 | 하는 일 | 실행 권한 |
|---|---|---|
| `install_ros2_humble.sh` | ROS 2 Humble ros-base, MCAP 저장소 플러그인, pcl_ros, ros-dev-tools 설치 | root |
| `build_slam.sh` | `~/livox_ws`에 Livox-SDK2(→ /usr/local), livox_ros_driver2, FAST_LIO를 받아 빌드 | root (빌드는 사용자 `nvidia`로) |
| `run_fastlio.sh BAG.mcap` | FAST-LIO 실행 → bag 재생 → 경로 기록 → 지도 저장 | 일반 사용자 |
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
# 가상 라이다(초당 20° 회전)로 시험
cargo run --release -- --sim --sim-rotate 20 --record-format mcap --mcap-points custom --record 20
```

녹화 파일은 `livox-viewer/recordings/<날짜_시각>.mcap`에 생깁니다(설정의 녹화 폴더를 바꿨다면 그곳).
이미 있는 LVX2 파일은 `--convert IN.lvx2 OUT.mcap --mcap-points custom`으로 바꿀 수 있습니다(LVX2에는 IMU가 없어 `/livox/imu`가 빠짐).

## 3. 실행

```bash
bash run_fastlio.sh /mnt/c/Users/<사용자>/claude/livox-lidar/livox-viewer/recordings/<파일>.mcap
```

- FAST-LIO의 `mid360.yaml` 설정(토픽 `/livox/lidar`, `/livox/imu`)으로 띄우고 rviz는 끕니다.
- 재생이 끝나 `/Odometry`가 6초 동안 오지 않으면 기록을 멈추고 `/map_save` 서비스를 불러 지도를 저장합니다.
- 결과(이 폴더에 생기며 git에서는 제외됨):
  - `fastlio_odom.csv` — 시각, x, y, z, yaw(rad)
  - `fastlio_map.pcd` — FAST-LIO 지도
- FAST-LIO 로그는 `/tmp/fastlio.log`에 남습니다.

## 확인된 결과 (2026-12-18, 가상 라이다)

가상 라이다를 초당 20°로 20초 돌린 녹화(CustomMsg)에서:

- 경로 메시지 197개 / 19.59초, 총 회전 393.0°(실제 391.8°), 평균 20.06°/s
- 제자리 회전인데 위치는 최대 0.162 m까지 흔들림, 끝 위치 (−0.022, 0.005, 0.062) m
- 지도 18,618점, 12×9 m 방 모양 (시작 방향 차이로 약 4° 돌아가 있음)

이동(병진) 정확도는 아직 확인하지 않았습니다. 실제 라이다를 들고 걸으며 녹화한 파일로 시험이 필요합니다.

## 문제 해결

- `ros2 topic echo`가 아무것도 출력하지 않을 때가 있었습니다(원인 미확인). rclpy 구독(`odom_log.py`)으로는 정상 수신됩니다.
- 스크립트가 `$'\r': command not found`로 실패하면 줄바꿈이 CRLF로 바뀐 것입니다.
  저장소의 `.gitattributes`가 `*.sh`, `*.py`를 LF로 고정하니 `git checkout -- tools/slam`으로 다시 받으세요.
