# 설치·빌드·실행

현재 저장 기준은 **Lattice 1단계 수동 검사 모드**입니다. `run_lattice_stage1.sh` 또는 기본 `run_map_obstacles.sh`로 실행하면 후보 표시만 하며 글로벌 계획기와 차량 제어 노드는 실행하지 않습니다. 현재 기능은 [1단계 안내](LATTICE_STAGE1.md)를 기준으로 합니다. 아래 지도 경로·제어 인터페이스는 과거 별도 실험용이며 현재 1단계에 연결되지 않습니다.

## 기준 환경

- Ubuntu 24.04 계열 / ROS 2 Jazzy / Python 3.12
- ROS_DOMAIN_ID=13
- MORAI 시뮬레이터는 별도 설치. 소스 저장소 안에 설치할 필요가 없습니다.
- Runtime Manager/Autoware.AI는 과거 ROS 1 환경이며 현재 Jazzy 노드와 다른 실행 체계입니다.

## 의존성

ROS 2 Jazzy 자체를 먼저 설치한 뒤:

```bash
sudo apt update
sudo apt install python3-colcon-common-extensions python3-pytest python3-numpy python3-scipy python3-opencv ros-dev-tools ros-jazzy-rviz2 ros-jazzy-cv-bridge ros-jazzy-sensor-msgs-py ros-jazzy-tf2-ros ros-jazzy-velodyne-driver ros-jazzy-velodyne-pointcloud
```

기존 컴퓨터에서는 sudo 없이 공식 `.deb`를 압축 해제한 workspace-local Velodyne prefix도 사용했습니다. 정확한 원본과 SHA256은 `vendor/velodyne/packages.lock.json`에 있습니다. 시스템 드라이버 대신 이 구성을 복원하려면:

```bash
python3 scripts/restore_velodyne.py
```

잠긴 버전이 배포 서버에서 사라졌다면 임의 파일로 대체하지 않고 실패합니다. 이때 위 시스템 ROS 패키지를 설치하는 방법을 사용할 수 있습니다.

## 빌드

```bash
cd ~/lja8264_2026_programing-project
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to morai_bringup morai_lidar_perception
source install/setup.bash
export ROS_DOMAIN_ID=13
```

`colcon build`는 기본적으로 현재 터미널에 환경을 자동 적용하지 않습니다. 빌드 뒤 `source install/setup.bash`가 필요합니다. alias는 이 명령을 줄일 뿐이며 노드를 자동으로 실행시키지 않습니다.

## MORAI 연결 설정

| 데이터 | 수신 목적지 포트 | 비고 |
|---|---:|---|
| 차량 상태 | 9094 | 현재 지원하는 181/245바이트 상태 형식 |
| 차량 제어 | 9093 | 기본 preview에서는 전송하지 않음 |
| RGB 카메라 | 9092 | JPEG 분할 UDP, MOR+timestamp 형식 |
| VLP16 LiDAR | 2368 | 저장 설정의 송신 Host Port는 2369 |

같은 컴퓨터면 목적지 IP는 127.0.0.1입니다. 다른 컴퓨터라면 수신 PC IP로 바꿉니다. 같은 UDP 포트를 두 수신기가 동시에 사용하지 않도록 합니다.

LiDAR 패널과 맞춘 `base_link → velodyne` 기본값:

```text
X=1.07 m, Y=-0.01 m, Z=1.38 m
Roll=0, Pitch=0, Yaw=0
```

launch의 회전 인수는 라디안입니다. 현재 화면은 모두 0도여서 값이 같습니다. 차량 기준점과 센서 기준점의 관계가 바뀌면 실제 좌표 정의부터 다시 확인해야 합니다.

## 실행 선택

```bash
./run_map_obstacles.sh              # 지도·차량·LiDAR 박스 통합, 제어 비활성
./stop_map_obstacles.sh

./run_navigation.sh camera:=false  # 지도·목적지·경로 미리보기
./stop_navigation.sh

./run_lidar.sh                      # LiDAR 전용, 기본 드라이버 포함
./stop_lidar.sh
```

통합 화면과 개별 화면은 드라이버·상태 수신기가 중복될 수 있으므로 동시에 실행하지 않습니다. 실행 스크립트의 lock과 PID 확인은 중복 시작·다른 프로세스 종료를 줄이기 위한 것입니다.

직접 launch할 때:

```bash
ros2 launch morai_bringup map_obstacles.launch.py
ros2 launch morai_bringup navigation.launch.py camera:=true lane_window:=true
```

기존 드라이버가 있다면 `start_driver:=false`. 시간 필드/차량 자세 없이 단독 점군 진단을 할 때에만 `deskew_enabled:=false`를 명시할 수 있습니다. 정상 통합 구성에서는 이동 보정을 켭니다.

## 상태 확인

```bash
ros2 node list
ros2 topic list
ros2 topic echo /lidar/status
ros2 topic echo /map_scene/status
ros2 topic hz /velodyne_points
ros2 topic info /perception/lidar_obstacles -v
```

`WAITING_FOR_LIDAR`는 UDP/드라이버 입력을 기다리는 상태입니다. `valid=false` 또는 오류 때 빈 장애물 목록은 빈 도로를 뜻하지 않습니다.
