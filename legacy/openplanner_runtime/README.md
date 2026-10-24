# Autoware.AI Runtime Manager

Autoware.AI 1.14.0의 원본 Runtime Manager를 실행합니다. Ubuntu 18.04 / ROS Melodic 공식 CPU 이미지를 `rootfs`에 풀고, 로컬 PRoot로 실행합니다. 시스템 ROS 2 설치를 변경하지 않습니다.

```bash
cd /home/a/morai_tools
python3 openplanner_runtime/install_runtime.py
./openplanner_runtime/start.sh
```

창의 체크박스로 ROS 1 노드를 시작/종료합니다. 창 종료 시 실행한 노드도 종료됩니다. 공유 파일은 `openplanner_runtime/shared`에 넣으면 창에서 `/home/autoware/shared_dir`로 접근할 수 있습니다.

## MORAI ROS 2 실행·종료

`start.sh`로 연 창의 **Computing → MORAI ROS 2 Transfer**에서 선택합니다.

- **MORAI preview (no vehicle commands)**: 기존 ROS 2 지도·경로·공식 제어기·MORAI 상태 브리지·RViz2를 실행합니다.
- **MORAI drive-enabled (manual engage)**: 제어 허용 모드로 실행합니다. 체크만으로 차량이 움직이지 않습니다. 경로 설정과 주행 시작은 기존 `autoware_transfer/import_route.sh`, `drive_start.sh`를 사용합니다.
- 체크 해제 또는 창 종료: 해당 ROS 2 세션과 자식 프로세스를 종료합니다. 주행 중인 브리지는 종료 시 제동을 요청합니다.

두 모드는 동시에 실행할 수 없습니다. 기존 `autoware_transfer/start.sh` 세션이 있으면
먼저 `bash autoware_transfer/close.sh`로 종료합니다. 기존에 열려 있던 Runtime Manager는
새 `start.sh`로 다시 열어야 호스트 실행 서비스가 연결됩니다.

ROS 2는 호스트에서 실행되고 Runtime Manager는 PRoot 안에서 실행됩니다.
사용자 전용 Unix socket으로 시작·종료를 전달하며 ROS 토픽을 ROS 1으로 변환하지 않습니다.
ROS 2 도메인은 기존 87을 유지합니다. 로그: `openplanner_runtime/transfer.log`.

```bash
python3 openplanner_runtime/test_transfer_supervisor.py
```

기본 ROS master 주소는 `http://localhost:11311`입니다. ROS 2 Jazzy의 MORAI 토픽은 자동 연결되지 않으며, 별도의 ROS 1 연결/브리지가 필요합니다. 이 설치에는 OpenPlanner 2.5 추가 빌드를 포함하지 않습니다.

이미지: `autoware/autoware:1.14.0-melodic` (amd64). 설치 스크립트는 이미지 레이어 SHA-256을 확인하며 완료된 레이어는 다시 설치하지 않습니다.

원본 Docker 실행 방법: https://github.com/Autoware-AI/docker

PRoot에서는 일반 사용자 권한으로 프로세스를 제어합니다. 관리자 권한이 필요한 실시간 스케줄링, 우선순위 상승, 커널 추적 기능은 사용할 수 없습니다. CPU 기반 실행이며 GPU/CUDA 설정은 포함하지 않습니다. 프로세스 관리자의 root 검사만 사용자 권한 실행에 맞게 수정했습니다.

## MGeo RViz Navigation

Computing → MGeo RViz Navigation에서:

1. **MGeo map + planner (3 km/h)** 체크: 기존 MGeo 지도, RViz, MORAI 상태 수신과 링크 경로 계획을 실행합니다.
2. RViz **2D Goal Pose**로 목적지 또는 경유점을 지정하고 초록색 경로를 확인합니다.
3. **MGeo DRIVE (uncheck to STOP)** 체크: 유효한 경로와 최신 차량 상태가 있을 때 주행을 시작합니다. 체크 해제는 정지합니다.
4. 지도 항목 체크 해제 또는 창 종료는 정지 후 전체 세션을 종료합니다.

MORAI 외부 제어, 상태 UDP 9094 및 명령 UDP 9093 설정을 사용합니다. 기존 MGeo 단독 실행과 Transfer 세션은 종료하고 실행하세요. MGeo Dijkstra/Pure Pursuit 코드가 계획·추종하며 ROS 1 OpenPlanner는 사용하지 않습니다.

채팅/임시 터미널에서 실행할 때는 `python3 openplanner_runtime/start_detached.py`를 사용합니다. 호스트 감독 프로세스도 함께 지속 실행되어 터미널 종료 후 DRIVE 명령 연결이 끊기지 않습니다. 창을 닫으면 해당 세션이 정리됩니다.

## 기존 버드아이뷰

Computing → MORAI Bird Eye View → Bird Eye View + Sliding Windows를 체크하면 기존 `__pycache__/camera/linedetect_opencv.py`를 호스트 OpenCV로 실행합니다. 체크 해제 시 종료합니다. MGeo와 동시 사용 가능합니다. 카메라 Destination IP는 127.0.0.1, 포트는 9092입니다. 카메라 Host Port는 다른 포트여야 합니다. 로그는 transfer.log입니다.
