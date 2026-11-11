# MORAI ROS 2 자율주행 프로젝트

**전체 저장본: 2026-11-12.** Ubuntu 24.04 · ROS 2 Jazzy · Python 3.12 · MORAI SIM.
Lattice 장애물 회피·합류·차량 제어, 카메라 신호/표지판 인식, 주차와
독립 Camera-5 차선 주행 실험을 함께 보관합니다.

[최신 상태와 검증 한계](docs/CHECKPOINT_20261112.md) ·
[문서 목차](docs/README.md) · [설치](docs/SETUP.md) · [저장 범위](docs/REPOSITORY_SNAPSHOT.md)

## 설치와 실행

```bash
cd ~/morai_ws  # 이 저장소를 받은 경로
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Simulator와 필요한 센서 송신을 먼저 준비합니다. 일반 실행기의 기본 ROS 도메인은
13이며, 실행 중인 터미널에서 `ROS_DOMAIN_ID`를 지정하면 그 값을 사용합니다.
별도 `decision.sh` 작업 환경은 도메인 23을 사용합니다.

| 기능 | 실행 | 종료 / 조작 |
|---|---|---|
| 지도·LiDAR·Lattice 미리보기 | `./run_lattice_stage1.sh` | `./stop_map_obstacles.sh` |
| Lattice 자동 주행 시험 | `./run_lattice_follow.sh` | `./stop_map_obstacles.sh` |
| Camera-5 차선 미리보기 | `./run_camera5_center_test.sh` | `./stop_camera5_center_test.sh` |
| Camera-5 차선 주행, 목표 60km/h | `./run_camera5_center_test.sh --drive --speed-kmh 60` | S 출발, SPACE 정지, Q 종료 |
| Camera-5 차선 ROI 편집 | `./run_lane_roi_far.sh camera_id:=5` | 화면에서 S 저장, Q 종료 |
| 신호등·표지판 인식 | `./run_labeling_final.sh` | 화면에서 Q 종료 |
| 주차 인지 | `./run_parking_recognition.sh` | 상세 [주차 인지 안내](docs/PARKING_CAMERA_RECOGNITION.md) |
| 자동 주차 시험 | `./run_auto_parking.sh` | `./stop_auto_parking.sh` |

Lattice 자동 주행과 차선 주행 시험은 동시에 실행하지 않습니다. Camera-5 실험은
검출한 차선 중앙선을 사용합니다. 카메라 1번 전용 차선 실행기는 제거 안내 후 종료하며,
실험 폴더의 옛 이름은 호환성을 위해 유지했습니다.

Camera-5는 UDP 9202, 실제 확인한 입력은 1920×1080, FOV 90°입니다.
신호 인식과 함께 쓸 때는 영상 공유 연결을 사용합니다.
[카메라 보정·공유·토픽·출발 방법](experiments/camera1_center_follow/CAMERA5.md)을 확인하세요.
창 없는 진단 실행에는 `--no-window`를 추가할 수 있습니다.

## 프로젝트 구성

| 경로 | 내용 |
|---|---|
| `src/` | ROS 2 인지, 계획, 합류, 제어, 차량 인터페이스 패키지 |
| `config/`, `src/morai_bringup/` | 센서·ROI·DDS·launch 및 주행 설정 |
| `experiments/camera1_center_follow/` | Camera-5 차선 검출·BEV·Pure Pursuit/PID 독립 시험 |
| `external/MORAI_LABELING_FINAL/` | 신호등·표지판 모델과 겹친 박스 선택 처리 |
| `external/MORAI_ParkingSign_Linux_26.R1.H3/` | 사용자 주차장 표지판 소스·설치 패키지 |
| `models/`, `rear_parking/deployments/` | 배포 인식 모델·주차 정책 |
| `rear_parking/` | 주차 학습·계획·시험 소스와 설정 |
| `tests/`, `tools/` | 회귀 검사, 재생·분석·운영 도구 |
| `docs/`, `verification/` | 기능 안내, 날짜별 체크포인트, 선별한 검증 근거 |
| `legacy/` | 이전 프로젝트; 현재 colcon/pytest 탐색에서 제외 |

## 현재 검증 상태

Camera-5 실제 시험에서 약 **60.74km/h**에 도달했지만, 약 **114.72m** 지점의
영상 만료 정지는 남아 있습니다. 이후 차량 상태 예측 시각 처리를 보완했으며,
그 최종 수정의 전체 구간 무정지 주행은 아직 확인하지 못했습니다.
MORAI의 Unity/Vulkan 종료 문제도 원인을 분리하는 중입니다.
이 저장은 현재 작업 상태의 보존이며, 남은 문제가 해결됐다는 의미가 아닙니다.

단위 검사·기록 기반 검사와 실제 주행 결과는 [최신 체크포인트](docs/CHECKPOINT_20261112.md)에
구분해 기록합니다. 검사 시에는 실차량 명령을 보내지 않습니다.

빌드·가상환경·실행 로그·원시 녹화·학습 중간 산출물·인증정보와 Simulator 본체는
저장소에 포함하지 않습니다. 필요한 배포 모델, 시험용 고정 영상과 사용자 표지판 자산은
포함합니다. 원본 지도·외부 소프트웨어의 권리는 [NOTICE.md](NOTICE.md)를 따릅니다.
