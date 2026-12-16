# MORAI ROS 2 자율주행 프로젝트

기본 실행은 **1단계 수동 주행 검사 모드**이며, 별도 실행 스크립트로 실험 중인 2단계 추종 코드를 보존했습니다. MORAI 차량 상태와 LiDAR 장애물을 MGeo 지도에 표시하고, 전방 Lattice 후보의 장애물 충돌과 선택 결과를 RViz에서 확인합니다. Ubuntu 24.04·ROS 2 Jazzy·Python 3.12 환경입니다.

## 발표 자료

[인지·판단·제어와 주행 모드별 알고리즘](docs/ALGORITHMS_KO.md)에서 센서 입력이 차량 명령으로 바뀌는 과정, 합류·교차로·터널·고속도로·후면주차의 동작 조건, 실제 구현 함수와 실험 결과를 볼 수 있습니다.

## 후면주차 SAC 모델

MORAI 후면주차 실행기가 기본으로 불러오는 모델은 300만 스텝을 학습한 SAC Model C(seed 105)입니다.

- [학습된 모델 파일 (.zip)](rear_parking/saved_releases/v18_pure_sac_net512_3000k_20261215/checkpoints/pure_sac_model_C_net512_3.00M_seed_105.zip)
- [릴리스 설명](rear_parking/saved_releases/v18_pure_sac_net512_3000k_20261215/MANIFEST_README.md) · [설정](rear_parking/saved_releases/v18_pure_sac_net512_3000k_20261215/configs) · [평가 결과](rear_parking/saved_releases/v18_pure_sac_net512_3000k_20261215/reports)
- [MORAI 실행 스크립트](rear_parking/scripts/start_morai_v18_sac.sh) · [정책 실행 코드](rear_parking/tools/run_morai_v18_sac.py)

## 카메라 신호등 검출

사용자 라벨 데이터로 6종 신호등 모델을 학습하고 OpenCV 화면에 검출 결과를 표시하는 별도 기능을 추가했습니다. [학습·실행·검증 범위](docs/TRAFFIC_6CLASS_CAMERA.md)를 확인하세요.


신호등 제어는 [정지선 FSM](docs/TRAFFIC_LIGHT_FSM.md)에 정리했습니다. 실제 MORAI 제동 시험은 아직 남아 있습니다.

현재 코드와 롤백·검증 범위는 [2026-11-03 체크포인트](docs/CURRENT_CHECKPOINT_20261103.md)에 정리했습니다.

## 저장 범위

- 7개 후보, 최종 간격 **1.3m**, 전방 길이 **35m**.
- 목적지를 찍지 않아도 현재 MGeo 차로 곡률을 따라 후보 생성. 지도 기준선이 없을 때만 현재 헤딩을 표시용 기준으로 사용.
- 현재 검출 장애물과 차량 점유 영역이 겹치는 후보만 **빨강**.
- 겹치지 않는 후보는 **노랑**. 중앙이 막히면 선택한 안전 후보 하나만 **파랑**.
- 지도 폭·글로벌 경로 이탈·미래 예측 위치로 빈 후보를 빨강으로 바꾸지 않음.
- 원시 스캔 시각의 차량 자세로 장애물을 지도 좌표에 변환. 늦은 표시 추적 대신 신선한 원시 관측 우선 사용.
- LiDAR 지면 제거·거리 적응 군집화·지도 좌표 장애물 추적·벽/낮은 표면 표시와 기존 차량 상태·사용자 정의 메시지 포함.

**기본 1단계 실행은 차량을 제어하지 않습니다.** 2단계는 명시적으로 `./run_lattice_follow.sh`를 실행할 때만 연결합니다.

## 2026-11-02 저장 상태

현재 2단계 수정과 검증 기록을 보존했습니다. 단위 검사 1559개와 기록 기반 모의 주행 2회가 통과했으며, **최종 수정 후 실제 MORAI 전체 경로 검증은 미완료**입니다. [현재 수정·검증·남은 문제](docs/STAGE2_CHECKPOINT_20261102.md)를 먼저 확인하세요.

## 2026-10-29 저장 상태

- Global 우선 선택, 장애물 회피·복귀, 최신 입력 재검사, 독립 안전 브리지와 진단 코드를 저장했습니다.
- 작업 폴더에서 단위·모의 입력·회귀 테스트 **971개 통과**. 큰 로컬 재생 입력을 사용하는 일부 테스트는 저장소만 받을 경우 건너뜁니다.
- 실제 MORAI의 앞차 장면 약 163m에서는 회피·복귀·목적지 도착을 확인했습니다.
- **최신 전체 경로 시험은 약 385m 주행 후 복귀 중 다시 정지했습니다. 복귀 정지·짧은 정차는 미해결이며 완성본이 아닙니다.**
- [현재 설정·실행](docs/LATTICE_FOLLOW.md), [수정·검증·남은 문제](docs/STAGE2_CHECKPOINT_20261029.md), [검증 요약](verification/stage2_checkpoint_20261029.json).

```bash
# 기존 1단계 수동 검사
./run_lattice_stage1.sh
# 2단계 MORAI 시뮬레이션 자동 추종 시험: 제어가 활성화됩니다
./run_lattice_follow.sh
# 종료
./stop_map_obstacles.sh
```


## 실행

```bash
cd ~/lja8264_2026_programing-project
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to morai_bringup morai_lidar_perception
source install/setup.bash
export ROS_DOMAIN_ID=13
./run_lattice_stage1.sh
```

실제 작업 폴더 `~/morai_ws`에서도 같은 스크립트를 실행할 수 있습니다. MORAI 실행 파일은 워크스페이스 밖에 있어도 됩니다. 센서 설정·의존성·지도 프레임은 [설치 안내](docs/SETUP.md)를 확인하세요. Velodyne 바이너리는 저장소에 포함하지 않으며 기존 복원 도구를 사용합니다.

```bash
./stop_map_obstacles.sh
```

`run_lattice_stage1.sh`는 검사 모드와 제어 비활성을 강제합니다. 간격·길이 설정은 `src/morai_bringup/config/lattice_stage1.yaml`입니다. RViz는 원시 점군을 기본 숨기고 지도·차량·장애물·후보선을 표시합니다.

## 구조

```mermaid
flowchart LR
  S[MORAI 차량 상태 UDP 9094] --> V[vehicle_state_publisher]
  V --> O[차량 상태와 스캔 시각 Odometry]
  L[LiDAR UDP 2368] --> P[기존 LiDAR 인지와 지도 추적]
  M[MGeo 지도] --> I[lattice_inspector]
  O --> I
  P --> I
  I --> R[노랑 빨강 선택 파랑 후보와 판단 상태]
  M --> RV[RViz]
  R --> RV
  P --> RV
```

현재 주요 출력은 `/planning/lattice_candidates`, `/planning/lattice_reference`, `/planning/lattice_selected`, `/planning/decision_status`입니다. 기준 프레임은 `mgeo_local`, 원시 장애물은 `base_link`, 단위는 m·rad·m/s입니다. 유효한 빈 관측과 센서 누락을 구분하며, 입력이 오래되거나 무효이면 후보를 지웁니다.

## 검증과 문서

- [1단계 색상 규칙·설정·실행·검증](docs/LATTICE_STAGE1.md)
- [토픽·메시지·서비스](docs/TOPICS.md)
- [현재 구성](docs/ARCHITECTURE.md)
- [LiDAR 알고리즘·박스·추적](docs/LIDAR.md)
- [검증 결과와 재현](docs/VALIDATION.md)
- [ROS 2 학습 기록](docs/ROS2_NOTES.md)
- [기존 지도 경로 실험](docs/NAVIGATION.md)
- [과거 Runtime Manager 자료](legacy/README.md)

`tools/verify_lattice_stage1.py`는 분리 도메인의 실제 ROS 노드와 가상 입력으로 후보 색상·삭제·좌표 변환·제어 발행자/UDP 패킷 0개를 검사합니다. `verification/lattice_stage1_baseline.json`에는 보존한 핵심 파일 14개의 SHA256이 있습니다. 색상 검사 통과를 자동 추종이나 충돌 회피 주행 성공으로 설명하지 않습니다.

MGeo와 외부 소프트웨어의 라이선스는 원본을 유지합니다. 이 프로젝트는 사용자가 지정한 비공개 저장소이며, 시뮬레이터·컨테이너·빌드/실행 산출물·인증정보는 올리지 않습니다. [권리와 자료 범위](NOTICE.md)를 참고하세요.
