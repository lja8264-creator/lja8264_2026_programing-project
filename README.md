# MORAI 기반 지도 경로 계획·차량 상태·LiDAR 장애물 추적 프로젝트

ROS 2 Jazzy와 MORAI 시뮬레이터를 연결해 **지도에서 목적지까지 경로를 만들고, 차량 상태와 LiDAR 장애물을 RViz에 표시하는** 학습·개발 프로젝트입니다. 기준일은 2026년 10월 26일입니다.

현재 실행 코드는 `src/`의 ROS 2 패키지입니다. 예전 `morai_tools`의 Runtime Manager·지도 변환·카메라 실험 코드는 `legacy/`에 따로 보존했습니다. 시뮬레이터·Autoware 컨테이너·빌드 산출물은 소스 저장소에 포함하지 않습니다.

## 현재 구현 상태

| 기능 | 상태 |
|---|---|
| MORAI UDP 차량 상태 → ROS 2 위치·자세·속도 | 구현 |
| 사용자 정의 차량·경로·장애물 메시지 | 구현 |
| MGeo 벡터 지도·도로면·현재 차량 RViz 표시 | 구현 |
| RViz 목적지 → 유향 그래프 Dijkstra 경로 | 구현, 허용된 차선 변경 후보 포함 |
| Pure Pursuit 경로 추종·UDP 제어 연결 | 구현, 기본 비활성·실제 주행 검증 별도 |
| OpenCV 차선 검출 | 구현, 학습·표시용이며 주행 경로로 사용하지 않음 |
| LiDAR 지역 지면 제거·군집화·지도 추적·회전 예측 | 구현, 실제 장면 정확도 한계 존재 |
| 낮은 표면·삼각형 인도 표시 | 실제 지지점 표시, 사각 박스로 면을 채우지 않음 |
| 원거리·부분 관측 | 전방 처리 50m, 거리 적응 군집화·partial 박스; 검출 거리 보장 아님 |
| 건물·벽 표시 | 지도 좌표 벽면 안정화·중복 연결, 경로 기준 숨김 기본 해제 |
| 딥러닝 검출·고속도로 자동 회피 | 검토 단계·미구현, docs/PERCEPTION_PLAN.md 참고 |
| 신호등 상태·차량/보행자 의미 분류 | 미구현 |
| LiDAR 점유 기반 lattice 회피·글로벌 복귀 | 구현, 단위·운동학·ROS 통합 검사; 실제 주행 재검증 필요 |
| 독립 제동 검사·비상 정지 잠금 | 구현, 공통 추적 점유·현재 차량 운동 기준 |

통합 실행은 추적 점유 토픽으로 lattice 충돌 후보를 판단하고, 회피 후 원래 글로벌 패스로 복귀합니다. 기본은 **제어 없는 미리보기**(`drive_enabled=false`)입니다. 초기 30km/h·25m 후보의 운동학 회피·복귀와 독립 브리지 제동을 검사했으며, 실제 MORAI의 충돌 회피 성공을 보장한 결과는 아닙니다. [lattice 선택·복귀·제동 기준](docs/LATTICE_PLANNING.md)을 참고하세요.

## 구조

```mermaid
flowchart LR
  S[MORAI 차량 상태 UDP 9094] --> V[morai_vehicle_interface]
  V --> O[차량 상태 / Odometry]
  M[MGeo 지도] --> N[morai_navigation]
  G[RViz 목적지] --> N
  O --> N
  N --> R[Dijkstra 경로]
  R --> LB[행동 결정 / lattice 후보]
  T -->|planning_obstacles| LB
  LB --> C[Pure Pursuit / 기본 preview]
  C --> B[Vehicle command bridge / 선택적 UDP 9093]
  L[VLP16 UDP 2368] --> D[Velodyne driver]
  D --> P[morai_lidar_perception]
  O --> P
  P --> T[기하학적 검출 / 칼만 필터 / 객체 연결]
  T --> Z[지도 좌표 장애물 박스]
  T --> B
  O --> B
  R --> RV[RViz]
  Z --> RV
  O --> RV
  CAM[카메라 UDP 9092] --> CV[OpenCV 차선 검출 / 표시 전용]
```

## 빠른 실행

Ubuntu 24.04 / ROS 2 Jazzy가 설치된 환경을 기준으로 합니다.

```bash
cd ~/lja8264_2026_programing-project
source /opt/ros/jazzy/setup.bash
# 필요한 패키지는 docs/SETUP.md 참고
colcon build --packages-up-to morai_bringup morai_lidar_perception
source install/setup.bash
export ROS_DOMAIN_ID=13
./run_map_obstacles.sh
```

다른 터미널에서 종료:

```bash
cd ~/lja8264_2026_programing-project
./stop_map_obstacles.sh
```

LiDAR 원본 점은 기본 RViz 화면에서 숨겼습니다. 지도와 차량, 장애물 박스/구조물 윤곽을 표시합니다. 실제 기둥 형태의 작은 물체는 원통으로 표시할 수 있지만 **차량 방향이 불확실하다는 이유로 차량을 큰 원기둥으로 바꾸지는 않습니다.**

## 문서

- [설치·빌드·실행](docs/SETUP.md)
- [노드와 패키지 역할](docs/ARCHITECTURE.md)
- [토픽·메시지·서비스·좌표계](docs/TOPICS.md)
- [지도 최단경로와 경로 추종](docs/NAVIGATION.md)
- [lattice 회피·차로 선택·글로벌 복귀·독립 제동](docs/LATTICE_PLANNING.md)
- [LiDAR 알고리즘·박스·추적·깜빡임 수정](docs/LIDAR.md)
- [카메라 차선 검출과 필터링](docs/CAMERA.md)
- [ROS 2 학습 기록과 터미널 오류 정리](docs/ROS2_NOTES.md)
- [개발 과정과 현재 남은 문제](docs/DEVELOPMENT.md)
- [검증 방법과 기록 해석](docs/VALIDATION.md)
- [Runtime Manager 및 과거 실험](legacy/README.md)

## 폴더

```text
src/           현재 ROS 2 패키지 7개와 MGeo 지도/설정
scripts/       잠긴 버전의 Velodyne 의존성 복원
run_*.sh       현재 워크스페이스 기준 실행 스크립트
stop_*.sh      기록된 세션을 확인한 뒤 종료
tests/        지도·차선·경로 추종 회귀 테스트
tools/        실제 노드 통합 검증·실시간 깜빡임 기록
verification/  합성 검증·특정 실시간 관측의 JSON 기록
legacy/        예전 morai_tools의 선택된 소스; 현재 실행 환경과 구분
vendor/        Velodyne 패키지 버전·해시 목록; 바이너리는 복원
```

## 데이터와 배포

MGeo 지도에는 MORAI 라이선스가 표시되어 있습니다. 이 정리본은 사용자가 지정한 **비공개 저장소**를 대상으로 만들었으며, 지도·시뮬레이터·외부 코드의 권리가 새로 부여되는 것은 아닙니다. 기존 코드에 남아 있는 `Proprietary` 또는 미정 라이선스도 임의로 MIT 등으로 변경하지 않았습니다. 라이선스가 필요한 지도와 MORAI 실행 프로그램의 재배포 여부는 별도로 확인해야 합니다.
