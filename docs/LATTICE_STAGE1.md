# Lattice 1단계 — 현재 장애물 검출 기준의 후보선 표시

현재 단계는 MORAI 수동 운전 중 후보선의 장애물 판정과 선택만 확인합니다.
자동 조향·가속·제동·경로 추종은 실행하지 않습니다.

## 고정 색상 규칙

| 상태 | 표시 |
|---|---|
| 검출된 장애물과 후보의 차량 점유 영역이 겹치지 않음 | 노랑 |
| 검출된 장애물과 후보의 차량 점유 영역이 겹침 | 빨강, 선택에서 제외 |
| 중앙 후보가 막혀 변경 후보를 선택함 | 선택한 후보 하나만 파랑 |
| 다른 빈 후보 | 계속 노랑 |
| 모든 후보에 장애물이 잡힘 | 모두 빨강, NO_SAFE_PATH |

중앙이 비어 있으면 중앙을 유지하며 파랑으로 바꾸지 않습니다. 측면 후보에만 장애물이
있어도 중앙과 나머지 빈 후보는 노랑입니다. 회색 후보는 사용하지 않습니다.
센서 입력 자체가 없거나 오래됐으면 후보를 지우고 INPUT_UNAVAILABLE 상태를 표시합니다.
유효한 빈 장애물 목록과 센서 데이터 누락을 구분합니다.

전역 경로 이탈·종점 통과·지도 차로 폭·미래 예측 위치는 이번 색상 판정에 사용하지
않습니다. 1단계에서는 전역 계획 노드와 차량 제어 노드를 실행하지 않으며 검사 노드도
`/planning/route`를 구독하지 않습니다. 색상은 현재 검출 점유에 따른 판단입니다.

## 후보 곡선과 길이

기본 길이는 정지·이동 모두 **35m**입니다. MGeo의 현재 차로 중심선과 연결 링크를
따라 로컬 기준선을 자동 생성하므로 목적지를 찍지 않아도 도로 곡률을 반영합니다.
지도 중심선을 찾을 수 없을 때만 현재 위치·헤딩 기준 임시 직선을 사용합니다.
지도는 후보 곡선 모양을 만드는 데 사용하고, 글로벌 임무로 만들지 않습니다.

후보는 7개, 최종 횡방향 간격은 1.3m이며 중앙 번호는 3입니다. 기존 Frenet 5차
다항식 연결을 재사용합니다. 현재 위치에서 모든 후보가 연결되며 차체 폭·앞뒤 길이·
안전 여유·샘플 사이 이동/회전 버퍼를 포함한 전체 점유 영역으로 장애물을 검사합니다.
공통 진입부에 가까운 장애물이 있으면 여러 후보 또는 모든 후보가 빨강일 수 있습니다.

중앙이 막히면 빈 후보의 기준 편차·이동량·곡률·이전 선택 연속성을 비교합니다.
비슷한 비용이면 기존 빈 후보를 유지하고, 그 후보에 장애물이 잡히면 다시 선택합니다.

## 입력 지연 처리

원시 장애물 `/perception/lidar_obstacles`를 우선 사용하며, 스캔 시각의 차량 Odometry로
`base_link → mgeo_local` 변환을 수행합니다. 표시용 추적 노드가 늦어져도 신선한 원시
관측이 있으면 이를 검사합니다. 해당 스캔의 자세가 아직 준비되지 않았을 때에는 유효하고
신선한 공통 추적 점유를 사용할 수 있습니다. 둘 다 유효하지 않으면 후보를 선택하지 않습니다.
차량 입력 0.3초·장애물 입력 0.5초 제한은 늘리지 않았습니다.

정지 벽이나 도로 밖 물체의 예측 위치만으로 빈 후보를 빨강으로 만들지 않습니다.
현재 관측이 바뀔 때마다 후보 판정을 갱신합니다. 빨간 후보의 `blocking_obstacle_ids`로
어떤 검출 물체가 겹쳤는지 확인할 수 있습니다.

## 실행

```bash
cd ~/morai_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to morai_bringup
source install/setup.bash
./run_lattice_stage1.sh
```

기존 세션이 있으면 먼저 `./stop_map_obstacles.sh`로 종료합니다. 1단계 스크립트는
검사 모드와 제어 비활성을 강제합니다. MORAI는 기존 수동 운전으로 조작합니다.

```bash
./run_lattice_stage1.sh candidate_count:=9 candidate_spacing_m:=1.3
```

설정 파일은 `src/morai_bringup/config/lattice_stage1.yaml`입니다. 기본
`minimum_horizon_m=35`, `maximum_horizon_m=35`으로 길이를 고정합니다.
기존 차체 설정은 vehicle.yaml의 앞 3.5m/뒤 1.2m/반폭 1.05m를 재사용하며,
실제 MORAI 차량 기준점과 크기를 별도로 비교해야 합니다.

## 코드와 출력

- `lattice_inspection.py`: 후보별 현재 점유 충돌, 노랑/빨강/선택 하나 파랑 분류.
- `lattice_geometry.py`: 기존 Frenet quintic 곡선 생성.
- `inspection_road.py`: 현재 지도 차로를 따라 로컬 기준 곡선을 생성.
- `scan_obstacle_buffer.py`: 원시 관측을 해당 스캔 시각 자세로 지도에 변환.
- `lattice_inspector.py`: 입력 검증, RViz와 상태 발행. 차량 명령은 발행하지 않음.
- `morai_common/collision.py`: 후보 차체와 점유 다각형의 배치 SAT 검사·충돌 물체 ID.

모든 후보와 점유는 mgeo_local 기준 m/rad/m/s입니다.

| 토픽 | 역할 |
|---|---|
| /planning/lattice_candidates | 색상·선택 굵기·물체 점유·검출 ID·상태 MarkerArray |
| /planning/lattice_reference | 현재 로컬 기준 Path |
| /planning/lattice_selected | 표시용 선택 후보 Path |
| /planning/decision_status | 개수·선택 번호·이유·입력 나이·물체 ID·입력 소스 JSON |

RViz Fixed Frame은 mgeo_local입니다. 후보 MarkerArray의 색을 사용하며 선택은 굵기로
강조합니다. 별도 Path 디스플레이는 색을 덮을 수 있어 기본 꺼져 있습니다.
Marker DELETEALL과 유한 lifetime으로 이전 위치의 선을 지웁니다.

## 검증

```bash
ROS_DOMAIN_ID=110 OPENBLAS_NUM_THREADS=1 python3 -m pytest -q tests/test_lattice_stage1.py
OPENBLAS_NUM_THREADS=1 python3 tools/verify_lattice_stage1.py
```

별도 domain111의 실제 ROS 노드와 가상 관측으로 정상 노랑, 측면 빨강,
중앙 차단 시 선택 하나 파랑, 다중 장애물, 제거 후 노랑, 전체 차단, 센서 누락,
외부 글로벌 경로 무시, 오래된 추적 대신 신선한 스캔 사용을 검사합니다.
제어 토픽 발행자와 전용 제어 UDP 수신 패킷은 0개여야 합니다.
검출 색상 검사는 실제 차량 경로 추종이나 충돌 회피 주행 성공을 입증하지 않습니다.
