# 도로 밖 지도 구조물의 일반 감속 제외

자동 Lattice 주행의 `local_path_executor`에만 적용합니다. 명시적 정적 지도
구조물과 일치하고 도로·차량의 주행 영역에서 분리된 관측을 일반 감속용
목록에서 제외합니다. 객체 검출 결과를 삭제하거나 주행 권한을 만들지 않습니다.

## 제외 조건

- 모든 물리 차선의 양방향 도로 영역을 사용합니다. 현재 Global Path 밖이라는
  이유로 다른 차선이나 반대 방향 도로를 도로 밖으로 취급하지 않습니다.
- 차선의 시작·종료 폭 중 큰 값을 사용하고 지도 여유를 더합니다. 폭 또는
  좌표가 누락되면 제외 기능을 사용하지 않습니다.
- 객체 중심이나 꼭짓점만 보지 않고 불확실성이 포함된 전체 폴리곤과 도로
  선분 사이의 최소 거리를 검사합니다. 교차로의 불확실한 내부 영역도 유지합니다.
- MGeo `object_set.json`의 `guardrail`, `concrete_barrier`, `concrete_wall`,
  `wall`, `building` 중 공급된 직선 구간과 전체 관측이 일치해야 합니다.
  속도 0이나 `structure` 크기 추정만으로 정적 벽을 확정하지 않습니다.
- 이동·회전·속도 불확실성, 부분 관측, 보간 중인 객체는 유지합니다.
- 현재 차체, 경로 진입 연결, 전체 선택 경로에 대해 연속 차체 검사를 합니다.
  기존 위치·방향 진입 오차 한계도 추가 여유로 반영합니다.

지도 구조물의 범위와 겹칠 가능성이 없는 관측만 있는 경우에는 정밀 검사를
생략하고 전부 유지합니다. 이는 제외 허용 검사가 아니라 계산량 감소용 필요조건입니다.

원본 객체는 후보 충돌 판정, 실제 차체 검사, 미래 비상제동 예측 및 독립
비상제동 노드에 계속 전달합니다. 따라서 이 기능만으로 모든 코너에서
30km/h를 유지하거나 비상제동 제한을 해제할 수는 없습니다.

## 설정과 확인

`src/morai_bringup/config/lattice_follow.yaml`:

```yaml
local_path_executor:
  ros__parameters:
    offroad_comfort_filter_enabled: true
    offroad_comfort_map_margin_m: 0.25
```

노드 기본값은 비활성입니다. 지도 여유는 기존 차량 정책 여유보다 작게
설정할 수 없습니다. 기존 실행 명령은 `./run_lattice_follow.sh`입니다.
`/planning/execution_status` JSON의 `offroad_comfort_filter`에서 입력 수,
제외 수, 객체별 유지·제외 이유와 입력 시각·좌표계·지도를 확인합니다.

canonical 입력을 재전달할 때에는 원본 시각과 이동·불확실성·관측 상태를
함께 보존합니다. 충돌 폴리곤은 변경하지 않으며 raw 관측에 다른 시점의
tracked 분류를 섞지 않습니다.

## 현재 코너의 한계

2026-11-01 기록의 제한 객체는 전체 물리도로 영역과 약 3cm 겹칩니다.
현재 맵에는 이 건물의 명시적 구조물 윤곽도 없습니다. 이 관측은 제외되지
않으며 오프라인 재생에서 일반 감속 제한은 1.276617m/s로 유지됩니다.
도로 여유가 포함된 검사에서 출력하는 음의 겹침 값은 이 3cm와 별도입니다.

조건이 맞는 별도의 합성 구조물 사례에서 제외 동작을 검증합니다. 합성
사례의 속도 제한 개선을 실제 코너 개선으로 해석하면 안 됩니다.

```bash
source /opt/ros/jazzy/setup.bash
source ~/morai_ws/install/setup.bash
cd ~/morai_ws
ROS_DOMAIN_ID=188 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST pytest -q \
  tests/test_offroad_comfort_filter.py tests/test_offroad_comfort_adapter.py
python3 tools/replay_offroad_comfort_filter.py \
  --output-prefix verification/offroad_comfort_replay_20261101
```

재생 도구는 ROS 초기화·차량 명령을 사용하지 않습니다. 실제 입력과 합성
사례를 분리해 JSON과 그림을 저장합니다. 전체 검증 결과와 실시간 실행
여부는 `verification/offroad_filter_final_report_20261101.json`을 참조합니다.
