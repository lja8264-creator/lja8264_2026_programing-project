# 위치 급변 후 목적지 경로 유지

## 변경 동작

기존 `lattice_route_planner.on_state()`는 위치 급변을 감지하면 selector와 함께
route/reference를 없애고 `REPOSITIONED: request a new destination`으로 정지했습니다.
위치 급변 판단 기준은 그대로 두고 이 목적지 경로 삭제 동작을 제거했습니다.

같은 map/frame에서 위치가 달라지면 전역 RoutePlan과 route header, 경유점 순서는
유지합니다. 이전 위치의 로컬 경로/비동기 turn 작업/진행도/장애물 변환 cache를
초기화하고, 원래 전역 경로의 현재 위치에서 로컬 경로를 다시 검증합니다.
전역 route를 다시 게시하거나 새로운 goal을 만들어 목적지를 바꾸지 않습니다.

위치 변경 이전 장애물 stamp는 재개 근거로 사용하지 않습니다. planner와 tracker
양쪽에 원본 상태 stamp 기준 barrier가 있으며, 새 로컬 경로와 새 장애물 관측이
이를 통과해야 합니다. tracker의 옛 motion fault/진행도는 재사용하지 않고 실제
steering command 기억은 보존합니다.

`run_lattice_follow.sh` profile의 `resume_started_mission: true`에 따라 이미 출발한
mission은 기존 blocked-plan hold에서 정지한 뒤 0.3초 및 두 개 이상의 서로 다른
유효 scan 확인을 거쳐 재개합니다. 수동 정지/초기 preview는 출발하지 않습니다.
독립 제동, 장애물/road/entry/시간/map 검사와 수동 정지는 그대로입니다.

현재 위치가 원래 경로와 연결되지 않거나 안전한 경로가 없으면 목적지는 유지한
채 정지합니다. 경로를 확인하지 않고 차를 움직이는 권한을 만들지는 않습니다.
map 변경 또는 명시적 route clear는 기존 동작을 유지합니다.

## 검증

위치 20m 불연속을 실제 planner/tracker adapter에 넣는 격리 검증에서 같은
RoutePlan/header/목적지가 보존되고, 이전 scan에서는 정지하며, 새 관측과 새로
검증한 경로에서 자동 재개하는 것을 확인했습니다. 테스트의 VehicleControl
publisher는 capture로 대체했고 ROS domain 188만 사용했습니다. 실제 MORAI에
가상 pose나 차량 명령을 보내지 않았습니다.

추가 회귀에는 source-time 기반 정상 이동/급제동, 오래된 역순 state, 미래 stamp,
취소한 turn job, 장애물/안전 입력 오류, 다른 map, 손상된 geometry, 수동 정지와
preview의 비활성 유지가 포함됩니다. 가상 점프 검증과 실제 MORAI 주행을 구분합니다.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ROS_DOMAIN_ID=188 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST pytest -q \
  tests/test_reposition_detection.py tests/test_telemetry_reposition.py \
  tests/test_pose_change_continuation.py
```

검증 결과: 전체 pytest 2,000개 통과, 별도 최신 timestamp/연속 주행 검사 17개 통과.
`morai_navigation` symlink 빌드 완료 및 install 환경에서 수정된 node import 확인.
반영 확인 시 주행 노드는 이미 종료돼 있어 실제 MORAI pose 점프 주행은 수행하지
않았습니다. 다음 실행부터 적용되며 실제 주행 검증과 격리 재현 검증을 구분합니다.
