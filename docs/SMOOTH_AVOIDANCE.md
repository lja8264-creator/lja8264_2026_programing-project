# 속도를 유지하는 완만한 회피 진입

2026-11-01 실제 MORAI 시험에서 약 45 km/h 회피 진입 후 ENTRY_MISMATCH 정지가 발생했다. 기존 16 m 고정 진입과 같은 형상을 쓰는 미세 offset 탐색을 변경한다. 기본 1단계 표시와 순수 selector의 기본 정책은 유지하고, `lattice_follow.yaml`의 `smooth_avoidance_enabled: true`에서 활성화한다.

현재 속도 v와 목표 횡이동 d에 대해 quintic 전이의 시간은 다음 세 값 중 최댓값이다.

- 최소 3초
- `sqrt((10/sqrt(3))*abs(d)/1.5)` — 직선 기준 횡가속 1.5 m/s²
- `(60*abs(d)/2)^(1/3)` — 직선 기준 횡방향 jerk 2 m/s³

진입 길이는 `max(16 m, abs(v)*시간)`이다. 실제 곡선은 기존 도로 기준선과 현재 진입 방향으로 생성한다. 곡선 도로, 진입 오차, 실제 추종 성능은 이 식으로 보장하지 않으며 기존 도로 경계·차체 sweep·동적 객체·곡률 검사와 독립 제동 감시를 유지한다. 현재 전방 창에 맞지 않으면 길이를 강제로 줄이지 않는다.

기존 짧은 표시 후보가 막혔다는 이유로 새 긴 곡선을 탐색에서 제외하지 않는다. 1.3 m 간격의 후보뿐 아니라 기존 ±0.25/±0.5 m 미세 대안도 같은 새 형상으로 재생성한 뒤 전체 검사한다. 선택한 월드 좌표 곡선은 기존 방식으로 유지한다. 속도 유지가 가능한 공간을 찾는 정책이며, 안전 감속과 정지의 해제를 의미하지 않는다.

`tests/test_smooth_avoidance_transition.py`는 직선의 횡가속·jerk, 50 km/h 일정 속도 모의 bicycle/Pure Pursuit 회피와 복귀를 검사한다. 모의 차량은 정지나 경로 진입 오차 초과 없이 통과해야 한다. 이것은 실제 MORAI 결과와 구분한다.

재시험 목적지는 기존 목적지를 중간 waypoint로 보존한 뒤 지도 연결을 따라 약 250 m 더 진행한다. 새 목적지 하나만 지정하면 Dijkstra가 다른 차로/구간을 택할 수 있으므로 `append_goals:=true`, `auto_start:=false`로 두 waypoint를 먼저 구성하고 출발한다. 설정 목표 50 km/h와 기존 안전 제한은 유지한다. 실제 비교 로그는 `verification/smooth_avoidance_*20261101*`에 저장한다.

## 실제 재시험 결과

전체 1490개 검사와 격리 ROS 모의 통합 검사 통과 후 실제 시험을 실행했다. 기존 약380.8m의 구간/링크 prefix를 유지한 약630.8m 경로다. 이전 진입 장면의 같은 기록 입력에서 0.5m offset의 전이 길이가16m에서37.87m로 바뀌고 전체 도로/차체 검사를 통과했다.

실제 첫 실행에서 LOCAL→RETURN→GLOBAL 후 두 번째 LOCAL까지 ENTRY_MISMATCH 제동은 재발하지 않았다. 하지만 약53.5초에 canonical 장애물 입력 stale로 제동하고 정지했다. waypoint 구성 때문에 auto_start=false로 명시 시작한 이 시험은 임시 입력 중단 후 자동 재출발하지 않았다. 최고속도46.37km/h이며 50km/h 실제 유지나 무정차 완주를 주장하지 않는다.

같은 경로/장애물/차량 위치에서 새로운 목적지 발행이나 latch reset 없이 한 번 명시적으로 재출발해 남은 구간을 시험했다. 이후 두 번째 회피의 로컬 유한 경로 끝에서 EXECUTION_PATH_WINDOW_EXHAUSTED / FINITE_PATH_BRAKING_LIMIT로 다시 정지했다. 글로벌 길이만 늘려서 로컬 복귀 문제가 해결된 것은 아니다. 두 실행은 완주 실패로 분리 보존했으며 마지막 차량 속도는 사실상0이고 stop 명령을 확인했다. 상세 결과: `verification/smooth_avoidance_final_report_20261101.json`.
