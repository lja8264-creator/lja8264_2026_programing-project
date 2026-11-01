# 거리와 속도에 맞춘 회피 경로, 도로 커브 전용 감속

2026-11-02. 목적은 여유 있는 차선 변경의 급한 조향/불필요한 감속, 연속 장애물의 늦은 실행 경로 선택, 마지막 도로 커브의 늦은 감속을 분리해 보완하는 것이다. 이전 실제 성공1회와 반복 실패 기록을 모두 유지하며 이번 수정의 실제 무정지/무비상제동 성공을 가정하지 않는다.

## 여유 있는 차선 변경

follow 전용 `cruise_lane_change_enabled`를 추가했다(기본 false). 새로운 글로벌 추종 구간에서 탐색을 시작할 때, 이전 회피 후 낮아진 현재 속도만으로 lookahead/transition 길이를 짧게 만들지 않는다.50km/h 목표 기준 quintic의 횡가속0.8m/s², 기존 jerk/time 조건으로 긴 경로를 먼저 생성한다. 현재 설정의 최대100m 범위에서 실제 도로/차체/모든 현재 및 예측 점유를 검증한다.

긴 경로가 충돌·도로·진입 등 기존 검사를 통과하지 못하면 current-speed 길이 및48/40/32/24/16m 후보를 긴 순서로 검사한다. 따라서 가까운 연속 장애물에서는 긴 경로를 기다리지 않고 완전히 검증된 짧은 경로를 선택할 수 있다. 짧고 급한 경로의 실제 필요한 감속은 기존 곡률/guardian 모델을 계속 따른다. offset 최솟값만으로 검증을 생략하지 않는다.

활성 회피·복귀 상태에는 이 긴 신규 탐색 창을 강제하지 않는다. 복귀하려는 짧은 연결 뒤의 다른 장애물까지 전부 한 번에 요구해 연결을 막는 부작용을 피하기 위해 기존 실제 속도 기반 창을 유지한다. 이미 선택한 세계 경로는 기존 committed validation과 독립 실행 검증을 그대로 거친다.

## 거리 근거와 조기 선택

현재 글로벌 차체 경로의 첫 occupied sweep station과 현재 속도로의 도달 시간을 `obstacle_interaction.first_occupied_distance_m/time_to_occupied_s`에 기록한다. 센터점 사이 거리가 아니라 현재 body와 margin을 포함한 경로상의 최초 충돌 거리다. 움직임 예측으로만 막히고 현재 점유 충돌이 없다면 거리를 임의로 만들지 않는다. 기존 미래 이동/불확실성 검사는 유지한다.

far-obstacle 접근 조기 반환은 기존 early avoidance 모드에서 생략한다. 현재 속도가 낮아도 멀리 관측된 앞 장애물을 긴 실행 탐색에서 먼저 다룬다. 선택 경로는 즉시 BLUE로 제공하되 새 입력·도로·물리/미래 충돌·제동 검사를 통과해야 한다. YELLOW는 빈 공간 관측만으로 실행 승인을 의미하지 않는다.

`lane_change_profile`에 실제 선택 transition, 짧은 근접 회피 여부, cruise design speed, blocker 거리를 기록한다. `decision_timing`은 classification/geometry selection/guard preview 시간을 구분한다. 실제 선택 지연 원인을 이들 source-stamped 기록으로 확인한다.

## 마지막 도로 커브

한때 회귀 후 껐던 `curve_speed_preview`를 제한된 범위로 켠다. `curve_reference_only=true`에서는 GLOBAL_REFERENCE 상태에서만 계산하고, immutable global reference에도 실제 굽은 구간이 있어야 한다. FOLLOW_LOCAL 및 일반 RETURN_GLOBAL에는 적용하지 않는다. 앞 heading span0.35rad 미만인 작은 좌우 lane-change 동작은 도로 corner로 취급하지 않는다.

실제 도로 커브는 기존20km/h 이하 목표와 횡가속1.0m/s², nominal 감속0.8m/s², 앞부분3.5m/응답1초 여유로 진입 전에 감속한다. 최종 속도는 모든 기존 cap과 min을 취하고, 달라진 target의 동적 충돌도 재검사한다. 비상제동 threshold와 latch/reset은 변경하지 않는다.

## 반복 계산

정적 관측 polygon의 immutable convex geometry를 guard preview의 한 호출 안에서만 준비해 여러 예측 arc에서 재사용한다. polygon 교체·padding/size 변경·writeability 변경은 cache를 사용할 수 없다. collision 결과·sensor time·새 관측은 cache하지 않는다. 움직이는/불확실 객체는 원래 예측 경로를 유지한다. broad-phase AABB는 동일한 계산을 batch로 수행하고, surviving pair의 원래 exact polygon/sweep distance 판정을 유지한다.

정지한 입력을 다음 scan의 fresh 증거로 재사용하지 않는다. 부분 기록 scene의 paired guard component 비교는 `planning_prepared_guard_benchmark_20261102.log`에 보존하며 실제 전체 파이프라인의 latency 감소율로 표현하지 않는다.

## 검증과 제한

`test_cruise_lane_change_search.py`는 느린 이전 상태에서도 넓은 도로에서50km/h 가능한 긴 경로 선택, 근접 장애물의 짧은 검증 경로 선택을 확인한다. `test_curve_speed_preview.py`는 실제 도로 bend에서의 cap과 회피/복귀 상태의 미적용을 검사한다. `test_prepared_static_geometry.py`와 기존 continuous contact/degenerate/motion suite는 snapshot geometry와 원래 occupancy 결과의 일치를 확인한다. 모든 ROS 자동 검사는 live simulator와 격리한다.

실제 반복 실행의 계획 timing·steering·거리·속도·독립 제동을 함께 확인해야 한다. 합성 장면의50km/h 가능한 형상은 실제 MORAI50km/h lane change/동적 NPC 회피 성공을 뜻하지 않는다.

근접 전환의1차 격리 주행은 추종 오차 때문에 충돌로 실패했다. 이를 성공 처리하지 않았고 실제 MORAI를 출발시키지 않았다. 이후 cruise보다 짧은 fallback 전환에는 추가0.75m occupied-body tracking margin을 적용해 검증한 경로만 채택했다. 수정 후 격리 연속 주행은 충돌/중간 제어 정지 없이 통과했다. 원본 실패는 `planning_refinement_strict_integration_20261102.log`, 수정 검사는 `planning_refinement_tracking_strict_20261102.log`에 보존한다. 이 여유는 독립 제동 기준 완화가 아니다.

## 실제 회귀 후 중단

`distance_full_live_20261102`에서 NO_EXECUTABLE_PATH: FULL_BODY_COLLISION/OUTSIDE_MAPPED_ROAD 및 PLANNING_CANDIDATE_STALE 정지가 재발했다. 마지막 기록57.29초의 실제 속도는 약4.24e-7m/s이고 latch=false였다. 사용자 중단 지적 후 `/mgeo/stop`의 success 응답을 확인하고 전체 map/obstacle stack을 종료했다. 이후 새 live state 수신은 없었으므로 추가 실시간 정지 확인 성공으로 표현하지 않는다.

`cruise_lane_change_enabled=false`, `curve_speed_preview_enabled=false`로 되돌리고 bringup을 rebuild했다. 자동/실제 주행을 재시작하지 않았다. 길게 늘린 탐색 horizon 전체의 통과를 모든 후보에 요구하면서 짧은 실행 가능 대안이 배제되는 구조가 실제 회귀의 조사 대상이다. 이전 주행 안정성이 복구됐다고 단정하지 않는다.
