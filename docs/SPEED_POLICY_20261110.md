# 60km/h 주행과 코너·신호 감속

직선 60km/h, 90도 코너 30km/h 기준을 유지한다. 작은 회전각은 각도 비율의
제곱으로 감속량을 계산한다(기존 1.5승). 예시 반경 18m에서는 20도 약58.5,
45도 약52.5, 90도 약30km/h이다. 큰 반경에서는 곡률 가중치로 감속량이
더 줄어든다. 실제 조향 곡률이 매우 크면 횡가속도 제한이 우선한다.

follow 신호 감속률은 1.0→1.7m/s², 반응시간 .5s 유지. 60km/h 정지
속도 포락선의 감속 시작 거리는 차체·정지 여유 포함 약151.7→94.5m이다.
신호 확인 거리130m에서 제한 속도가 갑자기 떨어지는 기존 현상도 줄어든다.
미확인 신호의 정지 의무, 실제 빨간불, 객체·도로경계·센서 신선도 검사,
독립 비상제동은 유지한다. curve preview 감속률은1.5→1.7m/s².

실행 곡선이 원래 기준 경로보다 날카로울 때 해당 곡선의 tight preview를
실행기에 연결했다. 기존 검사에서 누락이 드러났으며 `test_selected_tight_curve`
회귀검사로 확인했다. 부드러운 곡선에는 이 제한이 적용되지 않는다.

원인 확인: 이전 실행 84060 로그에서 약130m 전 APPROACH_RED와 감속이 확인됐다.
좌회전 후 1794303408~3434에는 신호 제한60km/h(CRUISE)였으므로 당시
저속을 빨간불 오인식으로 단정할 수 없다. 신호원은 카메라가 아닌 simulator_udp.
이미 CROSSING으로 진입한 신호의 색 변경은 기존 FSM에서 통과 상태를 유지한다.

`speed_limit_sources` 진단에 plan/safety/hold/가속상승/traffic/final을 나눠 기록하고
기록 도구에 실제 traffic constraint도 추가했다. 실행 중 파라미터 확인은
`verification/speed_policy_20261110/runtime.json`, 관련 검사128개 통과는
`tests.txt`에 저장했다. 이 검사는 실제 정지거리 재현을 대체하지 않는다.

재배치 후 현재 출발 위치의 지도 경계 여유가 음수여서 실제 재주행은 아직 진행되지 않았다.
정지 상태에서 차로 중앙으로 다시 배치 요청을 보냈다. 이 결과를 실제 감속 개선 확인으로
표현하지 않는다. 지연 PID 모의 정지 검사도 포함한 최종 관련 검사는128개 통과했다.

## 실제 재주행 결과와 추가 경로 수정

사용자가 차로 중앙으로 재배치한 뒤 출발했다. 정지 신호에서 앞범퍼 기준
약1.18m 전 정차했고, 신호 허용 후 다시 출발했다. 좌회전 출구가 느릴 때
traffic_mps는16.667이었으며 경로 예측·독립 guardian·속도 유지 제한이 더 낮았다.
해당 구간을 빨간불 오인식으로 설명하면 안 된다. 전체 기록에서 최고 속도는
36.32km/h였으므로 60km/h 실주행 확인으로 보고하지 않는다.

회전교차로 끝에서 EXECUTION_PATH_WINDOW_EXHAUSTED / FINITE_PATH_BRAKING_LIMIT
반복 정지도 재현했다. 동일 정지 위치의 계산에서 zero 초기값은 lane surface
union의 비볼록 경계에 막혔으나 -.25m 초기값으로 완전한 안전 경로를 계산했다.
이는 최적화 초기값이며 실제 도로 여유를 줄이거나 차량을 임의로 옆으로
움직이는 명령이 아니다. terminal 계산 실패 시 ±.25m 초기값 재시도를 단일
4초 예산 안에서 수행한다. 기존 .15m buffer·곡률·객체 검증은 유지한다.
전체 terminal 길이는 fit_turn의 실제 horizon+preview 범위로 판단하며
40m 이내 출구 계산도 이 재시도를 사용할 수 있다.

실제 정지 장면 fixture: roundabout_terminal_local_minimum_20261110.json.
추가 수정 후 1794304567.800~4577.000의 마지막 약25m는 추가 중간 정지 없이
목적지에 도착했다. 추가 수정 이전의 전체 주행 반복 정지 기록은 drive.jsonl와
monitor.txt에 남겨둔다. 전체 경로를 최종 수정으로 다시 통과했다는 뜻은 아니다.

## 사용자 요청에 따른 중복 예측 제한 해제

사용자가 "제한좀 없애봐"라고 요청해 follow 설정에서 다음 세 선택 기능을
비활성화했다: planner guard_preview_enabled, executor moving_guard_profile_enabled,
tracker corner_speed_hold_enabled. 앞 구간의 약19km/h 예측 제한과 과거 코너의
낮은 속도 유지가 현재 경로의 각도 속도 정책에 겹치던 부분이다.
직선60·90도코너30 각도 정책, 실제 매우 날카로운 조향의 횡가속도 제한,
신호 FSM, 경로·객체 검증과 독립 실시간 guardian/비상제동은 유지한다.
별도의 현재 차량 주변 선행 제동(anticipatory_braking)과 nominal guard도 유지한다.
따라서 실제 가까운 위험에 대한 감속까지 없앴다고 표현하지 않는다.

목적지 정차 상태에서 planner/executor/tracker를 재시작해 적용했고 서비스로
세 파라미터 모두 false임을 확인했다. 근거는
verification/remove_predictive_caps_20261110/runtime.json. 관련 검사50개 통과.
변경 후 현재 상태는 FINISHED이며 새 실제 주행 속도 검증은 아직 수행하지 않았다.

## 다른 신호 ID 수신 시 초록불 재확인 감속 수정

simulator UDP가 다른 신호등 ID를 전달하면 기존에는 현재 target의 FSM에
UNKNOWN을 새 관측으로 넣어 green_ready를 지웠다. 그래서 다시 같은 초록불이
와도 .15초/2프레임 확인을 반복했다. 다른 ID는 현재 target의 관측이 아니므로
해당 패킷을 FSM 관측으로 사용하지 않도록 변경했다. 이미 확인된 현재 신호는
원래 timestamp가 유효한 동안만 유지한다. 다른 ID로 timestamp를 갱신하지 않으며,
원래 target의 마지막 유효 관측이 .5초를 넘으면 기존 update의 UNKNOWN 감속이
적용된다. 현재 target의 황색·적색은 즉시 반영한다. route target 교체의 초기화는
기존대로 유지한다. 관련 검사50개 통과(traffic_id_flicker_20261110/tests.txt).

신호 노드 수정은 실제 신호 대기 정차를 확인한 후 PID91780으로 교체해 적용했다.
재시작 후 같은 route/target의 STOPPED_RED 정상 판정을 확인했다.
실제 초록불 중 ID 교차 수신 장면의 재발 여부는 아직 별도로 관측하지 않았다.

## 벽 옆 완만한 코너와 순간 적색

실제 새 재주행의 runtime(초기 기록)에서는 도로 곡선 목표13.50m/s, 실행 곡선
목표13.28m/s였지만 executor nominal_guard가6.94m/s로 낮췄다. bridge의 추가
예측은 현재곡률 .015998에서 조향이 풀리는 변화율 -.005641을 .013177의
별도 일정 곡률로 연장했고, 그 호가 벽을 만나5.74m/s를 요구했다.
따라서 follow의 nominal_guard와 nominal_cap_carry를 비활성화했다.
현재 measured arc 및 모든 객체를 검사하는 독립 guardian은 유지한다.
추가 trend 가설은 같은 방향으로 조향이 더 커지는 경우만 사용한다.
조향이 풀릴 때는 현재 호만 사용하며, 다음 실제 관측에서 변한 호를 다시 검사한다.

완만한 곡률 가중치 범위는 .012~.05로 조정했다. 직선60, 반경50m의90도
넓은 곡선 약54km/h, 반경18m의90도 급코너 약30km/h를 계산한다. 실제 물리적
조향·장애물·경로 유효성 제한이 더 낮으면 이 목표보다 느릴 수 있다.

순간 red 확인은 이미 확인된 신선한 GO 뒤에만 적용한다. follow는 .12초/2프레임.
짧은 red 뒤 GO가 돌아오면 green 확인을 초기화하지 않는다. 그러나 정지 여유가
v²/(2a)+v*(response+.12)+1m보다 작거나 확인 시간이 .12초를 넘으면 감속한다.
황색, 최초 red, 만료된 GO 뒤 red, 변경된 route target의 red는 즉시 적용한다.
다른 신호 ID는 확인 시간/관측 시각을 갱신하지 않는다.

최종 bridge/executor는 목적지 정차 뒤 PID94128/94129로 교체 적용했다.
서비스로 nominal/moving/hold 비활성, safety_enabled=true를 확인했다.
최종 수정 뒤 동일 벽 구간의50km/h 실제 달성은 아직 확인하지 않았다.

## 사용자 명시 요청: MORAI 비상제동 OFF

사용자가 "비상제동 끄라고"라고 명시 요청해 run_lattice_follow.sh에 기존 지원
옵션 emergency_braking_enabled:=false를 기본 전달하도록 변경했다. 다음 실행에도
유지되며 사용자는 명시 인자로 true를 전달해 다시 켤 수 있다. 이 옵션은 기존
launch wiring대로 bridge와 tracker safety_enabled를 false로 전달하고 선택
preview/nominal 모델도 끈다. 신호 FSM, 경로 객체 충돌 검증, 도로 경계 검사와
데이터 freshness는 기존대로 남는다. bridge의 anticipatory 설정값이 true여도
safety_enabled=false의 초기 반환 때문에 실행되지 않는다.

적용 도중 기존 launcher가 종료되어 새 launcher를 OFF 설정으로 실행했다.
ROS parameter 서비스에서 vehicle_command_bridge safety_enabled=false를 확인했다.
현재 상태는 PREVIEW, 신호 PROCEED였다. 비상제동을 비활성화했다는 확인이며
실제 충돌 위험이 없다는 검증으로 해석하지 않는다.
