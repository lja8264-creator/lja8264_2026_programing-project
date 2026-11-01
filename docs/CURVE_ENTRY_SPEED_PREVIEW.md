# 선택 경로의 커브 진입 전 감속

2026-11-02. 마지막 실제 주행의 약90초에서 앞 회피 종료 후 가속했고,96초에 실제10.196m/s까지 올라갔다.98.57초에 글로벌 경로 추종 중 객체7에 대해 clearance16.7m, required21.86m로 비상 latch가 발생했다. 현재 조향/곡률만으로 뒤늦게 감속하는 상황을 줄이기 위해 선택 경로의 미래 bend와 거리를 이용한다.

## 정책과 적용 위치

ROS-free `curve_speed_preview`가 현재 위치를 실행 경로에 투영하고,3m 이웃의 heading으로 곡률을 추정한다. 앞으로 남은 점들 중 curvature>=0.012/m인 구간을 bend로 본다. 기본 목표는20km/h 이하이며, 더 급한 곡률에서는 lateral acceleration1.0m/s²에 맞춰 더 낮춘다. 해당 위치까지 남은 거리에서 차량 앞부분3.5m와 현재 속도의1.0초 응답 여유를 빼고, nominal deceleration0.8m/s²로 속도 제한을 현재 위치까지 역전파한다.

이것은 standstill 명령이 아니라 양수 속도 상한이다. bend가 없거나 부드러운 속도별 lane change가 threshold 아래면50km/h 직진 목표를 그대로 반환한다. 지난 bend를 뒤로 남긴 후에는 그 bend 때문에 계속 제한하지 않는다. 실제 목적지/장애물/제동 제한은 별개로 더 낮은 값이 우선한다.

`local_path_executor`의 최신 상태·장애물로 경로 전체를 검증한 직후 매 실행 주기 계산하고 최종 속도에 min으로 적용한다. 새로 낮춘 target에 대해서도 trajectory motion collision을 재검사하여 이동 객체의 달라진 도착 시각을 누락하지 않는다. 상태에 `curve_speed_preview`의 첫/제한 bend 거리·목표·현재 상한·응답 여유를 기록한다. 기본 비활성, follow YAML에서만 켠다. 독립 비상제동 임계값·감속 가정·신선도·latch/reset 정책은 변경하지 않는다.

## 기록 입력 재생

`tools/replay_curve_speed_preview.py`는 원본 실행 행의 checked state stamp와 source candidate stamp에 정확히 맞는 JSON 입력을 찾는다. ROS init, 메시지 발행, 차량 명령이 없다. 약93.03초 기록의 실제29.8km/h/기존 target31.5km/h에 대해 새 cap26.8km/h가 계산됐고, 첫 bend는27.1m 앞이었다.94.99초에는 실제34.5km/h/기존 target37.2km/h 대신 cap20.0km/h가 계산됐다. 이는 원본 차량 상태에 새 상한을 대입한 함수 비교이며, 가상의 새 실제 속도나 비상제동 없는 완주를 증명하지 않는다.

근거: `verification/curve_preview_recorded_replay_20261102.json`. 실제 반복 시험 전 차량은 마지막 제동 위치에 있어, 사용자에게 장애물을 유지한 채 기존 출발점으로 Ego 초기화를 요청했다.

## 검사

`test_curve_speed_preview.py`는 거리 기반 선행 감속, 양수 bend target, 직선50 및 부드러운 lane change 유지, 지난 bend 제한 해제, 잘못된 경로/상태 거부, 실제 executor 출력 반영을 검사한다. ROS 검사는 격리 domain188이고 vehicle control publisher가 없음을 검사한다. 전체 회귀와 domain114 격리 합성 주행은 별도 로그에 보존한다. 실제 동적 NPC 회피/모든 커브의 무비상제동은 검증 범위 밖이다.

## 실제 시험 회귀 및 비활성화

`curve_full_live_20261102`에서 차선 변경 연속성이 나빠졌으며 약50초에 CURRENT_BODY_OUTSIDE_ROAD 및 HOLD가 기록됐다. 사용자가 회귀를 지적해 `/mgeo/stop`으로 시험을 중단했고 speed≈0를 별도로 확인했다. 마지막 커브의 속도 개선만으로 이 주행을 성공으로 판정하지 않는다. 새 속도 상한과 road/body 판정 악화 사이의 인과는 아직 확정하지 않았다.

follow YAML의 `curve_speed_preview_enabled`를 false로 되돌렸다. 앞서 실제 회전 무정지 시험을 통과한 independent return confirmation 및 early avoidance는 유지한다. 현재 주행 출력은 꺼져 있다. 새로운 커브 제한은 차선 변경/복귀 구간까지 일괄 적용하지 않도록 적용 범위와 조향·시간 상호작용을 검증하기 전 재활성화하지 않는다. 배포 readback과 실패 증거는 `verification/curve_rollback_*20261102.json`에 보존한다.

## 비활성화 후 반복 시험 rollback_full_live_20261102

새 커브 기능이 false임을 읽어 확인한 뒤 기존 출발점에서 같은 경로로 시험했다. 회피 복귀 구간64.41~66.96초에 경로 window/finite braking 제한과 저속 재개가 약2.55초 관측됐다.105.17초에 객체7, clearance19.5m, required22.61m, 실제8.227m/s로 emergency latch가 걸려 완주하지 못했다. 최고46.37km/h였다. 수동 재출발은 없었다. speed≈0 및 새 latch 유지를 별도 수신 확인했다.

따라서 새 커브 감속 기능만이 정체의 원인이라고 단정할 수 없고, 이전 설정 복구만으로 안정성이 재현됐다고 표현하지 않는다. 실제 반복 실행에서 남는 경로 연장/복귀 타이밍 문제와 마지막 제동을 분리해 조사해야 한다. 근거는 `verification/rollback_full_live_summary_20261102.json`이다.
