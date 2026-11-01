# 복귀 확인 분리와 전방 장애물 조기 탐색

2026-11-02. 이전 실제 시험에서 계획 전체 갱신이0.38~0.49초 걸려,0.3초 연속 확인을 충족하지 못하고 정체했다. 기존 함수의 속도 개선만으로 해결되지 않았으므로 확인 작업을 무거운 경로 탐색과 분리한다.

## 복귀 확인

`independent_return_confirmation`은2단계 follow YAML에서만 켠다. 기본값은 false다. planner의 별도 mutually-exclusive callback group이50ms 주기로 `/vehicle/state`와 `/safety/current_obstacles`를 받는다. 기존 mailbox 수신 및 무거운 경로 계산과 함께3개 executor thread에서 처리한다.

`ReturnConfirmation`은 고정 map-frame 복귀 경로, 불변 route/road/config, 기억한 blocker의 복사본을 보관한다. 현재 body, 경로 진입/연속성/곡률, 현재 모든 점유, 기억한 점유, 이동/불확실성 예측, swept join 추적 여유, 전체 도로 포함을 재검증한다. 필요한 tail 연장도 검증 대상이다. 동일 경로에 대해 서로 다른 scan3개와0.3초 확인을 모은다. 긴 확인 callback gap·새 충돌·입력 오류는 기존처럼 확인을 취소한다. 제안 갱신0.8초 만료와 승인 확인0.15초 만료도 적용한다.

잠금/세대 번호로 route 변경이나 폐기된 proposal의 늦은 검증이 새 승인으로 쓰이지 않게 한다. 새 경로는 새 확인을 모은다. 완료된 proof도 명령 권한이 없으며, selector가 최신 자신의 입력으로 다시 전체 검증해야 실제 경로로 채택한다. executor와 독립 제동 감시도 계속 적용한다. planner snapshot의 과거 `now` 때문에 더 최신인 proof가 미래로 오인되지 않도록 ready 시점은 현재 ROS clock으로 검사한다.

## 마지막 장애물 앞 노란 경로

이전에는 전방 충돌이 확인돼도 first collision이 trigger distance보다 멀면 `APPROACH_FAR_OBSTACLE`의 글로벌 braking prefix를 즉시 반환해, 안전한 lateral 경로를 찾기 전에 접근했다. `early_avoidance_search_enabled`를 follow에서 켜면 이 조기 반환을 생략하고 현재 입력으로 안전한 회피 후보를 먼저 찾는다. 모든 lateral 대안이 실패한 경우의 기존 checked braking prefix fallback과 실제 충돌 정지는 유지한다.

표시도 stage2에서 선택된 전체 검증 경로는 글로벌/회피/복귀 모두 BLUE, 선택되지 않은 후보는 YELLOW, 점유 충돌 후보는 RED로 맞춘다. stage1 advisory 색은 그대로다. BLUE는 검증된 계획 선택의 표시이며 센서 유효시간이나 독립 제동을 무시하는 권한이 아니다. 실행할 수 없게 된 planner output은 기존처럼 BLUE를 지운다. 단순히 색만 바꿔 지연을 숨기는 변경이 아니다.

## 검사

`test_independent_return_confirmation.py`: 느린 main planning 사이에서 독립 scan proof 축적, 새 객체/잘못된 입력에 의한 취소, 중복 scan·만료·route owner 변경의 승인 금지, 전방 장애물이 기존 접근 거리 밖에 있어도 안전한 lane change를 선택하는 장면을 검사한다. 실제 MORAI 회전 무정지/완주 및 움직이는 NPC 회피는 별도 재시험이 필요하다.

최종 검사 근거: 전체1539개 중1538개 통과,1개는 변경 전 YELLOW 기대값으로 실패했다. 해당 turn connector 파일의 표시 기대를 BLUE/선택1개로 고친 뒤7개 모두 통과했다. 생산 코드는 이 재검사 사이에 바꾸지 않았다. domain114 격리 합성 연속 주행은 FOLLOW_LOCAL→RETURN_GLOBAL→FOLLOW_GLOBAL 및 중간 제어 정지0회로 통과했다. 실제 무정지 회피 성공으로 환산하지 않는다. `verification/independent_return_report_20261102.json`에 source hash와 배포 readback을 보존했다.

## 실제 재시험 independent_full_live_20261102

98.57초에 별도의 제동 거리 부족 latch로 종료돼 완주는 실패했다. 최고46.03km/h였다.15초 이후부터 마지막 latch 직전98.44초까지 기록된 controller inactive 또는 speed 절댓값0.1m/s 미만 행은0개였다. 이전 정체 위치 약[140.3,1436.5]에서는62.25초에 독립 확인5회가 모여 실제2.875m/s로 복귀했고 정지 없이 통과했다. 다른 복귀 확인도29.98초와84.85초에 관측했다. 이번1회 실제 시험에서 해당 정체가 재발하지 않았다는 범위로 해석한다.

마지막 제동 시 planner는 FOLLOW_GLOBAL/유효 글로벌 경로였으며 복귀 확인 대기 상태가 아니었다. guardian 객체7의 clearance16.7m, required21.860m, 실제8.039m/s, sensor age0.173초였다. 이 문제는 해결되지 않았다. 주행 중 수동 재출발은 없었고, 종료 후 speed≈0와 새 latch 유지를 별도 수신 확인했다. 원본·요약·정지 증거는 `verification/independent_full_live_20261102*`, `independent_full_live_summary_20261102.json`, `independent_full_live_stopped_20261102.json`에 보존한다.
