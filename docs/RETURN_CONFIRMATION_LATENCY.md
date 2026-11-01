# 회전 구간 복귀 확인 지연 — 2026-11-02

## 실제 기록

`latency_full_live_20261102`의 약64~76초에서 복귀 연결 경로는 유효했지만 확인 횟수가 대부분1이었다. 선택 발행 간격/총 처리 시간은 여러 차례 약0.35~0.57초였다. `confirm_return`은 호출 간격이0.3초를 넘으면 확인을 초기화한다. 그동안 기존 회피 경로 끝이 가까워져 `EXECUTION_PATH_WINDOW_EXHAUSTED`와 `FINITE_PATH_BRAKING_LIMIT`로 정체했다.76.53초에3회 확인이 모여 복귀했다. 기록의 글로벌 경로 충돌 판정과 `ENTRY_MISMATCH`는 별개다. 유효한 복귀 연결은 존재했으며 표시 후보 RED 개수 자체는 정지 조건이 아니다.

약110~115초에도 글로벌 복귀가 eligible인데 확인1회가 반복되었다.115.54초의 마지막 시험 종료는 별도의 객체8 제동 여유 부족 latch다. 이 종료를 복귀 확인 문제 하나로 설명하지 않는다. 마지막 회피 출발 시점과 마지막 latch를 같은 사건으로 합치지 않는다.

## 수정

- 안전한 swept global join을 찾으면 고정 map-frame 경로를 pending으로 보관한다. 후속 확인에서는 그 경로의 현재 남은 부분과 필요한 연장을 최신 상태·전체 현재 객체·기억된 blocker·운동 예측·추적 여유·물리 곡률·도로 포함 조건으로 재검증한다. 승인 결과를 캐시하지 않는다.
- pending 경로 재검증 실패 시 폐기하고 확인 횟수도 초기화한다. 새 경로는 독립된 새 확인을 모아야 한다. 실제 복귀 경로 채택 후 pending은 비운다. route 변경은 새 selector이므로 이전 pending을 물려받지 않는다.
- 글로벌 blocker 식별을 객체별 반복 `trajectory_collides` 호출에서 batch evidence로 변경했다. 현재 점유, 기존 곡률 기반 도착 예측, fixed cruise 도착 예측을 유지한다. 정적/이동/불확실/turn-rate 혼합 장면에서 객체별 결과를 대조한다.
- 선택 상태에 복귀 확인 사유, callback 간격, 확인 누적 시간, swept join의 재사용/검증 사유를 추가했다.

0.3초 연속성·3개 서로 다른 scan·0.5초 입력 유효시간·독립 제동 기준을 완화하지 않았다. 느린 계산을 통과시키기 위해 watchdog 시간을 늘리지 않았다.

## 검사 범위

`test_swept_rejoin.py`는 같은 세계 경로 재검증, 새 장애물에 의한 취소, 새 확인 재수집, 중복 scan과 긴 callback gap의 승인 금지를 검사한다. `test_batched_trajectory_blockers.py`는12개 혼합 장면 구성에서 batch와 기존 객체별 결과를 대조한다.

기록에서 추출한65초 근처의 geometry/현재 객체와 이전 후보를 이용한 부분 selector profile은3 update 누적0.694→0.379초, selector update 누적0.508→0.221초였다. 이는 cProfile overhead를 포함하고, selector의 과거 모든 blocker memory/async job 상태를 완전히 복원한 전체 replay가 아니다. 실제 주행 처리 시간이나 무정지 성공 수치로 쓰지 않는다. 원본 profile은 `return_scene_profile_before_20261102.log`, `return_scene_profile_after_20261102.log`다.

최신 코드는 주행 출력을 끈 preview로 적용하며, 이번 시험의 새로운 latch 증거(`latency_full_live_latch_20261102.json`)를 복원한다. 실제 전체 경로 재시험 전까지 정지 문제가 해결되었다고 단정하지 않는다.

최종 전체 회귀1535개 통과(114.13초). domain114 격리 합성 통합도 중간 제어 정지0회로 통과했다. 이는 실제 MORAI 회전/마지막 장애물 재시험 성공을 뜻하지 않는다. 상세 결과와 소스 hash는 `verification/return_release_report_20261102.json`에 보존한다.

## 실제 재시험: return_full_live_20261102

최신 수정 후 실제 시험은108.77초에 EMERGENCY_LATCH로 종료됐다. 최고 관측45.72km/h였다. 약62.28~70.14초에 finite-path/window 소진 관련 정체와 짧은 움직임이 반복됐다(측정상 비활성 또는0.1m/s 미만 구간1.82초+5.72초). pending join 재검증은 실제 동작했지만 정지를 제거하지 못했다. 후반에는 global return eligible 상태에서도 callback 간격0.38~0.49초가 관측되어 CALLBACK_GAP 초기화가 반복됐다. 전체 planning 파이프라인의 지연에 결합된 확인 구조가 남아 있으므로 함수 재사용 최적화만으로 해결됐다고 볼 수 없다.

최종 독립 제동은 객체7, clearance13.2m, required21.749m, 실제8.159m/s, 센서 나이0.092초에서 발생했다. 주행 중 수동 reset/start는 없었다. 시험 후 speed≈0 및 새 captured_at1793563573.7409377의 latch 유지를 별도 수신 확인했다. 요약은 `verification/return_full_live_summary_20261102.json`이다.
