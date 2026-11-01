# 2단계 지연 감소와 시간 기준

2026-11-01: 회피 판단을 보존하면서 입력 전달·반복 지도 검사·재출발 대기에서 불필요한 지연을 줄인다. 원본 센서 시각,0.5초 장애물 신선도 제한, 독립 제동 감시와 현재 객체 충돌 검사를 완화하지 않는다.

## 변경

- `execution_obstacle_bridge`의 `immediate_scan_updates`: 새 raw/canonical 입력이 도착하면 즉시 기존 검증·변환을 수행한다. raw가 자세 보간을 기다린다면 자세 도착 때 재시도한다.40ms 타이머는 누락/만료 감시를 위해 그대로 유지한다. 오래된 양수 stamp의 raw 패킷이 새 관측을 덮어쓰지 못하며, 잘못된0 stamp나 새 invalid 입력은 무시하지 않는다.
- `/safety/occupancy_timing`: 원본 stamp, 발행 시각, source age, 변환 시간, raw callback부터 발행까지의 시간을 진단한다. 주행 권한을 주지 않는 별도 String 토픽이다. recorder의 inputs/시간 행에 함께 기록한다.
- `road_geometry_cache_enabled`: 같은 불변 map/route instance에서 정확히 같은 float64 차체 샘플과 방향에 대해 성공한 도로 포함 판정만 재사용한다. 지도 자료를 읽기 전용으로 유지하고, 각 경로 변경은 새 road instance를 만든다. cache는16384개로 제한하고 async fit과 실행 쿼리에 안전한 잠금을 사용한다. 검증 중 장애물·예측·현재 차체·시각·지도 ID·진입 검사는 계속 수행한다. 새로운 장애물이나 이동 추정은 cache 대상이 아니다.
- 이전 수정의 `resume_started_mission`은 명시적 출발 후 정상 입력·안전 경로 확인을 거쳐 재개하며 수동 정지는 유지한다. `corner_low_speed_ramp_enabled`는0.039m/s 같은 과거 코너 제한과0.5m/s 관측 조건의 상호 고착을 해소한다. 자세한 조건은 `FINAL_OBSTACLE_REJOIN.md` 참조.

## 실제 입력의 동시 비교

기존 실행 노드와 제어에 연결되지 않은 `latency_shadow_bridge`가 같은 스캔을 처리했다. 관측기는 모든 결과를 같은 source stamp로 짝지었다. 차량은 정지 상태였다. 확인 실험71개 짝에서 장애물 형상이 모두1µm 허용오차 안에서 일치했고 invalid 출력은 양쪽 모두0개였다.

| 스캔 수신 후 occupancy 도착 | 기존 | 즉시 처리 |
|---|---:|---:|
| 중앙값 |31.47ms|12.36ms|
|95백분위|47.95ms|15.20ms|

짝지은 차이의 중앙값은19.64ms다. 이는 observer 수신 시각의 전달 구간 측정으로, LiDAR 전체 처리 시간이나 주행 정지 감소율이 아니다. 처음 비교는89쌍 중88쌍이 형상 일치였고 그1쌍의 전체 메시지를 보존하지 않아 차이 원인은 미확정이다. 확인 실험은71/71 일치했다. 원본 두 결과를 모두 `latency_event_compare_20261101.json`, `latency_event_confirm_20261101.json`에 보존한다.

실제 기록의204점 경로에서 반복 도로 포함 검사 중앙값은 약1.49ms에서0.12ms로 줄었다. 첫 검사는 동일한 원래 지도 검사를 수행한다. 이 역시 전체 planner 처리 시간의 개선율이 아니다. `latency_static_road_benchmark_20261101.json`에 보존한다.

비교 프로세스의 출력은 `/latency_shadow/current_obstacles`와 `/latency_shadow/occupancy_timing`으로 분리했고 비교 후 종료했다. 차량 제어 명령이나 합성 센서 입력을 발행하지 않았다.

## 움직이는 장애물 관련 범위

이 변경은 검증된 canonical 속도·속도 불확실성·원본 시각을 그대로 전달한다.1.25m/s 객체를0.3초 뒤 consumer 시간으로 전파하는 검사와 새 invalid/역순 입력 검사를 추가했다. 변하지 않은 message를 재사용하더라도 source stamp는 새로 만들지 않는다. 기존 crossing·속도별 예측 검사도 전체 회귀 검사에 포함한다.

실제 raw 우선 경로는 여전히 raw 관측만으로 모든 객체의 검증된 속도를 제공하는 구조가 아니다. 원시 점유와 검증된 tracking motion의 시간 정렬/연결, 실제 동적 NPC의 횡단·선행차 감속·옆/뒤 차량 및 가림 시나리오 검증은 별도 필요하다. 이 정지 상태 전달 실험을 동적 장애물 회피 성공으로 표현하지 않는다.

## 재현

기존 ROS domain13에서 제어와 분리한 비교 노드를 먼저 실행한다.

```bash
ros2 run morai_navigation execution_obstacle_bridge --ros-args \
  -p immediate_scan_updates:=true -r __node:=latency_shadow_bridge \
  -r /safety/current_obstacles:=/latency_shadow/current_obstacles \
  -r /safety/occupancy_timing:=/latency_shadow/occupancy_timing
python3 tools/compare_occupancy_latency.py --seconds 10 --name new_latency_comparison
```

`test_immediate_execution_occupancy.py`와 `test_static_road_cache.py`가 새 검증이다. cache가 있어도 새 장애물이 실행 권한을 취소하며 map·body·heading 변경은 새로운 검사를 요구한다. 전체 회귀와 격리 통합 로그는 `latency_release_*20261101.log`에 보존한다.

## 실행 주기를 넘긴 필터 계산

남은 실제 구간 시험에서 offroad comfort filter가62.03ms를 사용해50ms 실행 주기를 넘긴 기록을 발견했다. 도로 선분과 객체 다각형 사이 거리 계산의 반복 Python edge loop를 NumPy batch 계산으로 바꿨다. SAT 교차 판정, 지도/객체 제외 조건, 불확실성 및 제동 기준은 동일하다.

원본 state/objects/candidate stamp를 복원한 같은 입력의 오프라인 비교에서 중앙값75.45→18.96ms,95백분위84.93→21.27ms였다.9개 객체를 모두 유지했고 각 객체의 유지 이유도 같았다. 무작위 convex450건과 접촉/교차/퇴화 edge4건을 기존 계산과 대조했다. 이는 함수 재생 측정이며 전체 실제 주행 지연 수치는 아니다. 근거는 `latency_comfort_filter_benchmark_20261101.json`이다.

## 실제 재시험과 배포 상태

최신 batch 최적화 전 남은 구간 시험 `latency_remaining_live_20261101`은 완료하지 못했다. 일시적인 입력 stale 정지 후 재개했고, 목표 근처에서 객체4에 대한 제동 여유 부족으로 안전 latch가 걸렸다(clearance2.2m, required3.205m). 이 결과를 무정지 주행 성공으로 계산하지 않는다. 최신 batch 변경 후 전체631m 실제 연속 주행과 실제 이동 NPC 회피는 아직 검증하지 않았다.

최신 수정은 자동 출발·주행 출력이 꺼진 preview로 적용했다. 이전 latch 원본 증거를 `latency_preserved_latch_20261101.json`으로 복원해 재시작이 안전 정지를 해제하지 않도록 했다. 최종 readback 및 검사 근거는 `latency_final_*20261101` 파일들에 보존한다.

최종 전체 회귀 검사1521개가119.03초에 통과했다. 격리 domain114의50km/h 설정 합성 통합 시험도 중간 제어 정지0회로 통과했다. 합성 시험은 실제50km/h 주행이나 동적 NPC 시험을 뜻하지 않는다.

## 2026-11-02 실제631m 경로 재시험

사용자 출발 지시 후 정지·정상 입력을 확인하고 이전 latch를 정상 reset 서비스로 해제했다. 주행 중 수동 재출발은 없었다.115.54초 후 EMERGENCY_LATCH로 중단되어 완주하지 못했다. 최고 관측 속도45.55km/h(설정 목표50km/h)였다.

약53.7초에서 짧은 HOLD 및 저속 구간이 있었고,70.27~77.47초에는 실행 경로 window 소진/finite-path braking 제한으로 약7.2초의 제어 비활성 또는0.1m/s 미만 구간이 발생한 뒤 자동 복구했다. 이7.2초는 전 구간 완전 정지 시간을 뜻하지 않는다.

최종 제동은 객체8, 실제 속도7.487m/s, clearance14.0m, required stopping19.459m, sensor age0.177초에서 발생했다. 새 captured_at1793562792.6805882의 latch로, 시작 때 복원했던 과거 latch와 구분했다. 시험 후 speed≈0, emergency_latched=true를 별도 수신 확인했다.

원본/요약/정지 확인: `latency_full_live_20261102*`, `latency_full_live_summary_20261102.json`, `latency_full_live_stopped_20261102.json`. 다음 수정 대상은 계산 최적화만이 아니라 회피 경로의 선제 연장/복귀와 제동 감시보다 앞선 속도 계획이다.
